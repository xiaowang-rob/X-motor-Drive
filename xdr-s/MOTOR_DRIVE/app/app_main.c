#include "app_main.h"
#include "app_cmd.h"

#include "bsp_adc.h"
#include "bsp_config.h"
#include "bsp_critical.h"
#include "bsp_math.h"
#include "bsp_mcu.h"
#include "gate_drv.h"
#include <string.h>
#if XDR_PSIF_BENCH
#include "calibration/mc_psif_live.h"
#endif

static tMotorCtrl motor;
static bool motor_ready;
static tProtectionManager pro_manager;
static tParamService param;
static tGateDrv gate_drv;
static tEncManager enc_manager;
static tComm comm;
static tObsDataService obs_service;

#define ENC_CAL_DIV 20U
#define ENC_CAL_MAX_SAMPLE_AGE_US 5000U

static struct {
    volatile bool active;
    eCalibrationResult result;
    float limit, raw_prev, position;
    uint32_t last_sample_us, last_command_us;
    unsigned tick_div;
} spi_cal;

// PWM 顶点记录采样时正在生效的比较值；谷点读取已完成的 ADC 序列。
static struct {
    uint16_t compare[3];
    uint8_t sector;
    bool armed, ready;
    tMcSample sample;
} diagnostic_frame;

static bool motor_diagnostic_running(void) {
    return motor.rl.state == MOTOR_RL_RUNNING && motor.rl.diagnostic;
}

static const tAppCmdServices cmd_services = {
    .comm = &comm,
    .enc = &enc_manager,
    .obs = &obs_service,
    .param = &param,
    .protection = &pro_manager,
    .motor = &motor,
    .current_zero_ready = &gate_drv.sp.zero_ready,
    .motor_ready = &motor_ready,
};

static eCalibrationResult start_spi_calibration(float current, float velocity) {
    if (!isfinite(current) || current <= 0.0f ||
        current > motor.param.motor_rated_current || current > pro_manager.max_current ||
        !isfinite(velocity) || velocity < 0.1f)
        return CAL_INVALID_REQUEST;
    if (motor.mode != MOTOR_IDLE || spi_cal.active)
        return CAL_BUSY;
    if (!enc_manager.enc_active || !gate_drv.sp.zero_ready ||
        pro_manager.fault != FAULT_NONE || motor.param.enc_chip != enc_manager.active_spi_chip ||
        param.value.motor_polepairs != motor.param.motor_polepairs)
        return CAL_NOT_READY;

    const tEncSample sample = enc_manager.raw_sample;
    if (!sample.referenced || bsp_elapsed_us(bsp_time_us(), sample.ts_us) > ENC_CAL_MAX_SAMPLE_AGE_US)
        return CAL_ENCODER_SIGNAL;

    const bool regulate_current = motor.param.enc_chip == ENC_MT6816;
    const float rs = motor.param.motor_rs;
    const float ld = motor.param.motor_ld, lq = motor.param.motor_lq;
    if (regulate_current && (!tune_positive(rs) || !tune_positive(ld) || !tune_positive(lq)))
        return CAL_NOT_READY;

    const float dt = T_PWM * ENC_CAL_DIV;
    const uint8_t pole_pairs = motor.param.motor_polepairs;
    const float speed = fminf(velocity, fminf(2.0f, 20.0f / pole_pairs));
    const float travel = MATH_2PI + 0.02f;
    const float fit_max_rms_e = 0.18f; // 电角度 rad，供正反扫各自判定
    tEncCal_cfg cfg = {
        .adapt = {.i_target_max = 0.55f * current, .duty_max = 0.20f,
                  .settle_ticks = (uint32_t)(0.010f / dt)},
        .align_ticks = (uint32_t)(0.30f / dt),
        .timeout_ticks = (uint32_t)((travel / speed + 10.0f) / dt),
        .delta_e = speed * pole_pairs * dt,
        .sample_step_e = MATH_PI / 18.0f,
        .travel_pos = travel,
        .pole_pairs_expected = pole_pairs,
        .fit_max_mse = fit_max_rms_e * fit_max_rms_e,
    };
    enc_cal_init(&enc_manager.calibration, cfg);
    if (enc_manager.calibration.state != TO_RUNNING)
        return CAL_INVALID_REQUEST;

    const tCmdCfg openloop = {.mode = MOTOR_OPENLOOP};
    uint32_t token = bsp_critical_enter();
    bool started = motor_cmd_cfg(&motor, &openloop);
    if (started) {
        if (regulate_current) {
            // Voltage-form PI: Kp = L*wc, Ki = Rs*wc, with a 100 Hz initial target.
            const float bandwidth = MATH_2PI * 100.0f;
            const float pwm_dt = motor.timing.dt;
            // Match the observed fixed-duty sweep excitation while retaining the hard limit.
            const float target = 0.7080f * current;
            pi_init(&motor.enc_current.d, ld * bandwidth, rs * bandwidth, pwm_dt, 0.0f, 0.0f);
            pi_init(&motor.enc_current.q, lq * bandwidth, rs * bandwidth, pwm_dt, 0.0f, 0.0f);
            motor.enc_current.reference = 0.0f;
            motor.enc_current.ramp_step = target * pwm_dt / 0.10f;
            motor.enc_current.target = target;
            enc_manager.calibration.duty_locked = true;
        }
        spi_cal.limit = current;
        spi_cal.raw_prev = spi_cal.position = sample.angle_rad;
        spi_cal.last_sample_us = sample.ts_us;
        spi_cal.last_command_us = sample.ts_us;
        spi_cal.tick_div = 0U;
        spi_cal.result = CAL_ABORTED;
        motor.sensor.current_alpha = 1.0f;
        spi_cal.active = true;
    }
    bsp_critical_exit(token);
    return started ? CAL_OK : CAL_BUSY;
}

eCalibrationResult app_observer_cal_start(float current, float velocity) {
    const tParameter *configured = &param.value;
    const tParameter *active = &motor.param;
    if (configured->sensorless != SENSORLESS_NONE || configured->rotor_enc != ENC_SPI ||
        configured->enc_chip > ENC_AS5047)
        return CAL_UNSUPPORTED;
    if (active->sensorless != configured->sensorless ||
        active->rotor_enc != configured->rotor_enc || active->enc_chip != configured->enc_chip)
        return CAL_NOT_READY;
    return start_spi_calibration(current, velocity);
}

void app_enc_cal_abort(eCalibrationResult result) {
    uint32_t token = bsp_critical_enter();
    if (spi_cal.active) {
        motor_stop(&motor);
        motor.sensor.current_alpha = motor.param.cfalpha;
        spi_cal.result = result;
        spi_cal.active = false;
    }
    bsp_critical_exit(token);
}

bool app_enc_cal_finished(eCalibrationResult *result) {
    if (spi_cal.active)
        return false;
    *result = spi_cal.result;
    return true;
}

bool app_enc_cal_apply(void) {
    const tEncCal_ctx *cal = &enc_manager.calibration;
    if (spi_cal.active || spi_cal.result != CAL_OK || cal->state != TO_DONE)
        return false;

    tParameter candidate = motor.param;
    candidate.theta_offset = cal->out.theta_offset;
    candidate.positive_dir = cal->out.direction;
    uint32_t token = bsp_critical_enter();
    bool applied = motor_config(&motor, &candidate);
    if (applied)
        em_apply_calibration(&enc_manager, &candidate);
    bsp_critical_exit(token);
    if (applied) {
        param.value.theta_offset = candidate.theta_offset;
        param.value.positive_dir = candidate.positive_dir;
    }
    return applied;
}

static void tick_spi_calibration(void) {
    if (!(motor.vbus >= pro_manager.min_voltage)) {
        app_enc_cal_abort(CAL_UNDERVOLTAGE);
        return;
    }
    if (motor.vbus > pro_manager.max_voltage) {
        app_enc_cal_abort(CAL_OVERVOLTAGE);
        return;
    }
    if (gate_drv.Temp > pro_manager.max_temp) {
        app_enc_cal_abort(CAL_OVERTEMP);
        return;
    }
    for (unsigned phase = 0; phase < 3; ++phase) {
        if (!(fabsf(motor.sensor.is[phase]) <= spi_cal.limit)) {
            app_enc_cal_abort(CAL_OVERCURRENT);
            return;
        }
    }

    const tEncSample sample = enc_manager.raw_sample;
    const uint32_t now = bsp_time_us();
    const uint32_t sample_age = bsp_elapsed_us(now, sample.ts_us);
    if (!sample.referenced || sample_age > ENC_CAL_MAX_SAMPLE_AGE_US) {
        app_enc_cal_abort(CAL_ENCODER_SIGNAL);
        return;
    }
    if (++spi_cal.tick_div < ENC_CAL_DIV || !motor.pwm.enabled)
        return;
    const uint32_t pwm_apply_us =
        (uint32_t)(motor.timing.dt * (motor.timing.medium_div + 1U) * 1e6f);
    if (sample.ts_us == spi_cal.last_sample_us ||
        bsp_elapsed_us(now, spi_cal.last_command_us) < sample_age + pwm_apply_us)
        return;
    spi_cal.tick_div = 0U;
    spi_cal.last_sample_us = sample.ts_us;
    spi_cal.position += MATH_ANGLE_PI(sample.angle_rad - spi_cal.raw_prev);
    spi_cal.raw_prev = sample.angle_rad;

    tEncCal_ctx *cal = &enc_manager.calibration;
    const uint8_t previous_step = cal->step;
    eTuneOneState state = enc_cal_update(cal, spi_cal.position, motor.sensor.i_dq.d);
    if (motor.enc_current.target > 0.0f && previous_step == 0U && cal->step == 1U &&
        (!(fabsf(motor.sensor.i_dq.d - motor.enc_current.target) <=
             0.20f * motor.enc_current.target) ||
         !(fabsf(motor.sensor.i_dq.q) <= 0.20f * motor.enc_current.target))) {
        app_enc_cal_abort(CAL_INVALID_DATA);
        return;
    }
    if (state != TO_RUNNING) {
        eCalibrationResult result = CAL_ENCODER_FIT;
        if (state == TO_DONE)
            result = CAL_OK;
        else if (state == TO_TIMEOUT)
            result = CAL_TIMEOUT;
        else if (state == TO_DATA_IMBALANCE)
            result = CAL_ENCODER_POLE_PAIRS;
        app_enc_cal_abort(result);
        return;
    }

    // 开环命令由中频槽接收；只用在下一次命令生效后采到的角度。
    tCmdValue command = {.mode = MOTOR_OPENLOOP};
    command.value.openloop.value = cal->cmd.theta_e;
    command.value.openloop.duty = cal->cmd.duty;
    if (motor_cmd_set(&motor, &command))
        spi_cal.last_command_us = bsp_time_us();
    else
        app_enc_cal_abort(CAL_ABORTED);
}

#if XDR_PSIF_BENCH
enum { PSIF_BENCH_IDLE, PSIF_BENCH_DRY, PSIF_BENCH_POWERED };

static struct {
    tPsifLive fit;
    tPsifSample sample;
    tMcSample input;
    uint32_t epoch, frames, missed, last_host_ms, tick;
    float iq_filtered, id_filtered, previous_iq, peak, run_peak, start_angle;
    uint8_t mode, sector, reason;
    bool armed, ready, aborted;
} psif_bench;

bool app_psif_busy(void) {
    return psif_bench.mode != PSIF_BENCH_IDLE;
}

static void psif_close(void) {
    if (psif_bench.mode == PSIF_BENCH_POWERED)
        motor_stop(&motor);
    psif_bench.mode = PSIF_BENCH_IDLE;
    psif_bench.armed = psif_bench.ready = false;
}

void app_psif_stop(void) {
    uint32_t token = bsp_critical_enter();
    if (app_psif_busy()) {
        psif_bench.aborted = true;
        psif_live_abort(&psif_bench.fit);
        psif_close();
    }
    bsp_critical_exit(token);
}

void app_psif_status(tAppPsifStatus *out) {
    uint32_t token = bsp_critical_enter();
    psif_bench.last_host_ms = bsp_time_ms();
    *out = (tAppPsifStatus){
        .frames = psif_bench.frames, .missed = psif_bench.missed, .tick = psif_bench.tick,
        .mode = psif_bench.mode, .state = psif_bench.aborted ? PSIF_LIVE_ABORTED : psif_bench.fit.state,
        .stage = psif_bench.fit.stage, .windows = psif_bench.fit.replay.count,
        .psi = psif_bench.fit.replay.psi_wb, .iq_request = psif_bench.fit.iq_request,
        .speed = motor.sensor.rotor.vel_e, .reason = psif_bench.reason,
        .peak_current = psif_bench.run_peak, .sample_vdc = psif_bench.sample.vdc,
        .id_feedback = psif_bench.id_filtered, .iq_feedback = psif_bench.iq_filtered,
        .start_angle = psif_bench.start_angle,
    };
    bsp_critical_exit(token);
}

eCalibrationResult app_psif_begin(bool dry_run, int direction) {
    uint32_t token = bsp_critical_enter();
    eCalibrationResult result = CAL_NOT_READY;
    float bus = 0;
    uint32_t bus_tick = 0;
    if (motor.mode != MOTOR_IDLE || motor.pwm.enabled || gate_drv.enable ||
        app_psif_busy() || spi_cal.active) {
        result = CAL_BUSY;
    } else if (pro_manager.fault == FAULT_NONE && gate_drv.sp.zero_ready &&
               bsp_adc_psif_vdc(&bus, &bus_tick) && bus >= 16.f && bus <= 28.f &&
               DWT->CYCCNT - bus_tick <= SystemCoreClock / 160U &&
               (dry_run || (direction == -1 || direction == 1))) {
        const tParameter *p = &motor.param;
        bool motor_ok = motor_ready && enc_manager.raw_sample.referenced &&
                        p->sensorless == SENSORLESS_NONE && p->rotor_enc == ENC_SPI &&
                        p->motor_polepairs == 7U && isfinite(p->motor_rated_current) && p->motor_rated_current > 0.f &&
                        pro_manager.max_current >= p->motor_rated_current &&
                        p->motor_rs > .005f && p->motor_rs < 2.f &&
                        p->motor_ld > .000001f && p->motor_ld < .02f &&
                        p->motor_lq > .000001f && p->motor_lq < .02f &&
                        p->dclkp > 0.f && p->dclki > 0.f && p->qclkp > 0.f && p->qclki > 0.f &&
                        fabsf(motor.sensor.rotor.vel_e) < 5.f;
        if (dry_run || motor_ok) {
            memset(&psif_bench, 0, sizeof(psif_bench));
            psif_bench.start_angle = enc_manager.raw_sample.angle_rad;
            psif_bench.last_host_ms = bsp_time_ms();
            if (dry_run) {
                psif_bench.mode = PSIF_BENCH_DRY;
                result = CAL_OK;
            } else {
                tPsifLiveConfig cfg = {
                    .measurement = {
                        .rs=p->motor_rs, .ld=p->motor_ld, .lq=p->motor_lq,
                        .max_id=.12f, .max_diq_dt=8.f,
                        .max_vdc_age=SystemCoreClock/160U,
                        .max_angle_age=SystemCoreClock/1000U,
                    },
                    .dwt_hz=SystemCoreClock, .current_limit=pro_manager.max_current, .iq_max=p->motor_rated_current,
                    .overspeed_e=375.f, .min_vdc=16.f, .max_vdc=28.f,
                    .max_acceleration=35.f, .stage_timeout_ms=8000U,
                    .direction=(int8_t)direction,
                };
                tCmdCfg control = {.mode=MOTOR_CURRENT_MODE};
                psif_live_init(&psif_bench.fit, &cfg);
                if (psif_bench.fit.state == PSIF_LIVE_RUNNING &&
                    motor_cmd_cfg(&motor, &control)) {
                    psif_bench.mode = PSIF_BENCH_POWERED;
                    result = CAL_OK;
                }
            }
        }
    }
    bsp_critical_exit(token);
    return result;
}

static void psif_capture(void) {
    if (!psif_bench.armed || !bsp_adc_take_current_frame() ||
        LL_ADC_IsActiveFlag_OVR(CUR_ADC) || LL_DMA_IsActiveFlag_TE1(CUR_ADC_DMA))
        return;
    tPsifSample *s = &psif_bench.sample;
    tMcSample *input = &psif_bench.input;
    gd_read_completed_sample(&gate_drv, input->current, &input->vbus, psif_bench.sector);
    if (!bsp_adc_psif_vdc(&s->vdc, &s->vdc_dwt))
        return;
    s->current_dwt = DWT->CYCCNT;
    s->voltage_pwm_epoch = s->current_pwm_epoch = psif_bench.epoch;
    s->paired_frame = s->current_frame = ++psif_bench.frames;
    const tEncSample enc = enc_manager.raw_sample;
    s->angle_dwt = enc.ts_us * (SystemCoreClock / 1000000U);
    input->angle = enc_manager.theta_r;
    input->vbus = s->vdc;
    s->electrical_angle = input->angle * motor.param.motor_polepairs;
    if (psif_bench.mode == PSIF_BENCH_POWERED &&
        (!enc.referenced || s->current_dwt - s->angle_dwt > SystemCoreClock/1000U))
        return;
    psif_bench.ready = true;
}

static bool psif_consume(void) {
    if (!psif_bench.ready)
        return true;
    tPsifSample *s = &psif_bench.sample;
    const float *abc = psif_bench.input.current;
    const float peak = fmaxf(fabsf(abc[0]), fmaxf(fabsf(abc[1]), fabsf(abc[2])));
    psif_bench.run_peak = fmaxf(peak, psif_bench.run_peak);
    if (!isfinite(abc[0]) || !isfinite(abc[1]) || !isfinite(abc[2]) || peak > (psif_bench.mode == PSIF_BENCH_POWERED ?
        psif_bench.fit.cfg.current_limit : pro_manager.max_current))
        psif_bench.reason = 1U;
    else if (s->vdc < 16.f || s->vdc > 28.f)
        psif_bench.reason = 2U;
    else if (fabsf(motor.sensor.rotor.vel_e) > 375.f)
        psif_bench.reason = 3U;
    else if (s->current_dwt - s->vdc_dwt > SystemCoreClock/160U)
        psif_bench.reason = 4U;
    if (psif_bench.reason)
        return false;
    if (psif_bench.mode == PSIF_BENCH_DRY)
        return true;

    float sn, cs;
    MATH_SIN_COS(s->electrical_angle, &sn, &cs);
    float beta = (abc[1] - abc[2]) * MATH_INSQRT3;
    psif_bench.id_filtered += .02f*(abc[0]*cs + beta*sn - psif_bench.id_filtered);
    psif_bench.iq_filtered += .02f*(beta*cs - abc[0]*sn - psif_bench.iq_filtered);
    psif_bench.peak = fmaxf(peak, psif_bench.peak);
    if (psif_bench.tick % 20U != 0U)
        return true;

    s->id = psif_bench.id_filtered;
    s->iq = psif_bench.iq_filtered;
    s->diq_dt = 1000.f*(s->iq - psif_bench.previous_iq);
    psif_bench.previous_iq = s->iq;
    s->electrical_speed = motor.sensor.rotor.vel_e;
    if (psif_live_update(&psif_bench.fit, s, true, psif_bench.peak) != PSIF_LIVE_RUNNING)
        return false;
    psif_bench.peak = 0;
    tCmdValue command = {.mode=MOTOR_CURRENT_MODE, .value.current=psif_bench.fit.iq_request};
    return motor.mode == MOTOR_STARTING || motor_cmd_set(&motor, &command);
}

static void psif_tick(void) {
    if (pro_manager.fault != FAULT_NONE || gate_drv.Temp > pro_manager.max_temp ||
        bsp_time_ms() - psif_bench.last_host_ms >= 500U ||
        (psif_bench.mode == PSIF_BENCH_POWERED &&
         motor.mode != MOTOR_STARTING && motor.mode != MOTOR_CURRENT_MODE)) {
        app_psif_stop();
        return;
    }
    if (psif_bench.armed && !psif_bench.ready) {
        ++psif_bench.missed;
        /* The arm command may arrive at either PWM phase. Retry acquisition
         * only before the first valid frame and with outputs still disabled. */
        bool starting = psif_bench.mode == PSIF_BENCH_POWERED &&
                        !psif_bench.frames && !motor.pwm.enabled &&
                        !gate_drv.enable && psif_bench.missed <= 20U;
        if (!starting) {
            psif_bench.reason = 5U;
            psif_bench.fit.state = PSIF_LIVE_FEEDBACK;
            psif_bench.fit.iq_request = 0;
            psif_close();
            return;
        }
    }
    ++psif_bench.tick;
    if (!psif_consume()) {
        if (psif_bench.fit.state == PSIF_LIVE_RUNNING) {
            psif_bench.fit.state = PSIF_LIVE_PROTECTION;
            psif_bench.fit.iq_request = 0;
        }
        psif_close();
        return;
    }
    if (psif_bench.mode == PSIF_BENCH_DRY && psif_bench.frames >= 1024U) {
        psif_close();
        return;
    }

    /* At this UEV the preceding writes have transferred. No writer runs before
     * this snapshot. OC4REF triggers the ADC in the following half-period. */
    uint16_t compare[3] = {TIM1->CCR3, TIM1->CCR2, TIM1->CCR1};
    uint8_t sector = gate_drv.sector;
    bool powered = psif_bench.mode == PSIF_BENCH_POWERED;
    if (powered && psif_bench.ready)
        motor_tick(&motor);
    ++psif_bench.epoch;
    psif_bench.sample.ccr[0] = compare[0];
    psif_bench.sample.ccr[1] = compare[1];
    psif_bench.sample.ccr[2] = compare[2];
    psif_bench.sample.pwm_period = gate_drv.pwm_arr;
    psif_bench.sector = sector;
    psif_bench.armed = true;
    psif_bench.ready = false;
}
#endif

static void motor_read_sample(tMcSample *sample) {
#if XDR_PSIF_BENCH
    if (psif_bench.mode == PSIF_BENCH_POWERED && psif_bench.ready) {
        *sample = psif_bench.input;
        return;
    }
#endif
    if (motor_diagnostic_running()) {
        *sample = diagnostic_frame.sample;
        sample->angle = enc_manager.theta_r;
        return;
    }

    const bool calibrating = motor.rl.state == MOTOR_RL_RUNNING;
    gd_read_sample(&gate_drv, sample->current, &sample->vbus, calibrating || spi_cal.active);
    if (calibrating) {
        sample->pwm_compare[0] = gate_drv.ticU;
        sample->pwm_compare[1] = gate_drv.ticV;
        sample->pwm_compare[2] = gate_drv.ticW;
        sample->pwm_period = gate_drv.pwm_arr;
    }
    sample->angle = enc_manager.theta_r;
}

static void motor_enable(bool enable) {
    if (!enable)
        diagnostic_frame.armed = diagnostic_frame.ready = false;
    gd_pwmenable(&gate_drv, enable);
}

static void motor_set_pwm(const tPwm *pwm) {
    const float *phase_current = pwm->enabled && motor.rl.state != MOTOR_RL_RUNNING && !spi_cal.active ?
        motor.sensor.is : NULL;
    gd_output(&gate_drv, pwm->duty[0], pwm->duty[1], pwm->duty[2], phase_current);
}

static void motors_main_tick(void) {
#if XDR_PSIF_BENCH
    if (app_psif_busy()) {
        (void)bsp_adc_take_current_frame();
        psif_tick();
        return;
    }
#endif
    if (!motor_diagnostic_running()) {
        motor_tick(&motor);
        if (spi_cal.active)
            tick_spi_calibration();
        return;
    }

    xmc_debug_t *debug = &motor.rl.spectral.debug;
    const bool have_sample = diagnostic_frame.ready;
    if (diagnostic_frame.armed && !have_sample) {
        ++debug->missed_frames;
        debug->last_stage = motor.rl.spectral.phase;
        motor_rl_abort(&motor, CAL_SAMPLE_SYNC);
        return;
    }

    // CCR 预装载在上一个谷点生效，这里必须在本拍更新占空比之前留档。
    diagnostic_frame.compare[0] = gate_drv.ticU;
    diagnostic_frame.compare[1] = gate_drv.ticV;
    diagnostic_frame.compare[2] = gate_drv.ticW;
    diagnostic_frame.sector = gate_drv.sector;
    diagnostic_frame.armed = true;
    diagnostic_frame.ready = false;
    (void)bsp_adc_take_current_frame();

    if (have_sample) {
        ++debug->paired_frames;
        motor_tick(&motor);
    }
}

static void capture_diagnostic_frame(void) {
#if XDR_PSIF_BENCH
    if (app_psif_busy()) {
        psif_capture();
        return;
    }
#endif
    if (!motor_diagnostic_running() || !diagnostic_frame.armed ||
        !bsp_adc_take_current_frame())
        return;

    tMcSample *sample = &diagnostic_frame.sample;
    gd_read_completed_sample(&gate_drv, sample->current, &sample->vbus, diagnostic_frame.sector);
    sample->pwm_period = gate_drv.pwm_arr;
    xmc_debug_t *debug = &motor.rl.spectral.debug;
    debug->last_sample_sector = diagnostic_frame.sector;
    for (unsigned phase = 0; phase < 3; ++phase) {
        sample->pwm_compare[phase] = diagnostic_frame.compare[phase];
        debug->last_sample_compare[phase] = sample->pwm_compare[phase];
    }
    diagnostic_frame.ready = true;
}

const static tMotorOps motor_ops = {
    .read_sample = motor_read_sample,
    .set_enable = motor_enable,
    .write_pwm = motor_set_pwm,
};

const static tObsData obs_data = {
    .current_u = &motor.sensor.is[0],
    .current_v = &motor.sensor.is[1],
    .current_w = &motor.sensor.is[2],
    .current_d = &motor.sensor.i_dq.d,
    .current_q = &motor.sensor.i_dq.q,
    .current_d_ref = &motor.ctrl.iref.d,
    .current_q_ref = &motor.ctrl.iref.q,
    .current_fb = &motor.ctrl.current_fb,
    .current_ref = &motor.ctrl.current_ref,
    .duty = &motor.ctrl.duty_output,
    .velocity = &motor.sensor.rotor.vel,
    .velocity_ref = &motor.ctrl.vref,
    .theta_elec = &motor.sensor.rotor.theta_e,
    .theta_elec_ref = &motor.motion.ref.theta_e,
    .theta_mech = &motor.sensor.rotor.theta,
    .position = &motor.sensor.rotor.pos,
    .position_ref = &motor.motion.ref.pos,
    .vbus = &gate_drv.Vbus,
    .driver_temp = &gate_drv.Temp,
};

void PM_error_Callback(tProtectionManager *pm) {
    //   B错误处理--日志模块还得优化

    // log_data_save(&pro_manager);
    //  TODO: 添加错误处理
    //   log_data_write();
    //  TODO: 添加警告处理
    //   log_data_write();
}

bool app_main_init(void) {
    bsp_time_init();

    // 如果是需要初始化的存储器 需要提前初始化

    // 初始化参数服务+读参数
    if (!param_init(&param))
        return false;
    // 初始化保护服务
    if (!protection_init(&pro_manager))
        return false;
    // 初始化观测服务 挂钩观测变量地址
    dm_data_init(&obs_service, &obs_data);
    // 驱动通讯初始化
    if (!comm_init(&comm))
        return false;
    // 栅极驱动模块初始化
    return gd_init(&gate_drv);
}

bool app_main_config(void) {
    tParameter candidate = param.value;
    const bool retune = candidate.clbw_coef != motor.param.clbw_coef;
    if ((retune && !motor_current_tune(&candidate, gate_drv.Vbus, 1.0f / motor.timing.dt)) ||
        !motor_config(&motor, &candidate)) {
        if (retune)
            param.value.clbw_coef = motor.param.clbw_coef;
        return false;
    }

    param.value = candidate;
    protection_config(&pro_manager, &param.value);
    return true;
}

static void app_param_apply(void) {
    pwm_register_callback(NULL,NULL);
    // 配置保护服务
    protection_config(&pro_manager, &param.value);
    // 配置电机控制总线
    bool bus_ready = comm_motor_start(&comm, &param.value);
    // 编码器初始化
    bool encoder_ready = em_init(&enc_manager, &param.value);
    motor_ready = bus_ready && encoder_ready;
    // 电机算法初始化
    tMotorTiming motor_timing = {
        .dt = T_PWM,
        .medium_div = 10,
    };
    motor_init(&motor, &param.value, &motor_timing, &motor_ops);
    pwm_register_callback(motors_main_tick, capture_diagnostic_frame);
}

void app_main_start(void) {
    app_param_apply();
    while (1) {
        // 通讯
        app_cmd_loop_task(&cmd_services);
        // 编码器任务
        em_loop_task(&enc_manager);
        //  栅极驱动任务
        gd_loop_task(&gate_drv);
        // 保护
        protection_loop_task(&pro_manager, &motor, &obs_data);
        if (pro_manager.fault != FAULT_NONE) {
            if (motor.rl.state == MOTOR_RL_RUNNING)
                motor_rl_abort(&motor, CAL_PROTECTION);
            app_enc_cal_abort(CAL_PROTECTION);
        }
    }
}


