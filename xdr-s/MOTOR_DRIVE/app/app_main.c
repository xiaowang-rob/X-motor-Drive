#include "app_main.h"
#include "app_cmd.h"

#include "bsp_adc.h"
#include "bsp_pwm.h"
#include "bsp_config.h"
#include "bsp_critical.h"
#include "bsp_math.h"
#include "bsp_mcu.h"
#include "gate_drv.h"
#include "fault_log.h"
#include <string.h>
#if XDR_PSIF_BENCH
#include "calibration/mc_psif_live.h"
#endif

static tMotorCtrl motor;
static tParamService param;
static tGateDrv gate_drv;
static tEncManager enc_manager;
static tComm comm;
static tObsDataService obs_service;

static bool motor_diagnostic_running(void) {
    return motor.rl.state == MOTOR_RL_RUNNING && motor.rl.diagnostic;
}

static const tAppCmdServices cmd_services = {
    .comm = &comm,
    .enc = &enc_manager,
    .obs = &obs_service,
    .param = &param,
    .gate = &gate_drv,
    .motor = &motor,
};

#if XDR_PSIF_BENCH
enum { PSIF_BENCH_IDLE, PSIF_BENCH_DRY, PSIF_BENCH_POWERED };

static struct {
    tPsifLive fit;
    tPsifSample sample;
    tMcSample input;
    uint32_t epoch, frames, missed, last_host_ms, tick;
    float iq_filtered, id_filtered, previous_iq, peak, run_peak, start_angle;
    uint8_t mode, reason;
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
        app_psif_busy() || enc_manager.cal.active) {
        result = CAL_BUSY;
    } else if (gate_drv.fault == FAULT_NONE && gate_drv.sp.zero_ready &&
               bsp_adc_psif_vdc(&bus, &bus_tick) && bus >= 16.f && bus <= 28.f &&
               DWT->CYCCNT - bus_tick <= SystemCoreClock / 160U &&
               (dry_run || (direction == -1 || direction == 1))) {
        const tParameter *p = &motor.param;
        bool motor_ok = gate_drv.ready && enc_manager.raw_sample.referenced &&
                        p->sensorless == SENSORLESS_NONE && p->rotor_enc == ENC_SPI &&
                        p->motor_polepairs == 7U && isfinite(p->motor_rated_current) && p->motor_rated_current > 0.f &&
                        gate_drv.max_current >= p->motor_rated_current &&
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
                    .dwt_hz=SystemCoreClock, .current_limit=gate_drv.max_current, .iq_max=p->motor_rated_current,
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
    if (!psif_bench.armed ||
        LL_ADC_IsActiveFlag_OVR(CUR_ADC) || LL_DMA_IsActiveFlag_TE1(CUR_ADC_DMA))
        return;
    tPsifSample *s = &psif_bench.sample;
    for (unsigned i = 0; i < 3; ++i)
        s->ccr[i] = gate_drv.sampled.compare[i];
    s->pwm_period = gate_drv.pwm_arr;
    tMcSample *input = &psif_bench.input;
    gd_read_completed_sample(&gate_drv, input->current, &input->vbus);
    if (!bsp_adc_psif_vdc(&s->vdc, &s->vdc_dwt))
        return;
    s->current_dwt = DWT->CYCCNT;
    s->voltage_pwm_epoch = s->current_pwm_epoch = psif_bench.epoch;
    s->paired_frame = s->current_frame = ++psif_bench.frames;
    const tEncSample enc = enc_manager.raw_sample;
    s->angle_dwt = enc.ts_us * (SystemCoreClock / 1000000U);
    em_read_sample(&enc_manager, input);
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
        psif_bench.fit.cfg.current_limit : gate_drv.max_current))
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
    if (gate_drv.fault != FAULT_NONE || gate_drv.Temp > gate_drv.max_temp ||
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

    bool powered = psif_bench.mode == PSIF_BENCH_POWERED;
    if (powered && psif_bench.ready)
        motor_tick(&motor);
    ++psif_bench.epoch;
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
    const bool calibrating = motor.rl.state == MOTOR_RL_RUNNING;
    if (motor_diagnostic_running())
        gd_read_completed_sample(&gate_drv, sample->current, &sample->vbus);
    else
        gd_read_sample(&gate_drv, sample->current, &sample->vbus);
    if (calibrating) {
        memcpy(sample->pwm_compare, gate_drv.sampled.compare, sizeof(gate_drv.sampled.compare));
        sample->pwm_period = gate_drv.pwm_arr;
    }
    em_read_sample(&enc_manager, sample);
}

static void motor_enable(bool enable) {
    gd_pwmenable(&gate_drv, enable);
}

static void motor_set_pwm(const tPwm *pwm) {
    const float *phase_current = pwm->enabled && motor.rl.state != MOTOR_RL_RUNNING && !enc_manager.cal.active ?
        motor.sensor.is : NULL;
    gd_output(&gate_drv, pwm->enabled, pwm->duty[0], pwm->duty[1], pwm->duty[2], phase_current);
}

static inline void tick_motor_checked(void) {
    bool tuning = motor.rl.state == MOTOR_RL_RUNNING;
    motor_tick(&motor);
    if (tuning && motor.rl.state == MOTOR_RL_FAILED) {
        switch (motor.rl.result) {
        case CAL_UNDERVOLTAGE: gd_trip(&gate_drv, FAULT_UNDERVOLTAGE); break;
        case CAL_OVERVOLTAGE: gd_trip(&gate_drv, FAULT_OVERVOLTAGE); break;
        case CAL_OVERCURRENT: gd_trip(&gate_drv, FAULT_OVERCURRENT); break;
        default: break;
        }
    }
}

// Both callbacks run in TIM1 update order. Never reuse a consumed sample.
static bool sample_armed;
static enum { WAIT_VALLEY, SKIP_PEAK, RUN_PEAK } control_slot;

static void missed_pwm_update(void) {
    gate_drv.sp.reason = FRAME_PWM_LATE;
    gd_trip(&gate_drv, FAULT_CURRENT_SAMPLE);
}

static void calibration_missed_frame(void) {
    if (motor.rl.state == MOTOR_RL_RUNNING) {
        if (motor_diagnostic_running()) {
            xmc_debug_t *debug = &motor.rl.spectral.debug;
            ++debug->missed_frames;
            if (!motor.rl.solve_pending)
                debug->last_stage = motor.rl.spectral.phase;
        }
        motor_rl_abort(&motor, CAL_SAMPLE_SYNC);
    }
#if XDR_PSIF_BENCH
    if (app_psif_busy()) app_psif_stop();
#endif
}

static void arm_current_frame(void) {
    if (control_slot != WAIT_VALLEY && gate_drv.enable)
        missed_pwm_update();
    bool sample_ready = false;
    if (sample_armed) {
        tCurrentFrame frame = bsp_adc_take_current();
        sample_ready = gd_capture_current(&gate_drv, frame);
        if (frame.status != FRAME_VALID)
            calibration_missed_frame();
#if XDR_PSIF_BENCH
        if (sample_ready && app_psif_busy())
            psif_capture();
#endif
    }
    sample_armed = gd_arm_current(&gate_drv);
    control_slot = sample_ready && sample_armed ? RUN_PEAK : SKIP_PEAK;
}

static void motors_main_tick(void) {
    pwm_timing_run(motor.mode != MOTOR_IDLE);
    if (control_slot == WAIT_VALLEY && gate_drv.enable)
        missed_pwm_update();
    const bool run = control_slot == RUN_PEAK;
    control_slot = WAIT_VALLEY;
    if (!run)
        return;
    eMotorState requested = motor.mode == MOTOR_STARTING ? motor.pending_config.mode : motor.mode;
    if (requested >= MOTOR_CURRENT_MODE && !em_feedback_ready(&enc_manager)) {
        gd_trip(&gate_drv, FAULT_OBS_RUN);
        return;
    }
#if XDR_PSIF_BENCH
    if (app_psif_busy()) {
        psif_tick();
        return;
    }
#endif
    _Static_assert(MC_SLOT_FAST + 1 == sizeof(pwm_maxima.slot) / sizeof(pwm_maxima.slot[0]),
                   "PWM timing slot count");
    pwm_timing.slot = motor.medium_slot < MC_SLOT_FAST ? motor.medium_slot : MC_SLOT_FAST;
    const bool paired = motor_diagnostic_running();
    tick_motor_checked();
    if (paired) {
        xmc_debug_t *debug = &motor.rl.spectral.debug;
        ++debug->paired_frames;
        debug->last_sample_sector = gate_drv.sampled.sector;
        for (unsigned i = 0; i < 3; ++i)
            debug->last_sample_compare[i] = gate_drv.sampled.compare[i];
    }
    if (enc_manager.cal.active)
        em_cal_tick(&enc_manager);
}

static bool motor_permitted(void) {
    return gd_can_enable(&gate_drv);
}

const static tMotorOps motor_ops = {
    .can_enable = motor_permitted,
    .read_sample = motor_read_sample,
    .set_enable = motor_enable,
    .write_pwm = motor_set_pwm,
};

const static tObsData obs_data = {
    .zero_w1 = &gate_drv.sp.zero[0],
    .zero_v1 = &gate_drv.sp.zero[1],
    .zero_u2 = &gate_drv.sp.zero[2],
    .zero_v2 = &gate_drv.sp.zero[3],
    .voltage_d = &motor.ctrl.voltage.d,
    .voltage_q = &motor.ctrl.voltage.q,
    .current_u = &motor.sensor.is[0],
    .current_v = &motor.sensor.is[1],
    .current_w = &motor.sensor.is[2],
    .current_d = &motor.sensor.i_dq.d,
    .current_q = &motor.sensor.i_dq.q,
    .current_d_ref = &motor.ctrl.iref.d,
    .current_q_ref = &motor.ctrl.iref.q,
    .current_fb = &motor.ctrl.current_fb,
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

void PM_error_Callback(eFault fault) {
    // gd_trip has already inhibited the outputs. Capture before motor_stop clears PI state.
    float feedback = motor.ctrl.current_fb;
    if (fault == FAULT_OVERCURRENT) {
        for (unsigned i = 0; i < 3U; ++i)
            feedback = fmaxf(feedback, fabsf(gate_drv.sp.cur[i]));
    }
    const bool at_peak = pwm_timing.in_control;
    const uint32_t elapsed = at_peak ? DWT->CYCCNT - pwm_timing.control_start : 0U;
    const uint16_t cnt = (uint16_t)TIM1->CNT;
    fault_log_capture((tFaultEvent){
        .control_cycles = elapsed, .peak_delay = at_peak ? pwm_timing.peak_delay : 0U,
        .valley_delay = pwm_timing.valley_delay, .check_count = at_peak ? cnt : pwm_timing.check_count,
        .switching = pwm_timing.switching, .at_peak = at_peak,
        .down = at_peak ? LL_TIM_GetDirection(TIM1) == LL_TIM_COUNTERDIRECTION_DOWN : pwm_timing.down,
        .reason = gate_drv.sp.reason, .raw = gate_drv.sp.raw, .pair = gate_drv.sp.pair,
        .code = fault, .tick = bsp_time_ms(), .mode = motor.mode,
        .bus = gate_drv.Vbus, .current = feedback,
        .temperature = gate_drv.Temp, .limit = gate_drv.max_current
    });
    eCalibrationResult reason = CAL_PROTECTION;
    if (fault == FAULT_OVERCURRENT) reason = CAL_OVERCURRENT;
    if (fault == FAULT_OVERVOLTAGE) reason = CAL_OVERVOLTAGE;
    if (fault == FAULT_UNDERVOLTAGE) reason = CAL_UNDERVOLTAGE;
    if (fault == FAULT_OVERTEMP) reason = CAL_OVERTEMP;
    if (enc_manager.cal.active || enc_manager.cal.fit_pending)
        em_cal_abort(&enc_manager, reason);
    else if (motor.rl.state == MOTOR_RL_RUNNING)
        motor_rl_abort(&motor, reason);
    else
        motor_stop(&motor);
#if XDR_PSIF_BENCH
    if (app_psif_busy())
        app_psif_stop();
#endif
}

bool app_main_init(void) {
    bsp_time_init();

    // 如果是需要初始化的存储器 需要提前初始化

    // 初始化参数服务+读参数
    if (!param_init(&param))
        return false;
    // Clamp old records to the immutable board limits before validating.
    param.value.undervoltage_threshold = fmaxf(MIN_VOLTAGE, param.value.undervoltage_threshold);
    param.value.overvoltage_threshold = fminf(MAX_VOLTAGE, param.value.overvoltage_threshold);
    param.value.overtemp_threshold = fminf(MAX_TEMPERATURE, param.value.overtemp_threshold);
    if (param.legacy_current_pi) {
        tParameter migrated = param.value;
        if (motor_current_tune(&migrated, PWM_FREQ))
            param.value = migrated;
    }
    // 故障指示与事件日志
    if (!fault_log_init())
        return false;
    // 初始化观测服务 挂钩观测变量地址
    dm_data_init(&obs_service, &obs_data);
    // 驱动通讯初始化
    if (!comm_init(&comm))
        return false;
    // 栅极驱动模块初始化
    return gd_init(&gate_drv);
}

bool app_config_valid(const tParameter *p) {
    return gd_limits_valid(p) && em_config_valid(p) && mc_config_valid(p, &motor.timing);
}

bool app_main_config(void) {
    tParameter candidate = param.value;
    const tParameter *old = &motor.param;
    bool bandwidth = candidate.clbw_coef != old->clbw_coef ||
        candidate.dclbw != old->dclbw || candidate.qclbw != old->qclbw;
    bool plant = candidate.motor_rs != old->motor_rs ||
        candidate.motor_ld != old->motor_ld || candidate.motor_lq != old->motor_lq;
    bool missing = candidate.dclkp == 0 && candidate.dclki == 0 &&
                   candidate.qclkp == 0 && candidate.qclki == 0;
    bool automatic = candidate.dclbw > 0 && candidate.qclbw > 0;
    if (automatic && (bandwidth || plant || missing) &&
        !motor_current_tune(&candidate, 1.0f / motor.timing.dt))
        return false;
    if (!app_config_valid(&candidate))
        return false;
    uint32_t token = bsp_critical_enter();
    bool applied = motor_config(&motor, &candidate);
    if (applied)
        em_apply_calibration(&enc_manager, &candidate);
    bsp_critical_exit(token);
    if (!applied)
        return false;
    param.value = candidate;
    gd_configure(&gate_drv, &param.value);
    return true;
}

static void app_param_apply(void) {
    pwm_register_callback(NULL,NULL);
    // 配置保护服务
    gd_configure(&gate_drv, &param.value);
    // 配置电机控制总线
    bool bus_ready = comm_motor_start(&comm, &param.value);
    // 编码器初始化
    bool encoder_ready = em_init(&enc_manager, &param.value, &motor, &gate_drv);
    gate_drv.ready = bus_ready && encoder_ready;
    // 电机算法初始化
    tMotorTiming motor_timing = {
        .dt = T_PWM,
        .modulation_limit = gd_modulation_limit(&gate_drv),
        .medium_div = 10,
    };
    // Keep USB recovery available for a CRC-valid but unusable record.
    const tParameter *startup = &param.value;
    if (!mc_config_valid(startup, &motor_timing)) {
        gate_drv.ready = false;
        startup = param_defaults();
    }
    motor_init(&motor, startup, &motor_timing, &motor_ops);
    pwm_register_callback(motors_main_tick, arm_current_frame);
}

void app_main_start(void) {
    app_param_apply();
    while (1) {
        gd_loop_task(&gate_drv, motor.ctrl.current_fb);
        motor_rl_poll(&motor);
        app_cmd_loop_task(&cmd_services);
        em_loop_task(&enc_manager);
        fault_log_led(gate_drv.fault, gate_drv.enable);
    }
}
