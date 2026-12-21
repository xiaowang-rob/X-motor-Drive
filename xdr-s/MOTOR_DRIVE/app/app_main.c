#include "app_main.h"
#include "app_cmd.h"

#include "bsp_adc.h"
#include "bsp_pwm.h"
#include "bsp_config.h"
#include "bsp_critical.h"
#include "bsp_math.h"
#include "bsp_mcu.h"
#include "gate_drv.h"
#include "gd_modulation.h"
#include "fault_log.h"
#include <string.h>
#if XDR_PSIF_LIVE
#include "calibration/mc_psif_live.h"
#endif

#if XDR_IQ_STEP
#include "iq_step.h"
_Static_assert(PWM_FREQ==20000, "IQ step assumes 50 us ticks");
#endif

static tMotorCtrl motor;
static tParamService param;
static tGateDrv gate_drv;
static tEncManager enc_manager;
static tComm comm;
static tObsDataService obs_service;
#if XDR_AF_MONITOR
#include "af_capture.h"
#endif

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

#if XDR_PSIF_LIVE
enum { PSIF_BENCH_IDLE, PSIF_BENCH_DRY, PSIF_BENCH_POWERED };

static struct {
    tPsifLive fit;
    tPsifSample sample;
    tMcSample input;
    uint32_t frames, missed, last_host_ms, tick;
    float iq_filtered, id_filtered, peak, run_peak, start_angle;
    uint8_t mode, reason;
    bool armed, ready, aborted;
} psif_bench;

#if XDR_PSIF_BENCH
// Temporary 500 Hz SWD capture, only in the USB diagnostic build.
typedef struct { float raw_angle, speed_e; } tSpeedPoint;
static volatile struct {
    uint32_t count;
    tSpeedPoint data[8192];
} speed_trace;
#endif

bool app_psif_busy(void) {
    return psif_bench.mode != PSIF_BENCH_IDLE;
}

static void psif_close(void) {
    if (psif_bench.mode == PSIF_BENCH_POWERED)
        motor_stop(&motor);
    if (motor.sensor.flux_calibration) {
        motor.sensor.flux_calibration = false;
        if (psif_bench.fit.state == PSIF_LIVE_CANDIDATE && !psif_bench.aborted &&
            gate_drv.fault == FAULT_NONE && !motor.pwm.enabled && !gate_drv.enable) {
            param.value.motor_psif = motor.param.motor_psif = psif_bench.fit.replay.psi_wb;
            psif_bench.fit.state = PSIF_LIVE_APPLIED;
        }
    }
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
        .psi = psif_bench.fit.replay.psi_wb, .iq_request = motor.ctrl.iref.q,
        .speed = motor.sensor.rotor.vel_e, .reason = psif_bench.reason,
        .peak_current = psif_bench.run_peak, .sample_vdc = psif_bench.sample.vdc,
        .id_feedback = psif_bench.id_filtered, .iq_feedback = psif_bench.iq_filtered,
        .start_angle = psif_bench.start_angle,
    };
    bsp_critical_exit(token);
}

eCalibrationResult app_psif_begin(bool dry_run, int direction, bool sweep, bool apply) {
#if XDR_PSIF_BENCH && defined(XDR_ANGLE_TRIAL)
    if (apply || motor.param.motor_polepairs != 14U) return CAL_INVALID_REQUEST;
    sweep = true; // Signed first stage only, 75 electrical rad/s.
#endif
    uint32_t token = bsp_critical_enter();
    eCalibrationResult result = CAL_NOT_READY;
    float bus = 0;
    uint32_t bus_tick = 0;
    if (motor.mode != MOTOR_IDLE || motor.pwm.enabled || gate_drv.enable ||
        app_psif_busy() || enc_manager.cal.active) {
        result = CAL_BUSY;
    } else if (gate_drv.fault == FAULT_NONE && gate_drv.sp.zero_ready &&
               bsp_adc_psif_vdc(&bus, &bus_tick) && bus >= gate_drv.min_voltage && bus <= gate_drv.max_voltage &&
               DWT->CYCCNT - bus_tick <= SystemCoreClock / 160U &&
               (dry_run || (direction == -1 || direction == 1))) {
        const tParameter *p = &motor.param;
        bool motor_ok = (!apply || (!sweep && direction == 1 && p->motor_polepairs == 14U &&
                        p->motor_rated_current >= 2.f && gate_drv.max_current >= 2.5f)) &&
                        gate_drv.ready && enc_manager.raw_sample.referenced &&
                        p->sensorless == SENSORLESS_NONE && p->rotor_enc == ENC_SPI &&
                        (p->motor_polepairs == 7U || p->motor_polepairs == 14U) && isfinite(p->motor_rated_current) && p->motor_rated_current > 0.f &&
                        gate_drv.max_current >= p->motor_rated_current &&
                        p->motor_rs > .005f && p->motor_rs < 2.f &&
                        p->motor_ld > .000001f && p->motor_ld < .02f &&
                        p->motor_lq > .000001f && p->motor_lq < .02f &&
                        (apply || p->vlkp > 0.f || p->vlki > 0.f) && p->velocity_limit * p->motor_polepairs >= psif_stage_target_e(sweep, 3U) &&
                        p->dclkp > 0.f && p->dclki > 0.f && p->qclkp > 0.f && p->qclki > 0.f &&
                        fabsf(motor.sensor.rotor.vel_e) < 5.f;
        if ((dry_run && em_feedback_ready(&enc_manager)) || (!dry_run && motor_ok)) {
            memset(&psif_bench, 0, sizeof(psif_bench));
            psif_bench.start_angle = enc_manager.raw_sample.angle_rad;
            psif_bench.last_host_ms = bsp_time_ms();
            if (dry_run) {
                psif_bench.mode = PSIF_BENCH_DRY;
                result = CAL_OK;
            } else {
                tPsifLiveConfig cfg = psif_live_config(p, SystemCoreClock, direction,
                    gate_drv.min_voltage, gate_drv.max_voltage, gate_drv.max_current);
                cfg.speed_sweep = sweep;
                tCmdCfg control = {.mode=MOTOR_SPEED_MODE, .speed_current_cap=2.f, .flux_calibration=apply,
                                   .bypass_ripple=true, .acceleration_cap=180.f / p->motor_polepairs};
                psif_live_init(&psif_bench.fit, &cfg);
                if (psif_bench.fit.state == PSIF_LIVE_RUNNING &&
                    motor_cmd_cfg(&motor, &control)) {
#if XDR_PSIF_BENCH
                    speed_trace.count = 0;
#endif
                    motor.sensor.flux_calibration = apply;
                    psif_bench.mode = PSIF_BENCH_POWERED;
                    result = CAL_OK;
                }
            }
        }
    }
    bsp_critical_exit(token);
    return result;
}

_Static_assert(PWM_FREQ == 20000, "Psif diagnostic decimates 20 kHz to 1 kHz");

// The conversion burst is centered on the peak. Snapshot the applied PWM
// before the next valley latches new compares, even if preload has changed.
static void psif_snapshot(void) {
    tPsifSample *s = &psif_bench.sample;
    s->paired_frame = gate_drv.sp.sequence + 1U;
    s->current_dwt = pwm_timing.control_start - pwm_timing.peak_delay;
    s->pwm_period = gate_drv.pwm_arr;
    for (unsigned i = 0; i < 3; ++i)
        s->ccr[i] = gate_drv.applied.compare[i];
    if (!bsp_adc_psif_vdc(&s->vdc, &s->vdc_dwt))
        s->paired_frame = 0;
    const tEncSample enc = enc_manager.raw_sample;
    s->angle_dwt = enc.ts_us * (SystemCoreClock / 1000000U);
    const uint32_t age = s->current_dwt - s->angle_dwt;
    if (!enc.referenced || age > SystemCoreClock / 1000U) {
        s->paired_frame = 0;
        return;
    }
    s->mechanical_angle = enc_manager.theta_r;
    s->electrical_speed = motor.sensor.rotor.vel_e;
    s->electrical_angle = sensor_electrical_angle(&motor.sensor, enc_manager.theta_r,
                                                  (float)age / SystemCoreClock);
}

static void psif_capture(void) {
    if (!psif_bench.armed)
        return;
    tPsifSample *s = &psif_bench.sample;
    s->current_frame = gate_drv.sp.sequence;
    s->peak_to_valley_ticks = DWT->CYCCNT - TIM1->CNT - s->current_dwt;
    if (!psif_sample_paired(s))
        return;
    for (unsigned i = 0; i < 3; ++i)
        if (s->ccr[i] != gate_drv.sampled.compare[i])
            return;
    tMcSample *input = &psif_bench.input;
    gd_read_completed_sample(&gate_drv, input->current, &input->vbus);
    em_read_sample(&enc_manager, input);
    input->vbus = s->vdc;
    ++psif_bench.frames;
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
    else if (!(s->vdc >= gate_drv.min_voltage && s->vdc <= gate_drv.max_voltage))
        psif_bench.reason = 2U;
    else if (fabsf(motor.sensor.rotor.vel_e) > 375.f)
        psif_bench.reason = 3U;
    else if (s->current_dwt - s->vdc_dwt > SystemCoreClock/160U)
        psif_bench.reason = 4U;
    if (peak >= 2.5f)
        psif_bench.reason = 1U;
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
    if (psif_bench.frames % 20U != 0U)
        return true;

#if XDR_PSIF_BENCH
    if (psif_bench.frames % 40U == 0U) {
        uint32_t n = speed_trace.count;
        speed_trace.data[n % 8192U] = (tSpeedPoint){enc_manager.raw_sample.angle_rad,
                                                   s->electrical_speed};
        speed_trace.count = n + 1U;
    }
#endif
    s->id = psif_bench.id_filtered;
    s->iq = psif_bench.iq_filtered;
    const uint8_t stage = psif_bench.fit.stage;
    if (psif_live_update(&psif_bench.fit, s, true, psif_bench.peak) != PSIF_LIVE_RUNNING)
        return false;
    psif_bench.peak = 0;
    if (psif_bench.frames != 20U && stage == psif_bench.fit.stage)
        return true;
    const tCmdValue command = {.mode=MOTOR_SPEED_MODE,
        .value.vel=psif_target_e(&psif_bench.fit) / motor.param.motor_polepairs};
    return motor_cmd_set(&motor, &command);
}

static void psif_tick(void) {
    if (gate_drv.fault != FAULT_NONE || gate_drv.Temp > gate_drv.max_temp ||
        bsp_time_ms() - psif_bench.last_host_ms >= 500U ||
        (psif_bench.mode == PSIF_BENCH_POWERED &&
         motor.mode != MOTOR_STARTING && motor.mode != MOTOR_SPEED_MODE)) {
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
            psif_close();
            return;
        }
    }
    ++psif_bench.tick;
#if XDR_PSIF_BENCH && defined(XDR_ANGLE_TRIAL)
    if (psif_bench.mode == PSIF_BENCH_POWERED && psif_bench.tick >= 56000U) {
        psif_bench.fit.state = PSIF_LIVE_SWEEP_DONE;
        psif_close();
        return;
    }
#endif
    if (psif_bench.mode == PSIF_BENCH_DRY && psif_bench.frames >= 1024U) {
        psif_close();
        return;
    }

    bool powered = psif_bench.mode == PSIF_BENCH_POWERED;
    if (powered && psif_bench.ready) {
        motor_tick(&motor);
        if (!app_psif_busy())
            return;
    }
    psif_snapshot();
    psif_bench.armed = true;
    psif_bench.ready = false;
}
#endif

static void motor_read_sample(tMcSample *sample) {
#if XDR_PSIF_LIVE
    if (psif_bench.mode == PSIF_BENCH_POWERED && psif_bench.ready) {
        *sample = psif_bench.input;
        sample->voltage_base = gd_voltage_base(sample->vbus);
        return;
    }
#endif
    const bool calibrating = motor.rl.state == MOTOR_RL_RUNNING;
#if XDR_RS_BENCH
    const bool trace = calibrating && motor.rl.staircase;
    uint32_t token = trace ? bsp_critical_enter() : 0;
#endif
    if (motor_diagnostic_running())
        gd_read_completed_sample(&gate_drv, sample->current, &sample->vbus);
    else
        gd_read_sample(&gate_drv, sample->current, &sample->vbus);
    sample->voltage_base = gd_voltage_base(sample->vbus);
    if (calibrating) {
        memcpy(sample->pwm_compare, gate_drv.sampled.compare, sizeof(gate_drv.sampled.compare));
        sample->pwm_period = gate_drv.pwm_arr;
    }
#if XDR_RS_BENCH
    if (trace) {
        sample->adc_word = gate_drv.sp.raw;
        sample->adc_sequence = gate_drv.sp.sequence;
        sample->adc_pair = gate_drv.sp.pair;
        sample->sampled_sector = gate_drv.sampled.sector;
        bsp_critical_exit(token);
    }
#endif
    em_read_sample(&enc_manager, sample);
}

#ifdef XDR_START_TRACE
static void bridge_begin(unsigned direction);
#endif
static void motor_enable(bool enable) {
#ifdef XDR_START_TRACE
    if (enable && !gate_drv.enable) bridge_begin(0);
#endif
#if XDR_IQ_STEP
    if (!enable && pwm_timing.in_control)
        pwm_timing.phase = PWM_RELEASE;
#endif
    gd_pwmenable(&gate_drv, enable);
}

#if defined(XDR_LOSS_TRIAL)
// Bench only. The fitted constants describe this inverter at 16 V.
static inline void loss_prepare(float *equivalent, const float *phase_current) {
    (void)phase_current;
    tAb ab = mc_inv_park(motor.ctrl.iref, motor.sensor.sin, motor.sensor.cos);
    inv_clarke(ab, &equivalent[0], &equivalent[1], &equivalent[2]);
    for (unsigned k = 0; k < 3; ++k) {
        float x = MATH_CLAMP(equivalent[k], -.24f, .24f);
        // 75% of fitted voltage at 16 V, scaled to the 100 ns / 0.4 A blend.
        equivalent[k] = 9.375f * x * (.01840f + .77097f * fabsf(x) - .39320f * x);
    }
    float hi = fmaxf(equivalent[0], fmaxf(equivalent[1], equivalent[2]));
    float lo = fminf(equivalent[0], fminf(equivalent[1], equivalent[2]));
    for (unsigned k = 0; k < 3; ++k)
        equivalent[k] -= .5f * (hi + lo);
#if XDR_LOCKED_SWEEP == 1 || XDR_LOSS_TRIAL == 2
    // Q-only sweep. Smoothly return to the original bounded correction.
    float t = MATH_CLAMP((fabsf(motor.ctrl.iref.q) - .24f) * 6.25f, 0.f, 1.f);
    float mix = t * t * (3.f - 2.f * t);
    for (unsigned k = 0; k < 3; ++k) {
        float base = MATH_CLAMP(phase_current[k], -.4f, .4f);
        float candidate = MATH_CLAMP(equivalent[k], -.4f, .4f);
        equivalent[k] = candidate + mix * (base - candidate);
    }
#endif
}
#if XDR_LOSS_TRIAL == 2
static struct { float phase[3], q; bool valid; } loss_cache;
static inline bool loss_mode(void) {
#if XDR_LOCKED_SWEEP == 1
    return motor.mode == MOTOR_CURRENT_MODE;
#elif XDR_POSITION_ACCEPTANCE
    return motor.mode == MOTOR_POSITION_MODE && !motor.ctrl.cascade_position;
#else
#error Select a bounded bench test
#endif
}
#endif
#endif

#if XDR_LOCKED_SWEEP == 6 && XDR_FIXED_PAIR >= 3 && XDR_FIXED_PAIR <= 5
#define LOCKED_FIXED_PWM
#endif
#ifdef XDR_START_TRACE
#if XDR_LOCKED_SWEEP != 6 || XDR_FIXED_PAIR != 5 || XDR_CURRENT_OSR != 16 || defined(XDR_TRIGGER_TRIAL)
#error Startup capture requires fixed VW routing and nominal timing
#endif
#endif
#ifdef XDR_TRIGGER_TRIAL
#if XDR_LOCKED_SWEEP != 6 || XDR_FIXED_PAIR != 5 || XDR_CURRENT_OSR != 16
#error Trigger trial requires the fixed VW bench and 16x oversampling
#endif
// Peak writes the preload for the next valley. End at nominal timing.
static inline void bench_trigger(unsigned index) {
    static const int16_t offsets[10] = {0,-340,340,0,340,-340,0,-340,340,0};
    TIM1->CCR4 = (int)TIM1->ARR - (int)CUR_HALF_TICKS + offsets[index / 200u];
}
#endif
#ifdef LOCKED_FIXED_PWM
// V5.2–5.4 locked test only. Zero differential voltage until a valid test code.
static unsigned fixed_code;
#endif

static tPwmFrame motor_prepare_pwm(const tPwm *pwm) {
#ifdef LOCKED_FIXED_PWM
    if (motor.mode == MOTOR_CURRENT_MODE) {
        if (!fixed_code)
            return (tPwmFrame){{2125, 2125, 2125}, 0};
#if XDR_FIXED_PAIR == 5
        return (tPwmFrame){{2095, 2155, 2095}, 3};
#elif XDR_FIXED_PAIR == 4
        // V5.3: permute the high compare, keeping common mode and span fixed.
        tPwmFrame f = {{2095, 2095, 2095}, 2u * fixed_code - 1u};
        f.compare[fixed_code - 1u] = 2155;
        return f;
#else
        unsigned half = fixed_code == 1 ? 30 : fixed_code == 2 ? 45 : 50;
        return (tPwmFrame){{2125u + half, 2125u - half, 2125u - half}, 1};
#endif
    }
#endif
    const float *phase_current = pwm->enabled && motor.rl.state != MOTOR_RL_RUNNING && !enc_manager.cal.active ?
        motor.sensor.is : NULL;
#if XDR_IQ_STEP
    if (scanning && iq_step.state==STEP_RUNNING) {
        phase_current=NULL;
        tPwmFrame frame;
        if (motor.mode==MOTOR_OPENLOOP && step_fixed_frame(&frame))
            return frame;
    }
#if XDR_COMP_TRIAL
    float phases[3];
    gate_drv.trial_compensation=COMP_BASE;
    if (phase_current && iq_step.state==STEP_RUNNING && motor.mode==MOTOR_CURRENT_MODE) {
        gate_drv.trial_compensation=step_profile();
        phase_current=step_phases(&motor,phases);
    }
#endif
#endif
#if XDR_STEP_FF
    gate_drv.step_active = iq_step.state==STEP_RUNNING && motor.mode==MOTOR_CURRENT_MODE &&
                           motor.ctrl.iref.q==step_target && step_target!=0.f;
#endif
#if defined(XDR_LOCKED_SWEEP) && XDR_LOCKED_SWEEP == 3
    if (motor.mode == MOTOR_CURRENT_MODE)
        phase_current = NULL; // Disable only software compensation, retain hardware dead time.
#elif XDR_LOSS_TRIAL == 2
    if (phase_current && loss_cache.valid && loss_mode() &&
        fabsf(motor.ctrl.iref.q) < .4f && fabsf(motor.ctrl.iref.q - loss_cache.q) < .08f)
        phase_current = loss_cache.phase;
#elif defined(XDR_LOSS_TRIAL) && (XDR_LOCKED_SWEEP == 5 || XDR_LOCKED_SWEEP == 1)
    // L9.10 locked bench only. Feed the existing bounded correction in gate_drv.
    float equivalent[3];
    if (phase_current && motor.mode == MOTOR_CURRENT_MODE) {
        loss_prepare(equivalent, phase_current);
        phase_current = equivalent;
    }
#elif defined(XDR_LOCKED_SWEEP) && XDR_LOCKED_SWEEP == 4
    float reference[3];
    if (phase_current && motor.mode == MOTOR_CURRENT_MODE) {
        float a = -motor.ctrl.iref.q * motor.sensor.sin;
        float b = motor.ctrl.iref.q * motor.sensor.cos * MATH_SQRT3_2;
        reference[0] = a;
        reference[1] = -.5f * a + b;
        reference[2] = -.5f * a - b;
        phase_current = reference;
    }
#endif
    return gd_prepare_voltage(&gate_drv, pwm, phase_current);
}

static void motor_set_pwm(const tPwmFrame *frame) {
    gd_commit_pwm(&gate_drv, frame);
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
#if XDR_PSIF_LIVE
    if (app_psif_busy()) app_psif_stop();
#endif
}

#ifdef XDR_IDLE_TRACE
// Record all first samples after mux changes, including zero-calibration settling frames.
static volatile struct {
    uint32_t count, ccer, invalid;
    struct { uint32_t raw, sequence, pair; } frames[3960];
} idle_trace;
#endif

static void arm_current_frame(void) {
    if (control_slot != WAIT_VALLEY && gate_drv.enable)
        missed_pwm_update();
    bool sample_ready = false;
    if (sample_armed) {
        tCurrentFrame frame = bsp_adc_take_current();
        sample_ready = gd_capture_current(&gate_drv, frame);
        if (frame.status != FRAME_VALID)
            calibration_missed_frame();
#if XDR_PSIF_LIVE
        if (sample_ready && app_psif_busy())
            psif_capture();
#endif
    }
    sample_armed = gd_arm_current(&gate_drv);
#ifdef XDR_IDLE_TRACE
    uint32_t n = idle_trace.count;
    if (n < 3960 && gate_drv.sp.zero_ready && gate_drv.sp.sequence >= 20000U) {
        idle_trace.ccer |= TIM1->CCER;
        if (!sample_ready || !sample_armed || gate_drv.enable) ++idle_trace.invalid;
        idle_trace.frames[n].raw = gate_drv.sp.raw;
        idle_trace.frames[n].sequence = gate_drv.sp.sequence;
        idle_trace.frames[n].pair = gate_drv.sp.pair;
        idle_trace.count = n + 1;
    }
#endif
    control_slot = sample_ready && sample_armed ? RUN_PEAK : SKIP_PEAK;
#if XDR_AF_MONITOR
    af_valley(sample_ready && sample_armed);
#endif
#if XDR_LOSS_TRIAL == 2
    loss_cache.q = motor.ctrl.iref.q;
    loss_cache.valid = control_slot == RUN_PEAK && gate_drv.enable && loss_mode() &&
                       fabsf(loss_cache.q) < .4f;
    if (loss_cache.valid)
        loss_prepare(loss_cache.phase, gate_drv.sp.cur);
#endif
#if XDR_STEP_FF
    if (iq_step.state==STEP_RUNNING && !scanning)
        gd_step_prepare(&gate_drv, step_variant, step_target, motor.sensor.sin, motor.sensor.cos);
#endif
#if XDR_PSIF_LIVE
    // Arm ADC first. Keep the 1 kHz estimator outside the peak-to-PWM deadline.
    if (control_slot == RUN_PEAK && app_psif_busy() && !psif_consume()) {
        if (psif_bench.fit.state == PSIF_LIVE_RUNNING) {
            psif_bench.fit.state = PSIF_LIVE_PROTECTION;
        }
        psif_close();
    }
#endif
}

#if defined(XDR_LOCKED_SWEEP) && XDR_LOCKED_SWEEP == 6
// Bench only. The completed ADC frame and the newly written preload belong
// to different PWM periods. Keep both; replay uses the recorded ADC pair.
typedef struct {
    uint32_t raw;
    float alpha, beta, bus, theta;
    uint16_t sampled[3], preload[3], sequence;
    uint8_t pair, sector;
} tBridgeRow;
_Static_assert(sizeof(tBridgeRow) == 36, "bridge trace layout");
static volatile struct {
    uint32_t count, period;
    float zero[4], scale;
    uint32_t direction;
    tBridgeRow rows[2000];
} bridge_trace;

static void bridge_begin(unsigned direction) {
    bridge_trace.count = 0;
    bridge_trace.period = gate_drv.pwm_arr;
    bridge_trace.scale = gate_drv.sp.amps_per_count;
    bridge_trace.direction = direction;
    for (unsigned j = 0; j < 4; ++j) bridge_trace.zero[j] = gate_drv.sp.zero[j];
}

static void bridge_record(void) {
    const tSample *s = &gate_drv.sp;
    uint32_t n = bridge_trace.count;
    const tPwmFrame *f = &gate_drv.sampled;
    bridge_trace.rows[n % 2000] = (tBridgeRow){
#ifdef XDR_TRIGGER_TRIAL
        s->raw, (float)TIM1->CCR4, motor.pwm.voltage.beta, // preload readback, not measured edge
#else
        s->raw, motor.pwm.voltage.alpha, motor.pwm.voltage.beta,
#endif
        motor.pwm.vbus, motor.sensor.rotor.theta_e,
        {f->compare[0], f->compare[1], f->compare[2]},
        {gate_drv.ticU, gate_drv.ticV, gate_drv.ticW},
        (uint16_t)s->sequence, (uint8_t)s->pair, f->sector
    };
    bridge_trace.count = n + 1;
}
#endif

#ifdef XDR_LOCKED_SWEEP
// Locked bench only. One nonzero current request arms three 100 ms periods.
_Static_assert(PWM_FREQ == 20000, "sweep timing");
static float sweep_wave[2000];
#if XDR_LOCKED_SWEEP >= 5
static tDq sweep_direction[12];
#endif
static void sweep_init(void) {
#if XDR_LOCKED_SWEEP >= 5
    for (unsigned j = 0; j < 12; ++j) {
        float angle = MATH_2PI * j / 12.f;
        sweep_direction[j] = (tDq){cosf(angle), sinf(angle)};
    }
#endif
#if XDR_LOCKED_SWEEP >= 2
    for (unsigned j = 0; j < 2000; ++j)
        sweep_wave[j] = .04f * sinf(MATH_2PI * (7 * j / 2000.f));
#else
    const unsigned bins[] = {3, 7, 17, 31, 61};
    for (unsigned j = 0; j < 2000; ++j)
        for (unsigned k = 0; k < 5; ++k)
            sweep_wave[j] += .02f * sinf(MATH_2PI * (bins[k] * j / 2000.f + k * (k + 1) / 10.f));
#endif
}

static void sweep_tick(bool ready) {
    static unsigned ticks, index;
    static float origin, bias;
    if (motor.mode != MOTOR_CURRENT_MODE) {
#ifdef LOCKED_FIXED_PWM
#ifdef XDR_TRIGGER_TRIAL
        bench_trigger(0);
#endif
        fixed_code = 0;
#endif
        ticks = index = 0;
        return;
    }
    if (!ticks) origin = motor.sensor.rotor.pos;
    const float *i = gate_drv.sp.cur;
    if (!(fabsf(i[0]) < 1.f && fabsf(i[1]) < 1.f && fabsf(i[2]) < 1.f)) {
        gd_trip(&gate_drv, FAULT_OVERCURRENT);
        return;
    }
    if (!ready || ++ticks >= PWM_FREQ || index >= 6000 ||
        !(fabsf(motor.sensor.rotor.pos - origin) < .01f && fabsf(motor.sensor.rotor.vel_e) < 40.f)) {
        motor_stop(&motor);
        return;
    }
#ifdef LOCKED_FIXED_PWM
#ifdef XDR_START_TRACE
    // Never arm a differential vector, even if a host sends a direction code.
    fixed_code = 0;
    if (ticks >= 100 || gate_drv.pwm_arr != 4249 ||
        !(gate_drv.Vbus > 15.f && gate_drv.Vbus < 17.f) || motor.motion.ref.iq != 0.f)
        motor_stop(&motor);
    return;
#endif
    if (index >= 2000 || gate_drv.pwm_arr != 4249 ||
        !(gate_drv.Vbus > 15.f && gate_drv.Vbus < 17.f)) {
#ifdef XDR_TRIGGER_TRIAL
        bench_trigger(0);
#endif
        fixed_code = 0;
        motor_stop(&motor);
        return;
    }
#endif
    if (!index) {
        bias = motor.motion.ref.iq;
        if (bias == 0.f) return;
        if (!(fabsf(bias) <= .41f)) {
            motor_stop(&motor);
            return;
        }
    }
#if XDR_LOSS_TRIAL == 2 && XDR_LOCKED_SWEEP == 1
    if (fabsf(fabsf(bias) - .30f) < .001f) {
        static const float steps[12] = {0,0,0,0,0,.15f,.45f,.15f,0,-.15f,-.45f,0};
        motor.ctrl.q_limit = .30f;
        motor.motion.ref.iq = copysignf(1.f, bias) * steps[index++ / 500];
        return;
    }
#endif
#if XDR_LOCKED_SWEEP >= 5
    // Bench command 0.01 ... 0.12 selects the direction, never the amplitude.
    if (!(bias > 0.f && bias <= .121f) || motor.value_pending) {
        motor_stop(&motor);
        return;
    }
    unsigned code = (unsigned)(bias * 100.f + .5f);
    if (!code || code > 12 || fabsf(bias - code * .01f) > .0001f) {
        motor_stop(&motor);
        return;
    }
#if XDR_LOCKED_SWEEP == 6
    if (!index) bridge_begin(code);
#endif
#ifdef LOCKED_FIXED_PWM
    if (code > 3 || (XDR_FIXED_PAIR == 5 && code != 2)) {
        motor_stop(&motor);
        return;
    }
#ifdef XDR_TRIGGER_TRIAL
    bench_trigger(index);
#endif
    fixed_code = code;
    motor.motion.ref.iq = 0.f;
    ++index;
    return;
#endif
    float amplitude = .20f + sweep_wave[index++ % 2000];
    motor.ctrl.iref.d = amplitude * sweep_direction[code - 1].d;
    motor.motion.ref.iq = amplitude * sweep_direction[code - 1].q;
#else
    motor.motion.ref.iq = bias + sweep_wave[index++ % 2000];
#endif
}
#endif

static void motors_main_tick(void) {
#if XDR_AF_MONITOR
    af_peak();
#endif
#if defined(XDR_SPEED_ACCEPTANCE) || defined(XDR_POSITION_ACCEPTANCE)
    static unsigned ticks;
#ifdef XDR_POSITION_ACCEPTANCE
    static float origin;
#ifdef XDR_SCAN_POINTS
    static float last_target;
    static unsigned dwell;
    const unsigned timeout_ticks = (2U * XDR_SCAN_POINTS + 3U) * PWM_FREQ;
#else
    const unsigned timeout_ticks = 4U * PWM_FREQ;
#endif
    const eMotorState bench_mode = MOTOR_POSITION_MODE;
#else
    const eMotorState bench_mode = MOTOR_SPEED_MODE;
#ifdef XDR_RIPPLE_CAPTURE
    const unsigned timeout_ticks = 16U * PWM_FREQ;
#else
    const unsigned timeout_ticks = 56000U;
#endif
#endif
    if (motor.mode == bench_mode ||
        (motor.mode == MOTOR_STARTING && motor.pending_config.mode == bench_mode)) {
#ifdef XDR_POSITION_ACCEPTANCE
        if (!ticks) origin = motor.sensor.rotor.pos;
#ifdef XDR_SCAN_POINTS
        if (!ticks || last_target != motor.motion.target_pos) {
            last_target = motor.motion.target_pos;
            dwell = 0;
        }
#endif
#endif
        const float *i = gate_drv.sp.cur;
        if (!(fabsf(i[0]) < 2.5f && fabsf(i[1]) < 2.5f && fabsf(i[2]) < 2.5f))
            gd_trip(&gate_drv, FAULT_OVERCURRENT);
        else if (!(fabsf(motor.sensor.rotor.vel_e) < 150.f))
            gd_trip(&gate_drv, FAULT_OVERSPEED);
#ifdef XDR_POSITION_ACCEPTANCE
#ifdef XDR_SCAN_POINTS
        else if (++dwell >= PWM_FREQ ||
                 !(fabsf(motor.sensor.rotor.pos - origin) < (XDR_SCAN_POINTS+1)*(.012272f)+.06f) ||
                 (motor.mode == MOTOR_POSITION_MODE &&
                  !(fabsf(motor.motion.target_pos - motor.sensor.rotor.pos) < .06f)))
#else
        else if (!(fabsf(motor.sensor.rotor.pos - origin) < .16f))
#endif
            motor_stop(&motor);
#endif
        else if (++ticks >= timeout_ticks)
            motor_stop(&motor);
    } else ticks = 0;
#endif
    pwm_timing_run(motor.mode != MOTOR_IDLE);
#if XDR_IQ_STEP
    if (pwm_maxima.running)
        pwm_timing.phase = motor.pwm.enabled ? PWM_STEADY : PWM_STARTUP;
#endif
    if (control_slot == WAIT_VALLEY && gate_drv.enable)
        missed_pwm_update();
    const bool run = control_slot == RUN_PEAK;
#ifdef XDR_LOCKED_SWEEP
    sweep_tick(run);
#endif
    control_slot = WAIT_VALLEY;
#if XDR_IQ_STEP
    bool scan_request=step_scan_request(iq_step.request);
    bool scan_active=scanning && iq_step.state==STEP_RUNNING;
    step_before(&motor,run && (!(scan_request || scan_active) ||
                (!enc_manager.cal.active && gate_drv.pwm_arr==4249 && em_feedback_ready(&enc_manager))));
#endif
    if (!run)
        return;
    eMotorState requested = motor.mode == MOTOR_STARTING ? motor.pending_config.mode : motor.mode;
    if (requested >= MOTOR_CURRENT_MODE && !em_feedback_ready(&enc_manager)) {
        gd_trip(&gate_drv, FAULT_OBS_RUN);
        return;
    }
#if XDR_PSIF_LIVE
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
#if defined(XDR_LOCKED_SWEEP) && XDR_LOCKED_SWEEP == 6
    if (motor.mode == MOTOR_CURRENT_MODE && motor.pwm.enabled)
        bridge_record();
#endif
#if XDR_IQ_STEP
#if !XDR_STEP_FF
    if (iq_step.state==STEP_RUNNING) {
        unsigned n=iq_step.count;
        iq_step.raw[n]=gate_drv.sp.raw;
        iq_step.pair[n]=(uint8_t)gate_drv.sp.pair;
    }
#endif
    step_after(&motor,gate_drv.sampled.compare,gate_drv.pwm_arr,
               gate_drv.ticU,gate_drv.ticV,gate_drv.ticW,gate_drv.sampled.sector);
#endif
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
    .prepare_pwm = motor_prepare_pwm,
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
#if XDR_IQ_STEP
    iq_step.request=0;
    if (iq_step.state==STEP_RUNNING) iq_step.state=STEP_ABORTED;
#endif
    // gd_trip has already inhibited the outputs. Capture before motor_stop clears PI state.
#ifdef XDR_START_TRACE
    if (fault == FAULT_OVERCURRENT && motor.mode == MOTOR_CURRENT_MODE)
        bridge_record();
#endif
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
#if XDR_PSIF_LIVE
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

static bool app_config_valid(const tParameter *p) {
    return comm_can_valid(p) &&
           gd_limits_valid(p) && em_config_valid(p) && mc_config_valid(p, &motor.timing);
}

// Main-loop only. Block new enables before releasing the interrupt mask.
static bool pause_idle_control(void) {
    uint32_t token = bsp_critical_enter();
    if (motor.mode != MOTOR_IDLE || motor.pwm.enabled || gate_drv.enable) {
        bsp_critical_exit(token);
        return false;
    }
    // Stop only control dispatch. ADC circular DMA and the HAL timebase stay live.
    pwm_suspend_updates();
    sample_armed = false;
    control_slot = WAIT_VALLEY;
    gate_drv.sp.valid = false;
    gate_drv.sample_ready = false;
    bsp_critical_exit(token);

    return true;
}

static void resume_idle_control(void) {
    // Drop stale updates. First valley arms a new conversion, second consumes it.
    uint32_t token = bsp_critical_enter();
    pwm_register_callback(motors_main_tick, arm_current_frame);
    bsp_critical_exit(token);
}

bool app_store_parameters(bool restore_defaults) {
    if ((!restore_defaults && !app_config_valid(&param.value)) || !pause_idle_control())
        return false;
    bool ok = restore_defaults ? param_reset(&param) : param_save(&param);
    if (!ok)
        resume_idle_control();
    return ok; // On success keep dispatch suspended until system reset.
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
    if (!app_config_valid(&candidate) || !pause_idle_control())
        return false;
    motor_apply_idle_config(&motor, &candidate);
    em_apply_calibration(&enc_manager, &candidate);
    param.value = candidate;
    gd_configure(&gate_drv, &param.value);
    resume_idle_control();
    return true;
}

static void app_param_apply(void) {
    pwm_register_callback(NULL,NULL);
    // 配置保护服务
    gd_configure(&gate_drv, &param.value);
    // 配置电机控制总线
    // Never claim a default CAN address when the stored identity is unknown.
    bool bus_ready = !param.recovery_required && comm_motor_start(&comm, &param.value);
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
    if (param.recovery_required)
        gd_trip(&gate_drv, FAULT_PARAM_STORAGE);
    pwm_register_callback(motors_main_tick, arm_current_frame);
}

void app_main_start(void) {
#ifdef XDR_LOCKED_SWEEP
    sweep_init();
#endif
    app_param_apply();
    while (1) {
        gd_loop_task(&gate_drv, motor.ctrl.current_fb);
        motor_rl_poll(&motor);
        app_cmd_loop_task(&cmd_services);
        em_loop_task(&enc_manager);
#if XDR_AF_MONITOR
        af_monitor_poll();
#endif
        fault_log_led(gate_drv.fault, gate_drv.enable);
    }
}
