#include "psif_service.h"
#if XDR_PSIF_LIVE
#include "calibration/mc_psif_live.h"
#include "bsp_adc.h"
#include "bsp_config.h"
#include "bsp_critical.h"
#include "bsp_math.h"
#include "bsp_mcu.h"
#include "bsp_pwm.h"
#include <string.h>

static tEncManager *encoder;
static tMotorCtrl *drive;
static tGateDrv *gate;

void psif_bind(tEncManager *em) {
    encoder = em;
    drive = em->motor;
    gate = em->gate;
}

enum { PSIF_IDLE, PSIF_DRY, PSIF_POWERED };

static struct {
    tPsifLive fit;
    tPsifSample sample;
    tMcSample input;
    uint32_t frames, missed, last_host_ms, tick;
    float iq_filtered, id_filtered, peak, run_peak, start_angle;
    float trip_speed, trip_iq_ref;
    uint8_t mode, reason;
    bool armed, ready, aborted;
} session;

#if XDR_PSIF_BENCH
// Temporary 500 Hz SWD capture, only in the USB diagnostic build.
typedef struct { float raw_angle, speed_e; } tSpeedPoint;
static volatile struct {
    uint32_t count;
    tSpeedPoint data[8192];
} speed_trace;
#endif

bool psif_busy(void) {
    return session.mode != PSIF_IDLE;
}

static void psif_close(void) {
    if (session.mode == PSIF_POWERED)
        motor_stop(drive);
    if (drive->sensor.flux_calibration) {
        drive->sensor.flux_calibration = false;
        if (session.fit.state == PSIF_LIVE_CANDIDATE && !session.aborted &&
            gate->fault == FAULT_NONE && !drive->pwm.enabled && !gate->enable) {
            psif_live_apply(&session.fit, &drive->param, encoder->settings);
        }
    }
    session.mode = PSIF_IDLE;
    session.armed = session.ready = false;
}

void psif_stop(void) {
    uint32_t token = bsp_critical_enter();
    if (psif_busy()) {
        session.aborted = true;
        psif_live_abort(&session.fit);
        psif_close();
    }
    bsp_critical_exit(token);
}

void psif_status(tPsifStatus *out) {
    uint32_t token = bsp_critical_enter();
    session.last_host_ms = bsp_time_ms();
    *out = (tPsifStatus){
        .frames = session.frames, .missed = session.missed, .tick = session.tick,
        .mode = session.mode, .state = session.aborted ? PSIF_LIVE_ABORTED : session.fit.state,
        .stage = session.fit.stage, .windows = session.fit.replay.count,
        .psi = session.fit.replay.psi_wb,
        .iq_request = session.reason == 3U ? session.trip_iq_ref : drive->ctrl.iref.q,
        .speed = session.reason == 3U ? session.trip_speed : drive->sensor.rotor.vel_e,
        .reason = session.reason,
        .peak_current = session.run_peak, .sample_vdc = session.sample.vdc,
        .id_feedback = session.id_filtered, .iq_feedback = session.iq_filtered,
        .start_angle = session.start_angle,
    };
    bsp_critical_exit(token);
}

eCalibrationResult psif_begin(bool dry_run, int direction, bool sweep, bool apply) {
#if XDR_PSIF_BENCH && defined(XDR_ANGLE_TRIAL)
    if (apply) return CAL_INVALID_REQUEST;
    sweep = true; // Signed first stage only, 75 electrical rad/s.
#endif
    uint32_t token = bsp_critical_enter();
    eCalibrationResult result = CAL_NOT_READY;
    float bus = 0;
    uint32_t bus_tick = 0;
    if (drive->mode != MOTOR_IDLE || drive->pwm.enabled || gate->enable ||
        psif_busy() || encoder->cal.active || encoder->cal.fit_pending) {
        result = CAL_BUSY;
    } else if (gate->fault == FAULT_NONE && gate->sp.zero_ready &&
               bsp_adc_psif_vdc(&bus, &bus_tick) && bus >= gate->min_voltage && bus <= gate->max_voltage &&
               DWT->CYCCNT - bus_tick <= SystemCoreClock / 160U &&
               (dry_run || (direction == -1 || direction == 1))) {
        const tParameter *p = &drive->param;
        bool sl_only = (p->rotor_enc == ENC_NONE && p->sensorless == SENSORLESS_HFISMO);
        bool feedback_ok = sl_only
            ? (fabsf(p->motor_lq - p->motor_ld) >= 0.05f * fmaxf(p->motor_ld, p->motor_lq))
            : (em_feedback_ready(encoder) && encoder->raw_sample.referenced && drive->sensor.seeded);
        bool motor_ok = (!apply || (!sweep && direction == 1)) &&
                        gd_can_enable(gate) && psif_motor_valid(p, apply) &&
                        fabsf(drive->sensor.rotor.vel_e) < 5.f;
        if (feedback_ok && (dry_run || motor_ok)) {
            memset(&session, 0, sizeof(session));
            session.start_angle = sl_only ? 0.0f : encoder->raw_sample.angle_rad;
            session.last_host_ms = bsp_time_ms();
            if (dry_run) {
                session.mode = PSIF_DRY;
                result = CAL_OK;
            } else {
                tPsifLiveConfig cfg = psif_live_config(p, SystemCoreClock, direction,
                    gate->min_voltage, gate->max_voltage, gate->max_current);
                cfg.speed_sweep = sweep;
                if (sl_only)
                    cfg.overspeed_e *= 1.4f;
                const float scale = sweep ? 1.f : psif_speed_scale(cfg.pole_pairs);
                tCmdCfg control = {.mode=MOTOR_SPEED_MODE, .speed_current_cap=cfg.iq_cap, .flux_calibration=apply,
                                   .bypass_ripple=true, .acceleration_cap=180.f * scale / cfg.pole_pairs,
                                   .calibration_speed=psif_stage_target_e(sweep, 3U, cfg.pole_pairs) / cfg.pole_pairs};
                psif_live_init(&session.fit, &cfg);
                if (session.fit.state == PSIF_LIVE_RUNNING &&
                    motor_cmd_cfg(drive, &control)) {
#if XDR_PSIF_BENCH
                    speed_trace.count = 0;
#endif
                    drive->sensor.flux_calibration = apply;
                    if (sl_only)
                        drive->sl.cal_force = 1u;
                    session.mode = PSIF_POWERED;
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
    tPsifSample *s = &session.sample;
    s->paired_frame = gate->sp.sequence + 1U;
    s->current_dwt = pwm_timing.control_start - pwm_timing.peak_delay;
    s->pwm_period = gate->pwm_arr;
    for (unsigned i = 0; i < 3; ++i)
        s->ccr[i] = gate->applied.compare[i];
    if (!bsp_adc_psif_vdc(&s->vdc, &s->vdc_dwt))
        s->paired_frame = 0;
    if (drive->param.rotor_enc == ENC_NONE && drive->param.sensorless == SENSORLESS_HFISMO) {
        s->angle_dwt = s->current_dwt;
        if (drive->sl.stage >= 3u) {
            session.start_angle = MATH_ANGLE_2PI(session.start_angle + drive->sensor.rotor.vel * 0.00005f);
            s->mechanical_angle = session.start_angle;
            s->electrical_speed = drive->sensor.rotor.vel_e;
            s->electrical_angle = drive->sensor.rotor.theta_e;
        } else {
            s->mechanical_angle = 0.0f;
            s->electrical_speed = 0.0f;
            s->electrical_angle = 0.0f;
        }
        return;
    }
    const tEncSample enc = encoder->raw_sample;
    s->angle_dwt = enc.ts_us * (SystemCoreClock / 1000000U);
    const uint32_t age = s->current_dwt - s->angle_dwt;
    if (!enc.referenced || age > (session.mode == PSIF_POWERED ? session.fit.cfg.measurement.max_angle_age : SystemCoreClock / 500U)) {
        s->paired_frame = 0;
        return;
    }
    s->mechanical_angle = encoder->theta_r;
    s->electrical_speed = drive->sensor.rotor.vel_e;
    s->electrical_angle = sensor_electrical_angle(&drive->sensor, encoder->theta_r,
                                                  (float)age / SystemCoreClock);
}

void psif_capture(void) {
    if (!session.armed)
        return;
    tPsifSample *s = &session.sample;
    s->current_frame = gate->sp.sequence;
    s->peak_to_valley_ticks = DWT->CYCCNT - TIM1->CNT - s->current_dwt;
    if (!psif_sample_paired(s))
        return;
    for (unsigned i = 0; i < 3; ++i)
        if (s->ccr[i] != gate->sampled.compare[i])
            return;
    tMcSample *input = &session.input;
    gd_read_completed_sample(gate, input->current, &input->vbus);
    em_read_sample(encoder, input);
    input->vbus = s->vdc;
    ++session.frames;
    session.ready = true;
}

static bool psif_consume(void) {
    if (!session.ready)
        return true;
    tPsifSample *s = &session.sample;
    const float *abc = session.input.current;
    const float peak = fmaxf(fabsf(abc[0]), fmaxf(fabsf(abc[1]), fabsf(abc[2])));
    session.run_peak = fmaxf(peak, session.run_peak);
    if (!isfinite(abc[0]) || !isfinite(abc[1]) || !isfinite(abc[2]) || peak > (session.mode == PSIF_POWERED ?
        session.fit.cfg.current_limit : gate->max_current))
        session.reason = 1U;
    else if (!(s->vdc >= gate->min_voltage && s->vdc <= gate->max_voltage))
        session.reason = 2U;
    else if (session.mode == PSIF_POWERED &&
             fabsf(drive->sensor.rotor.vel_e) > session.fit.cfg.overspeed_e) {
        // Freeze the actual comparator input before motor_stop and idle feedback.
        session.trip_speed = drive->sensor.rotor.vel_e;
        session.trip_iq_ref = drive->ctrl.iref.q;
        session.reason = 3U;
    } else if (s->current_dwt - s->vdc_dwt > SystemCoreClock/160U)
        session.reason = 4U;
#if XDR_PSIF_BENCH
    if (peak >= 2.5f)
        session.reason = 1U;
#endif
    if (session.reason)
        return false;
    if (session.mode == PSIF_DRY || gate->startup_pending ||
        (drive->param.rotor_enc == ENC_NONE && (drive->sl.stage < 3u || drive->sl.tick < 310u))) {
        session.peak = 0.0f;
        return true;
    }

    float sn, cs;
    MATH_SIN_COS(s->electrical_angle, &sn, &cs);
    float beta = (abc[1] - abc[2]) * MATH_INSQRT3;
    session.id_filtered += .02f*(abc[0]*cs + beta*sn - session.id_filtered);
    session.iq_filtered += .02f*(beta*cs - abc[0]*sn - session.iq_filtered);
    session.peak = fmaxf(peak, session.peak);
    if (session.frames % 20U != 0U)
        return true;

#if XDR_PSIF_BENCH
    if (session.frames % 40U == 0U) {
        uint32_t n = speed_trace.count;
        speed_trace.data[n % 8192U] = (tSpeedPoint){encoder->raw_sample.angle_rad,
                                                   s->electrical_speed};
        speed_trace.count = n + 1U;
    }
#endif
    s->id = session.id_filtered;
    s->iq = session.iq_filtered;
    const uint8_t stage = session.fit.stage;
    if (psif_live_update(&session.fit, s, true, session.peak) != PSIF_LIVE_RUNNING)
        return false;
    session.peak = 0;
    if (session.frames != 20U &&
        !(drive->param.rotor_enc == ENC_NONE && session.frames <= 340U) &&
        stage == session.fit.stage)
        return true;
    const tCmdValue command = {.mode=MOTOR_SPEED_MODE,
        .value.vel=psif_target_e(&session.fit) / drive->param.motor_polepairs};
    return motor_cmd_set(drive, &command);
}

void psif_tick(void) {
    if (gate->fault != FAULT_NONE || gate->Temp > gate->max_temp ||
        bsp_time_ms() - session.last_host_ms >= 500U ||
        (session.mode == PSIF_POWERED &&
         drive->mode != MOTOR_STARTING && drive->mode != MOTOR_SPEED_MODE)) {
        psif_stop();
        return;
    }
    if (session.armed && !session.ready) {
        ++session.missed;
        /* The arm command may arrive at either PWM phase. Retry acquisition
         * only before the first valid frame and with outputs still disabled. */
        bool starting = session.mode == PSIF_POWERED &&
                        !session.frames && !drive->pwm.enabled &&
                        !gate->enable && session.missed <= 20U;
        if (!starting) {
            session.reason = 5U;
            session.fit.state = PSIF_LIVE_FEEDBACK;
            psif_close();
            return;
        }
    }
    ++session.tick;
#if XDR_PSIF_BENCH && defined(XDR_ANGLE_TRIAL)
    if (session.mode == PSIF_POWERED && session.tick >= 56000U) {
        session.fit.state = PSIF_LIVE_SWEEP_DONE;
        psif_close();
        return;
    }
#endif
    if (session.mode == PSIF_DRY && session.frames >= 1024U) {
        psif_close();
        return;
    }

    bool powered = session.mode == PSIF_POWERED;
    if (powered && session.ready) {
        motor_tick(drive);
        if (!psif_busy())
            return;
    }
    psif_snapshot();
    session.armed = true;
    session.ready = false;
}

bool psif_read_input(tMcSample *out) {
    if (session.mode != PSIF_POWERED || !session.ready) return false;
    *out = session.input;
    return true;
}

void psif_process_frame(void) {
    if (psif_consume()) return;
    if (session.fit.state == PSIF_LIVE_RUNNING)
        session.fit.state = PSIF_LIVE_PROTECTION;
    psif_close();
}
#endif
