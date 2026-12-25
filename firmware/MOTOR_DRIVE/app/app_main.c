#include "app_main.h"
#include "app_cmd.h"

#include "bsp_adc.h"
#include "bsp_enc_adc.h"
#include "spi.h"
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
#include "psif_service.h"
#endif

/* ============================================================================
 * 1. Core Service Instances & Motor Hardware Bridge
 * ========================================================================== */

static tMotorCtrl motor;
static tParamService param;
static tGateDrv gate_drv;
static tEncManager enc_manager;
static const char *feedback_error;
static tComm comm;
static tObsDataService obs_service;
static tScObservation sc_snapshot;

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

static void motor_read_sample(tMcSample *sample) {
    sample->driver_temp = gate_drv.Temp;
#if XDR_PSIF_LIVE
    if (psif_read_input(sample)) {
        sample->startup_hold = gd_startup_hold(&gate_drv);
        sample->voltage_base = gd_voltage_base(sample->vbus);
        return;
    }
#endif
    const bool calibrating = motor.rl.state == MOTOR_RL_RUNNING;
    sample->startup_hold = gd_startup_hold(&gate_drv);
    if (motor_diagnostic_running())
        gd_read_completed_sample(&gate_drv, sample->current, &sample->vbus);
    else
        gd_read_sample(&gate_drv, sample->current, &sample->vbus);
    sample->voltage_base = gd_voltage_base(sample->vbus);
    if (calibrating) {
        memcpy(sample->pwm_compare, gate_drv.sampled.compare, sizeof(gate_drv.sampled.compare));
        sample->pwm_period = gate_drv.pwm_arr;
    }
    em_read_sample(&enc_manager, sample);
}

static void motor_enable(bool enable) {
    if (!enable && pwm_timing.in_control)
        pwm_timing.phase = PWM_RELEASE;
    gd_pwmenable(&gate_drv, enable);
}

static tPwmFrame motor_prepare_pwm(const tPwm *pwm) {
    if (gd_startup_hold(&gate_drv))
        return gd_prepare_voltage(&gate_drv, &(tPwm){.vbus = pwm->vbus}, NULL);
    const float *phase_current =
        (pwm->enabled && motor.rl.state != MOTOR_RL_RUNNING && !enc_manager.cal.active)
            ? motor.sensor.is
            : NULL;
    return gd_prepare_voltage(&gate_drv, pwm, phase_current);
}

static void motor_set_pwm(const tPwmFrame *frame) {
    gd_commit_pwm(&gate_drv, frame);
    if (frame && pwm_maxima.running && gate_drv.fault == FAULT_NONE) {
        // A valley crossed after the driver's check leaves no measurable margin.
        uint32_t left = TIM1->CNT;
        if (LL_TIM_IsActiveFlag_UPDATE(TIM1) || LL_TIM_GetDirection(TIM1) != LL_TIM_COUNTERDIRECTION_DOWN)
            left = 0;
        if (left < pwm_maxima.commit_min)
            pwm_maxima.commit_min = left;
    }
}

static bool motor_permitted(void) {
    return gd_can_enable(&gate_drv);
}

static const tMotorOps motor_ops = {
    .can_enable = motor_permitted,
    .read_sample = motor_read_sample,
    .set_enable = motor_enable,
    .prepare_pwm = motor_prepare_pwm,
    .write_pwm = motor_set_pwm,
};

static const tObsData obs_data = {
    .sin_raw = &sc_snapshot.sin_raw,
    .cos_raw = &sc_snapshot.cos_raw,
    .sin_norm = &sc_snapshot.sin_norm,
    .cos_norm = &sc_snapshot.cos_norm,
    .sincos_angle = &sc_snapshot.angle,
    .sl_theta_hfi = &motor.sl.theta_hfi,
    .sl_theta_smo = &motor.sl.theta_smo,
    .sl_omega = &motor.sl.obs_omega_mech,
    .sl_alpha = &motor.sl.blend_alpha,
    .sl_stage = &motor.sl.obs_stage,
    .sl_fault = &motor.sl.obs_fault,
    .sl_pol_delta = &motor.sl.pol_delta,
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

/* ============================================================================
 * 2. 20 kHz TIM1 Valley (Sample) & Peak (Control) ISR Scheduling
 * ========================================================================== */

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
    if (psif_busy())
        psif_stop();
#endif
}

// Alternate conversion and feedback on successive valleys. This keeps the
// ADC2 burst and the angle calculation off the peak control path.
_Static_assert(PWM_FREQ == 20000, "SinCos tracking assumes 50 us PWM periods");
static void sincos_valley(void) {
    static unsigned tick;
    tick = (tick + 1U) % 20U;
    if (!enc_manager.sc_fast) {
        if (!tick)
            bsp_adc_trigger_sincos();
    } else if (!(tick & 1U)) {
        bsp_adc_trigger_sincos();
    } else {
        uint16_t a, b;
        uint32_t ts;
        if (bsp_enc_adc_read_timed(&a, &b, &ts))
            em_sincos_sample(&enc_manager, a, b, ts);
    }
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
#if XDR_PSIF_LIVE
        if (sample_ready && psif_busy())
            psif_capture();
#endif
    }
    sample_armed = gd_arm_current(&gate_drv);
    if (sample_armed && bsp_adc_sincos_active())
        sincos_valley();
    control_slot = sample_ready && sample_armed ? RUN_PEAK : SKIP_PEAK;
#if XDR_PSIF_LIVE
    // Arm ADC first. Keep the 1 kHz estimator outside the peak-to-PWM deadline.
    if (control_slot == RUN_PEAK && psif_busy())
        psif_process_frame();
#endif
}

static inline void tick_motor_checked(void) {
    bool tuning = motor.rl.state == MOTOR_RL_RUNNING;
    motor_tick(&motor);
    if (tuning && motor.rl.state == MOTOR_RL_FAILED) {
        switch (motor.rl.result) {
        case CAL_UNDERVOLTAGE: gd_trip(&gate_drv, FAULT_UNDERVOLTAGE); break;
        case CAL_OVERVOLTAGE:  gd_trip(&gate_drv, FAULT_OVERVOLTAGE); break;
        case CAL_OVERCURRENT:  gd_trip(&gate_drv, FAULT_OVERCURRENT); break;
        default: break;
        }
    }
}

static void motors_main_tick(void) {
    pwm_timing_run(motor.mode != MOTOR_IDLE);
    if (pwm_maxima.running)
        pwm_timing.phase = motor.pwm.enabled ? PWM_STEADY : PWM_STARTUP;
    if (control_slot == WAIT_VALLEY && gate_drv.enable)
        missed_pwm_update();
    const bool run = control_slot == RUN_PEAK;
    control_slot = WAIT_VALLEY;
    if (!run)
        return;

    eMotorState requested = motor.mode == MOTOR_STARTING ? motor.pending_config.mode : motor.mode;
    if (requested >= MOTOR_CURRENT_MODE && (feedback_error = em_feedback_error(&enc_manager))) {
        bool can_failover = motor.param.sensorless == SENSORLESS_HFISMO &&
            motor.param.rotor_enc != ENC_NONE &&
            motor.sl.stage == 3u && motor.sl.fault_code == 0u &&
            (requested == MOTOR_SPEED_MODE || requested == MOTOR_CURRENT_MODE);
        if (can_failover) {
            feedback_error = NULL;
        } else {
            gd_trip(&gate_drv, FAULT_OBS_RUN);
            feedback_error = NULL;
            return;
        }
    }
#if XDR_PSIF_LIVE
    if (psif_busy()) {
        psif_tick();
        return;
    }
#endif
    _Static_assert(MC_SLOT_FAST + 1 == sizeof(pwm_maxima.slot) / sizeof(pwm_maxima.slot[0]),
                   "PWM timing slot count");
    pwm_timing.slot = motor.medium_slot < MC_SLOT_FAST ? motor.medium_slot : MC_SLOT_FAST;
    const bool paired = motor_diagnostic_running();
    bool sl_primary_before = requested >= MOTOR_CURRENT_MODE &&
        motor.param.sensorless == SENSORLESS_HFISMO &&
        (motor.param.rotor_enc == ENC_NONE || motor.sl.failover != 0u || motor.sl.cal_force != 0u);
    tick_motor_checked();
    if (sl_primary_before && motor.mode == MOTOR_IDLE &&
        motor.sl.fault_code != 0u && motor.sl.fault_code != 6u &&
        !enc_manager.cal.active && gate_drv.fault == FAULT_NONE) {
        gd_trip(&gate_drv, FAULT_OBS_RUN);
    }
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

/* ============================================================================
 * 3. Fault Callback & Diagnostic Capture
 * ========================================================================== */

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
        .obs_cause = feedback_error,
        .age_us = fault == FAULT_OBS_RUN ? bsp_elapsed_us(bsp_time_us(), enc_manager.raw_sample.ts_us) : 0U,
        .sin_raw = enc_manager.sc_a, .cos_raw = enc_manager.sc_b,
        .sc_delta = enc_manager.sc_delta, .sc_dt_us = enc_manager.sc_dt_us,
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
    if (fault == FAULT_OVERCURRENT) {
        reason = CAL_OVERCURRENT;
        tMotorRl *rl = &motor.rl;
        if (rl->state == MOTOR_RL_RUNNING && rl->diagnostic) {
            rl->diagnostic_peak = fmaxf(rl->diagnostic_peak, feedback);
            rl->diagnostic_overcurrent_phase = rl->solve_pending
                ? rl->spectral.debug.last_stage
                : (rl->spectral.tick ? rl->spectral.phase : XMC_IDLE);
        }
    }
    if (fault == FAULT_OVERVOLTAGE)  reason = CAL_OVERVOLTAGE;
    if (fault == FAULT_UNDERVOLTAGE) reason = CAL_UNDERVOLTAGE;
    if (fault == FAULT_OVERTEMP)     reason = CAL_OVERTEMP;

    if (enc_manager.cal.active || enc_manager.cal.fit_pending)
        em_cal_abort(&enc_manager, reason);
    else if (motor.rl.state == MOTOR_RL_RUNNING)
        motor_rl_abort(&motor, reason);
    else
        motor_stop(&motor);
#if XDR_PSIF_LIVE
    if (psif_busy())
        psif_stop();
#endif
}

/* ============================================================================
 * 4. Initialization, Parameter Application & Foreground Main Loop
 * ========================================================================== */

bool app_main_init(void) {
    bsp_time_init();

    if (!param_init(&param))
        return false;
    if (!bsp_adc_select_sincos(param.value.rotor_enc == ENC_SINCOS))
        return false;
    if (!param.recovery_required &&
        (em_enc_is_spi(param.value.rotor_enc) || param.value.rotor_enc == ENC_INT))
        encoder_spi_start();

    // Clamp old records to the immutable board limits before validating.
    param.value.undervoltage_threshold = fmaxf(MIN_VOLTAGE, param.value.undervoltage_threshold);
    param.value.overvoltage_threshold = fminf(MAX_VOLTAGE, param.value.overvoltage_threshold);
    param.value.overtemp_threshold = fminf(MAX_TEMPERATURE, param.value.overtemp_threshold);
    if (param.legacy_current_pi) {
        tParameter migrated = param.value;
        if (motor_current_tune(&migrated, PWM_FREQ))
            param.value = migrated;
    }

    if (!fault_log_init())
        return false;
    dm_data_init(&obs_service, &obs_data);
    if (!comm_init(&comm))
        return false;
    return gd_init(&gate_drv);
}

static eApplyResult app_config_check(const tParameter *p) {
    if (!(p->mit_kp >= 0 && p->mit_kp <= p->mit_kpmax)) return APPLY_MIT_KP;
    if (!(p->mit_kd >= 0 && p->mit_kd <= p->mit_kdmax)) return APPLY_MIT_KD;
    if (!comm_can_valid(p)) return APPLY_CAN;
    if (!gd_limits_valid(p)) return APPLY_LIMITS;
    if (!em_config_valid(p)) return APPLY_ENCODER;
    return mc_config_valid(p, &motor.timing) ? APPLY_OK : APPLY_MOTOR;
}

// Main-loop only. Block new enables before releasing the interrupt mask.
static bool pause_idle_control(void) {
    uint32_t token = bsp_critical_enter();
    if (motor.mode != MOTOR_IDLE || motor.pwm.enabled || gate_drv.enable) {
        bsp_critical_exit(token);
        return false;
    }
    pwm_suspend_updates();
    sample_armed = false;
    control_slot = WAIT_VALLEY;
    gate_drv.sp.valid = false;
    gate_drv.sample_ready = false;
    bsp_critical_exit(token);
    return true;
}

static void resume_idle_control(void) {
    uint32_t token = bsp_critical_enter();
    pwm_register_callback(motors_main_tick, arm_current_frame);
    bsp_critical_exit(token);
}

bool app_store_parameters(bool restore_defaults) {
    // Defaults select SPI and would drive PA7 on the next boot.
    if (restore_defaults && bsp_adc_sincos_active())
        return false;
    if (!restore_defaults && (param.pending || app_config_check(&param.value) != APPLY_OK))
        return false;
    if (!pause_idle_control())
        return false;
    bool ok = restore_defaults ? param_reset(&param) : param_save(&param);
    if (!ok)
        resume_idle_control();
    return ok; // On success keep dispatch suspended until system reset.
}

eApplyResult app_main_config(uint8_t port) {
    if (!param.pending)
        return APPLY_EMPTY;
    tParameter candidate;
    if (!param_take_candidate(&param, port, &candidate))
        return APPLY_BUSY;

    const tParameter *old = &motor.param;
    bool bandwidth = candidate.clbw_coef != old->clbw_coef ||
        candidate.dclbw != old->dclbw || candidate.qclbw != old->qclbw;
    bool plant = candidate.motor_rs != old->motor_rs ||
        candidate.motor_ld != old->motor_ld || candidate.motor_lq != old->motor_lq;
    bool coordinates = candidate.rotor_enc != old->rotor_enc ||
        candidate.motor_polepairs != old->motor_polepairs || candidate.theta_offset != old->theta_offset ||
        candidate.positive_dir != old->positive_dir || candidate.sensorless != old->sensorless ||
        candidate.sincos_ratio != old->sincos_ratio;
    if (!mc_ripple_valid(&candidate) || (candidate.ripple_order1 && (plant || coordinates)))
        return APPLY_RIPPLE;

    bool missing = candidate.dclkp == 0 && candidate.dclki == 0 &&
                   candidate.qclkp == 0 && candidate.qclki == 0;
    bool automatic = candidate.dclbw > 0 && candidate.qclbw > 0;
    if (automatic && (bandwidth || plant || missing) &&
        !motor_current_tune(&candidate, 1.0f / motor.timing.dt))
        return APPLY_CURRENT_PI;

    eApplyResult result = app_config_check(&candidate);
    if (result != APPLY_OK)
        return result;
    if (!pause_idle_control())
        return APPLY_BUSY;

    motor_apply_idle_config(&motor, &candidate);
    if ((candidate.rotor_enc == ENC_SINCOS) != bsp_adc_sincos_active())
        gate_drv.ready = false; // Hardware ownership changes only on reboot.
    em_apply_calibration(&enc_manager, &candidate);
    param.value = candidate;
    gd_configure(&gate_drv, &param.value);
    resume_idle_control();
    return APPLY_OK;
}

static void app_param_apply(void) {
    pwm_register_callback(NULL, NULL);
    gd_configure(&gate_drv, &param.value);
    // Never claim a default CAN address when the stored identity is unknown.
    bool bus_ready = !param.recovery_required && comm_motor_start(&comm, &param.value);
    bool encoder_ready = !param.recovery_required &&
                         em_init(&enc_manager, &param.value, &motor, &gate_drv);
    gate_drv.ready = bus_ready && encoder_ready;

    tMotorTiming motor_timing = {
        .dt = T_PWM,
        .modulation_limit = gd_modulation_limit(&gate_drv),
        .medium_div = 10,
    };
    const tParameter *startup = &param.value;
    if (!mc_config_valid(startup, &motor_timing)) {
        gate_drv.ready = false;
        startup = param_defaults();
    }
    motor_init(&motor, startup, &motor_timing, &motor_ops);
#if XDR_PSIF_LIVE
    psif_bind(&enc_manager);
#endif
    if (param.recovery_required)
        gd_trip(&gate_drv, FAULT_PARAM_STORAGE);
    pwm_register_callback(motors_main_tick, arm_current_frame);
}

static void drain_dual_sensorless_shadow(void) {
    while (motor.sl.q_tail != motor.sl.q_head) {
        uint8_t t = motor.sl.q_tail;
        float ia = motor.sl.q[t].ia, ib = motor.sl.q[t].ib;
        float enc_th = motor.sl.q[t].enc_th;
        motor.sl.last_vfund.alpha = motor.sl.q[t].va;
        motor.sl.last_vfund.beta = motor.sl.q[t].vb;
        motor.sl.q_tail = (uint8_t)((t + 1u) & 15u);
        if (!motor.sl.failover) {
            motor.sl.hfi_on = 0u;
            motor.sl.theta_hfi = enc_th;
            motor.sl.omega_hfi = motor.sensor.rotor.vel_e;
            motor.sl.hfi_int = motor.sensor.rotor.vel_e;
        }
        (void)sl_post(&motor.sl, &motor.param, ia, ib);
        if (!motor.sl.failover) {
            /* HFI injection is intentionally silenced in healthy dual mode: suppress HFI-only faults. */
            motor.sl.hfi_bad = 0u;
            motor.sl.div_bad = 0u;
            motor.sl.fault_code = 0u;
            motor.sl.obs_fault = 0.0f;
            if (motor.sl.stage < 3u) {
                motor.sl.stage = 3u;
                motor.sl.obs_stage = 3.0f;
            }
        }
    }
}

void app_main_start(void) {
    app_param_apply();
    while (1) {
        gd_loop_task(&gate_drv, motor.ctrl.current_fb);
        motor_rl_poll(&motor);
        if (bsp_adc_sincos_active()) {
            // Raw pair, calibrated vector and angle in one USB frame must match.
            uint32_t key = bsp_critical_enter();
            sc_snapshot = sc_observation;
            bsp_critical_exit(key);
        }
        app_cmd_loop_task(&cmd_services);
        em_loop_task(&enc_manager);
        drain_dual_sensorless_shadow();

        // Only foreground can hand ADC2 back to the ISR after a sweep/abort.
        if (bsp_adc_sincos_active() && !enc_manager.sc_fast) {
            if (em_sc_tracking(&enc_manager)) {
                enc_manager.sc_fast = true;
                continue;
            }
            static uint32_t last_sc_ms;
            uint16_t a, b;
            uint32_t ts;
            if (bsp_enc_adc_read_timed(&a, &b, &ts)) {
                last_sc_ms = bsp_time_ms();
                em_sincos_sample(&enc_manager, a, b, ts);
            } else if (bsp_time_ms() - last_sc_ms > 10U) {
                enc_manager.raw_sample.referenced = false;
                sc_observation = (tScObservation){0};
            }
        }
        fault_log_led(gate_drv.fault, gate_drv.enable);
    }
}
