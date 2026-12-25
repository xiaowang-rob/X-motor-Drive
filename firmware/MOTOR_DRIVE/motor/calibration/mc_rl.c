#include "mc_motor.h"
#include "bsp_critical.h"
#include "rs_bench.h"
#if XDR_DISCRETE_PI
#include "mc_discrete_pi.h"
#endif

#define RL_DUTY_MAX 0.5f             // 留出同幅值 HFI 叠加所需调制余量
#define RS_WINDOW_MS 16.0f            // 12 个窗口构成单程线性扫幅
#define RS_TRANSITION_MS 600.0f      // 以低点励磁拖动 120° 电角
#define RS_SEARCH_RANGE_TIME_S 4.0f  // 搜索时从零扫到占空比上限的时间
#define RS_ALIGN_MS 250.0f           // 高点励磁建立后等待转子稳定
#define RS_RANGE_MIN 0.02f           // 电阻合理下限 (Ω)
#define RS_RANGE_MAX 10.0f           // 电阻合理上限 (Ω)
#define RS_PHASE_DIFF_THR_COEF 0.1f  // 三相电阻差异阈值 = 0.1

#define LS_INJECT_FREQ_HZ 1000U // 注入频率 (Hz)
#define LS_ALIGN_MS 100.0f      // 对齐持续时间
#define LS_RANGE_MIN 20e-6f     // 电感合理下限(H)
#define LS_RANGE_MAX 300e-6f    // 电感合理上限 (H)
#define RL_DIAG_L_REFERENCE_A 6.0f  // 频域 L 沿用原 6 A 诊断工况
#define RL_L_SEARCH_WINDOW_S 0.25f
#define RL_L_SETTLE_TAIL_S 0.05f
#define RL_L_VOLTAGE_SLEW_V_PER_S 15.0f
#define RL_L_VOLTAGE_MAX_BUS_FRACTION 0.10f
#define LS_AVG_CYCLES 5         // 平均滤波次数

static bool rl_can_start(const tMotorCtrl *motor, float current, tMotorRlLimits limits) {
    return motor->mode == MOTOR_IDLE && isfinite(current) &&
        current > 0.0f && current <= motor->param.motor_rated_current &&
        current <= limits.max_current && limits.min_voltage > 0.0f &&
        limits.max_voltage > limits.min_voltage;
}

static bool rl_activate(tMotorCtrl *motor, tMotorRlLimits limits,
                        bool diagnostic, bool apply_allowed) {
    tMotorRl *tune = &motor->rl;
    const tCmdCfg config = {.mode = MOTOR_OPENLOOP};
    uint32_t token = bsp_critical_enter();
    bool accepted = motor_cmd_cfg(motor, &config);
    if (accepted) {
        motor->sensor.current_alpha = 1.0f;
        tune->result = CAL_OK;
        tune->limits = limits;
        tune->solve_pending = false;
        tune->diagnostic = diagnostic;
        tune->apply_allowed = apply_allowed;
        tune->state = MOTOR_RL_RUNNING;
    }
    bsp_critical_exit(token);
    return accepted;
}

#ifndef XDR_SPECTRAL_RL_ONLY
bool motor_rl_sweep_start(tMotorCtrl *motor, float current, tMotorRlLimits limits) {
    if (!rl_can_start(motor, current, limits))
        return false;
    tMotorRl *tune = &motor->rl;
    float ts = motor->timing.dt;
    float samples = 1.0f / (LS_INJECT_FREQ_HZ * ts);
    uint16_t n = (uint16_t) fminf(65535.0f, fmaxf(8.0f, samples + 0.5f));
    tTune_rl_cfg cfg = {
        .current_limit = current,
        .duty_max = RL_DUTY_MAX,
        .dt = ts,
        .search_duty_step = RL_DUTY_MAX * ts / RS_SEARCH_RANGE_TIME_S,
        .window_ticks = (uint32_t)(RS_WINDOW_MS / 1000.0f / ts),
        .transition_ticks = (uint32_t)(RS_TRANSITION_MS / 1000.0f / ts),
        .rs_align_ticks = (uint32_t)(RS_ALIGN_MS / 1000.0f / ts),
        .ls_align_ticks = (uint32_t)(LS_ALIGN_MS / 1000.0f / ts),
        .timeout_ticks = (uint32_t) (10.0f / ts),
        .rs_min = RS_RANGE_MIN,
        .rs_max = RS_RANGE_MAX,
        .rs_phase_diff_thr_coef = RS_PHASE_DIFF_THR_COEF,
        .omega_h = MATH_2PI / (n * ts),
        .omega_dt = MATH_2PI / n,
        .n_per_cycle = n,
        .avg_cycles = LS_AVG_CYCLES,
        .ls_min = LS_RANGE_MIN,
        .ls_max = LS_RANGE_MAX,
    };
    tune_rl_init(&tune->rl_ctx, cfg);
    if (tune->rl_ctx.state != TO_RUNNING)
        return false;

    return rl_activate(motor, limits, false, true);
}
#endif

static void rs_begin(tMotorRl *t, float current) {
    rs_trace = (tRsTrace){.limit = current};
    rs_fit = (tRsFit){0};
    rs_drive = (tRsDrive){0};
#if XDR_RS_BENCH
    rs_windows[0].count = rs_windows[1].count = 0;
#endif
    t->staircase = true;
    t->rs_hold_bus = 0;
    t->diagnostic_gain = 1;
}

static bool rl_spectral_start(tMotorCtrl *motor, float current, tMotorRlLimits limits,
                              bool apply_allowed, bool precise) {
    if (!rl_can_start(motor, current, limits))
        return false;

    tMotorRl *tune = &motor->rl;
    if (precise && (!tune_positive(motor->param.motor_rs) ||
        !tune_positive(motor->param.motor_ld) || !tune_positive(motor->param.motor_lq) ||
        !motor->sensor.encoder_enabled || !(motor->sensor.polepairs > 0) ||
        !isfinite(motor->sensor.commutation_offset))) return false;
    tune->precision = (tPrecisionRl){.active=precise};
    xmc_cfg_t *cfg = &tune->spectral_cfg;
    xmc_default_config(cfg);
    cfg->fs = 1.0f / motor->timing.dt;
    cfg->i_cal = 0.55f * current;
    const float l_reference_limit = fminf(current, RL_DIAG_L_REFERENCE_A);
    cfg->i_cal_l = 0.55f * l_reference_limit;
    cfg->rs_est = tune_positive(motor->param.motor_rs) ? motor->param.motor_rs : 0.05f;
    float l = 0.5f * (motor->param.motor_ld + motor->param.motor_lq);
    cfg->l_est = tune_positive(l) ? l : 120e-6f;
    // 选离散频率，在 20 kHz 下两半窗都包含整周期。
    float suggested = cfg->rs_est / (10.0f * MATH_2PI * cfg->l_est);
    cfg->f_r = suggested >= 7.5f ? 10.0f : (suggested >= 3.5f ? 5.0f : 2.0f);
    cfg->n_r_cycles = 4.0f;
    cfg->r_two_levels = true;
    cfg->r_bias_fraction = 0.80f;
    cfg->r_ac_min = 0.10f;
    cfg->t_settle = 0.75f;
    cfg->t_l_settle = RL_L_SEARCH_WINDOW_S;
    cfg->t_max = 15.0f;
    if (xmc_init(&tune->spectral, cfg) != XMC_OK)
        return false;
    xmc_start(&tune->spectral);
    tune->sample_sin = 0.0f;
    tune->sample_cos = 1.0f;
    tune->r_tail_ticks = (uint32_t)(0.15f / motor->timing.dt);
    tune->l_tail_ticks = (uint32_t)(RL_L_SETTLE_TAIL_S / motor->timing.dt);
    tune->diagnostic_limit = current;
    tune->spectral.debug.requested_limit_a = current;
    tune->spectral.debug.l_reference_limit_a = l_reference_limit;
    tune->diagnostic_gain = tune->diagnostic_peak = 0.0f;
    tune->diagnostic_gain_locked = false;
    tune->diagnostic_overcurrent_phase = XMC_IDLE;
    tune->staircase = false;
    tune->hfi_probe = false;
    tune->hfi_noenc = false;
#if XDR_RS_BENCH
    tune->rs_only = false;
    tune->low_axis = 0;
#endif
    if (precise) {
        if (motor->timing.dt != .00005f) return false;
        rs_begin(tune, current);
    } else if (apply_allowed && current >= 1.5f && current <= 5.0f && motor->timing.dt == 0.00005f &&
        0.75f * current * cfg->rs_est <= 0.65f) {
        tune->precision = (tPrecisionRl){
            .active = true,
            .r_current = current,
            .voltage_limit = fminf(0.10f * motor->vbus, fmaxf(0.65f, 1.8f * current * cfg->rs_est)),
        };
        tune->hfi_noenc = true;
        rs_begin(tune, current);
    }
    return rl_activate(motor, limits, true, apply_allowed);
}

#if XDR_RS_BENCH
bool motor_low_rs_start(tMotorCtrl *motor, unsigned axis, tMotorRlLimits limits) {
    const float limit = 1.5f;
    if (!axis || axis > 6 || !rl_can_start(motor, limit, limits) ||
        motor->timing.dt != .00005f)
        return false;
    tMotorRl *t = &motor->rl;
    t->precision = (tPrecisionRl){0};
    rs_begin(t, limit);
    t->rs_only = true;
    t->low_axis = axis;
    t->low_command = 0;
    t->spectral = (xmc_t){0};
    t->diagnostic_peak = 0;
    t->diagnostic_limit = limit;
    t->diagnostic_overcurrent_phase = XMC_IDLE;
    return rl_activate(motor, limits, true, false);
}

bool motor_rs_bench_start(tMotorCtrl *motor, float current, tMotorRlLimits limits) {
    if (!rl_can_start(motor, current, limits) || current < 3 || current > 5 ||
        motor->timing.dt != 0.00005f)
        return false;
    tMotorRl *t = &motor->rl;
    t->precision = (tPrecisionRl){0};
    rs_begin(t, current);
    t->rs_only = true;
    t->low_axis = 0;
    t->spectral = (xmc_t){0};
    t->diagnostic_peak = 0;
    t->diagnostic_limit = current;
    t->diagnostic_overcurrent_phase = XMC_IDLE;
    return rl_activate(motor, limits, true, false);
}
#endif

bool motor_rl_start(tMotorCtrl *motor, float current, tMotorRlLimits limits) {
    return rl_spectral_start(motor, current, limits, true, false);
}

bool motor_rl_precision_start(tMotorCtrl *motor, float current, tMotorRlLimits limits) {
    return rl_spectral_start(motor, current, limits, true, true);
}

bool motor_rl_diagnostic_start(tMotorCtrl *motor, float current, tMotorRlLimits limits) {
    return rl_spectral_start(motor, current, limits, false, false);
}

void motor_rl_abort(tMotorCtrl *motor, eCalibrationResult result) {
    uint32_t token = bsp_critical_enter();
    if (motor->rl.state == MOTOR_RL_RUNNING) {
        motor_stop(motor);
        motor->rl.result = result;
    }
    bsp_critical_exit(token);
}

static bool finish_transition(tMotorCtrl *motor, xmc_phase_t previous) {
    tMotorRl *tune = &motor->rl;
    xmc_t *spectral = &tune->spectral;
    if (previous != spectral->phase && spectral->phase != XMC_R_MEASURE) {
        // Restore the low-level gain after the zero-vector solve interval.
        tune->diagnostic_gain = spectral->phase == XMC_R_SETTLE && spectral->r_keep_bias ?
            tune->diagnostic_gain * spectral->r_handoff_gain : 0.0f;
        tune->diagnostic_gain_locked = false;
    }
    if (xmc_finished(spectral)) {
        const xmc_result_t *res = &spectral->res;
        bool valid = res->r_valid && res->l0_valid;
        tune->rl_vbus = motor->vbus;
        if (valid && (!tune->precision.active || tune->hfi_noenc) && tune->apply_allowed && !tune->hfi_probe) {
            tune->hfi_probe = true;
            tune->diagnostic_gain = 1.0f;
            tune->hfi_ticks = 0u;
            tune->hfi_cnt = 0u;
            tune->hfi_aa_s = tune->hfi_ba_s = tune->hfi_ab_s = tune->hfi_bb_s = 0.0f;
            spectral->v_alpha = spectral->v_beta = 0.0f;
            return true;
        }
        motor_stop(motor);
        tune->state = valid ? MOTOR_RL_DONE : MOTOR_RL_FAILED;
        tune->result = valid ? CAL_OK :
            (res->status == XMC_TIMEOUT ? CAL_TIMEOUT :
             tune->precision.active && res->status == XMC_L_SIGNAL_INSUFFICIENT ?
             CAL_LS_WEAK_SIGNAL : CAL_INVALID_DATA);
        return false;
    }
    return true;
}

// Foreground only. Interrupts stay enabled during fitting and matrix solves.
// A protection trip during evaluation wins over a successful calibration.
void motor_rl_poll(tMotorCtrl *motor) {
    tMotorRl *tune = &motor->rl;
    if (!tune->solve_pending)
        return;
    xmc_phase_t previous = tune->spectral.phase;
    if (tune->staircase) {
        if (!(tune->precision.active ? fit_staircase(true, tune->precision.voltage_limit * 1.05f)
                                     : rs_bench_fit())) {
            motor_rl_abort(motor, tune->precision.active ? CAL_RS_FIT_RESIDUAL : CAL_INVALID_DATA);
            return;
        }
        float span = rs_trace.points[rs_fit.last-1].u - rs_trace.points[rs_fit.first-1].u;
        if (!(span > 0)) {
            motor_rl_abort(motor, CAL_INVALID_DATA);
            return;
        }
        tPrecisionRl *p = &tune->precision;
        if (p->active) {
            terminal_trace[p->axis] = rs_trace;
            if (p->axis < 2) {
                ++p->axis;
                p->command = 0;
                p->aligned = false;
                p->align_ticks = p->stable_ticks = 0;
                tune->spectral.v_alpha = tune->spectral.v_beta = 0;
                rs_begin(tune, p->r_current);
                uint32_t key = bsp_critical_enter();
                if (tune->state == MOTOR_RL_RUNNING) tune->solve_pending = false;
                bsp_critical_exit(key);
                return;
            }
            if (!rs_common_fit(terminal_trace,p)) {
                motor_rl_abort(motor, CAL_RS_FIT_RESIDUAL);
                return;
            }
            if (!star_resistance(p->slope, &p->resistance)) {
                motor_rl_abort(motor, CAL_IMBALANCE);
                return;
            }
            p->seeded = false; // Reacquire after the DC field has decayed.
            xmc_start_l(&tune->spectral, p->resistance.rs, p->residual, p->consistency);
        } else {
            xmc_start_l(&tune->spectral, rs_fit.ohm, rs_fit.rms_v/span, rs_fit.direction);
        }
    } else {
        xmc_poll(&tune->spectral);
        tPrecisionRl *p = &tune->precision;
        if (p->active && !tune->hfi_noenc && xmc_finished(&tune->spectral))
            // Precision phasors are already expressed in the encoder dq frame.
            p->split = rotor_inductance(&tune->spectral, 0.f, p->maximum_motion,
                                         p->seeded, &p->inductance);
    }
    uint32_t token = bsp_critical_enter();
    if (tune->state == MOTOR_RL_RUNNING && tune->solve_pending) {
        tune->staircase = false;
        finish_transition(motor, previous);
        tune->solve_pending = false;
    }
    bsp_critical_exit(token);
}

// DC resistance uses terminal voltage/current, not a rotor-frame projection.
// Use the same static slip bound before and during each terminal sweep.
// Motion within a sampling window has a separate, much tighter limit.
#define RL_TERMINAL_SLIP_RAD .35f
#define RL_TERMINAL_DRIFT_RAD .035f

// Slew the stator field from the measured d axis to a terminal axis.
// Feedback bounds slip. A stalled rotor cannot advance to a DC measurement.
static bool align_terminal(tMotorCtrl *motor, float theta) {
    tMotorRl *t = &motor->rl;
    tPrecisionRl *p = &t->precision;
    if (!p->align_ticks) {
        p->field = p->anchor = theta;
        if (!p->axis) {
            p->voltage_limit = .10f * motor->vbus;
            p->r_current = fminf(t->diagnostic_limit, p->voltage_limit / motor->param.motor_rs);
            rs_trace.limit = p->r_current;
        }
    }
    if (++p->align_ticks > 50000U) { // 2.5 s per terminal at 20 kHz
        motor_rl_abort(motor, CAL_TIMEOUT);
        return false;
    }
    float target = p->axis * (MATH_2PI / 3.f);
    float delta = MATH_ANGLE_PI(target - p->field);
    float slip = fabsf(MATH_ANGLE_PI(p->field - theta));
    if (!(slip <= .8f)) {
        motor_rl_abort(motor, CAL_INVALID_DATA);
        return false;
    }
    // Allow initial magnetization before slewing at <= 4 electrical rad/s.
    if (p->align_ticks > 2000U && slip < .45f)
        p->field = MATH_ANGLE_2PI(p->field + MATH_CLAMP(delta, -.0002f, .0002f));
    float sn, cs;
    MATH_SIN_COS(p->field, &sn, &cs);
    const float *i = motor->sensor.is;
    float feedback = cs*(2*i[0]-i[1]-i[2])/3.f + sn*(i[1]-i[2])*MATH_INSQRT3;
    float reference = .35f*p->r_current * fminf(1.f,p->align_ticks/2000.f);
    float step = MATH_CLAMP((reference-feedback)*.001f, -.0003f, .0003f);
    p->command = MATH_CLAMP(p->command + step, 0.f, p->voltage_limit);
    t->spectral.v_alpha = cs*p->command;
    t->spectral.v_beta = sn*p->command;
    if (p->align_ticks <= 2000U || fabsf(delta) > .0003f ||
        fabsf(MATH_ANGLE_PI(target-theta)) > RL_TERMINAL_SLIP_RAD ||
        fabsf(MATH_ANGLE_PI(theta-p->anchor)) > RL_TERMINAL_DRIFT_RAD) {
        p->anchor = theta;
        p->stable_ticks = 0;
    } else if (++p->stable_ticks >= 2000U) {
        p->aligned = true;
    }
    return true;
}

bool mc_rl_tick(tMotorCtrl *motor, const tMcSample *sample) {
    tMotorRl *tune = &motor->rl;
    if (!(motor->vbus >= tune->limits.min_voltage)) {
        motor_rl_abort(motor, CAL_UNDERVOLTAGE);
        return false;
    }
    if (motor->vbus > tune->limits.max_voltage) {
        motor_rl_abort(motor, CAL_OVERVOLTAGE);
        return false;
    }
    float phase_peak = 0.0f;
    // Same protection threshold as gate_drv. The calibration request scales excitation.
    float trip_limit = tune->limits.max_current;
#if XDR_RS_BENCH
    if (tune->diagnostic && tune->rs_only)
        trip_limit = fminf(trip_limit, tune->diagnostic_limit);
#endif
    for (unsigned i = 0; i < 3; ++i) {
        float current = fabsf(sample->current[i]);
        if (!(current <= trip_limit)) {
            if (tune->diagnostic) {
                tune->diagnostic_peak = current;
                tune->diagnostic_overcurrent_phase = tune->solve_pending ? tune->spectral.debug.last_stage :
                    tune->spectral.tick == 0 ?
                    XMC_IDLE : tune->spectral.phase;
                tune->spectral.debug.last_stage = tune->diagnostic_overcurrent_phase;
                tune->spectral.debug.peak_phase_a = current;
                tune->spectral.debug.vbus_v = motor->vbus;
            }
            motor_rl_abort(motor, CAL_OVERCURRENT);
            return false;
        }
        phase_peak = fmaxf(phase_peak, current);
    }
    if (sample->startup_hold || !motor->pwm.enabled || tune->solve_pending)
        return true;

    // 去掉共模后，用与当前采样同一拍的相占空比重构 αβ 电压。
    float ua, ub, voltage_step = 0.0f;
    if (sample->pwm_period != 0U) {
        const uint16_t *compare = sample->pwm_compare;
        voltage_step = motor->vbus / sample->pwm_period;
        const float uv = ((int)compare[0] - (int)compare[1]) * voltage_step;
        const float uw = ((int)compare[0] - (int)compare[2]) * voltage_step;
        const float vw = ((int)compare[1] - (int)compare[2]) * voltage_step;
        ua = (uv + uw) / 3.0f;
        ub = vw * MATH_INSQRT3;
    } else {
        // Without compare feedback the previous duty scales with the new bus.
        const float ratio = motor->pwm.vbus > 0 ? motor->vbus / motor->pwm.vbus : 0;
        ua = motor->pwm.voltage.alpha * ratio;
        ub = motor->pwm.voltage.beta * ratio;
    }
    if (tune->diagnostic) {
        tPrecisionRl *p = &tune->precision;
        if (p->active && !tune->hfi_noenc) {
            if (!sample->angle_timed || !sample->angle_valid || !isfinite(sample->angle)) {
                motor_rl_abort(motor, CAL_ENCODER_SIGNAL);
                return false;
            }
            if (!sample->pwm_period || phase_peak > tune->diagnostic_limit) {
                motor_rl_abort(motor, !sample->pwm_period ? CAL_SAMPLE_SYNC : CAL_OVERCURRENT);
                return false;
            }
            float theta = sensor_electrical_angle(&motor->sensor, sample->angle, 0);
            if (tune->staircase) {
                if (!p->aligned) return align_terminal(motor, theta);
                // The field stays on the terminal axis. Check motion only
                // during each frozen-voltage settling/averaging window.
                if (rs_drive.tick == 4000U) p->anchor = theta;
                if (fabsf(MATH_ANGLE_PI(theta-p->axis*(MATH_2PI/3.f))) > RL_TERMINAL_SLIP_RAD ||
                    (rs_drive.tick >= 4000U && fabsf(MATH_ANGLE_PI(theta-p->anchor)) > RL_TERMINAL_DRIFT_RAD)) {
                    motor_rl_abort(motor, CAL_INVALID_DATA);
                    return false;
                }
            } else if (tune->spectral.phase != XMC_L_SETTLE) {
                if (!p->seeded) {
                    p->theta = theta;
                    p->seeded = true;
                }
                if (!(fabsf(MATH_ANGLE_PI(theta-p->theta)) <= .20f)) {
                    motor_rl_abort(motor, CAL_INVALID_DATA);
                    return false;
                }
                // Track the encoder during gain search. Freeze the projection
                // for each 20 ms DFT plus its preceding 10 ms settling tail.
                if (tune->spectral.n + 200U <= tune->spectral.n_skip) {
                    p->anchor = theta;
                    MATH_SIN_COS(theta, &p->d_sin, &p->d_cos);
                } else {
                    float motion = fabsf(MATH_ANGLE_PI(theta-p->anchor));
                    if (!(motion <= .035f)) {
                        motor_rl_abort(motor, CAL_INVALID_DATA);
                        return false;
                    }
                    p->maximum_motion = fmaxf(p->maximum_motion, motion);
                }
            }
        }
        if (p->active && tune->hfi_noenc && tune->staircase && !p->aligned) {
            float target = p->axis * (MATH_2PI / 3.f);
            if (!p->align_ticks) {
                p->field = p->axis ? (p->axis - 1u) * (MATH_2PI / 3.f) : 0.f;
                p->stable_ticks = 0u;
            }
            ++p->align_ticks;
            float delta = MATH_ANGLE_PI(target - p->field);
            if (p->align_ticks > 2000U)
                p->field = MATH_ANGLE_2PI(p->field + MATH_CLAMP(delta, -.00025f, .00025f));
            float sn, cs;
            MATH_SIN_COS(p->field, &sn, &cs);
            float i_proj = (2.0f * motor->sensor.is[0] - motor->sensor.is[1] - motor->sensor.is[2]) / 3.0f * cs +
                           (motor->sensor.is[1] - motor->sensor.is[2]) * MATH_INSQRT3 * sn;
            float i_hold = 0.55f * p->r_current;
            if (i_proj < i_hold && p->command < p->voltage_limit)
                p->command = fminf(p->voltage_limit, p->command + 0.00015f);
            else if (i_proj > i_hold * 1.15f)
                p->command = fmaxf(0.f, p->command - 0.00015f);
            tune->spectral.v_alpha = cs * p->command;
            tune->spectral.v_beta = sn * p->command;
            if (fabsf(delta) < 0.002f && ++p->stable_ticks >= 5000U) {
                p->aligned = true;
            }
            return true;
        }
        const float *i = motor->sensor.is;
        xmc_t *spectral = &tune->spectral;
        xmc_phase_t previous = spectral->phase;
        tune->diagnostic_peak = fmaxf(tune->diagnostic_peak, phase_peak);
        if (tune->hfi_probe) {
            float ia = (2.0f * i[0] - i[1] - i[2]) / 3.0f;
            float ib = (i[1] - i[2]) * MATH_INSQRT3;
            uint16_t t = tune->hfi_ticks++;
            if (t > 0u) {
                float di_a = ia - tune->hfi_last_ia;
                float di_b = ib - tune->hfi_last_ib;
                if (t >= 16u) {
                    uint32_t pd = (t - 2u) & 7u;
                    if (pd == 0u) { tune->hfi_da = di_a; tune->hfi_ba = di_b; }
                    else if (pd == 1u) {
                        tune->hfi_aa_s += 0.5f * (tune->hfi_da - di_a);
                        tune->hfi_ba_s += 0.5f * (tune->hfi_ba - di_b);
                    } else if (pd == 4u) { tune->hfi_ab = di_a; tune->hfi_bb = di_b; }
                    else if (pd == 5u) {
                        tune->hfi_ab_s += 0.5f * (tune->hfi_ab - di_a);
                        tune->hfi_bb_s += 0.5f * (tune->hfi_bb - di_b);
                        ++tune->hfi_cnt;
                    }
                }
            }
            tune->hfi_last_ia = ia;
            tune->hfi_last_ib = ib;
            if (t >= 160u) {
                if (tune->hfi_cnt >= 10u) {
                    float inv = 1.0f / (float)tune->hfi_cnt;
                    float aa = tune->hfi_aa_s * inv, bb = tune->hfi_bb_s * inv;
                    float ab = tune->hfi_ab_s * inv, ba = tune->hfi_ba_s * inv;
                    float tr = aa + bb;
                    float dc = aa - bb, ds = ba + ab;
                    float r = sqrtf(dc * dc + ds * ds);
                    if (tr > 0.4f && r > 0.05f * tr && r < 0.85f * tr) {
                        float k = (tr + r) / (tr - r);
                        float l0 = spectral->res.L0;
                        tune->precision.inductance.ld = 2.0f * l0 / (1.0f + k);
                        tune->precision.inductance.lq = 2.0f * k * l0 / (1.0f + k);
                        tune->precision.split = true;
                    }
                }
                tune->hfi_probe = false;
                motor_stop(motor);
                tune->state = MOTOR_RL_DONE;
                tune->result = CAL_OK;
                return false;
            }
            float vh = fminf(0.80f, 0.08f * motor->vbus);
            uint32_t ph = t & 7u;
            spectral->v_alpha = (ph == 0u) ? vh : (ph == 1u ? -vh : 0.0f);
            spectral->v_beta = (ph == 4u) ? vh : (ph == 5u ? -vh : 0.0f);
            return true;
        }
        if (tune->staircase) {
            rs_trace.peak = tune->diagnostic_peak;
            if (!sample->pwm_period) {
                motor_rl_abort(motor, CAL_SAMPLE_SYNC);
                return false;
            }
#if XDR_RS_BENCH
            rs_record(sample);
#endif
            // Freeze modulation only. CCR reconstruction and protection use live Vbus.
            if (!rs_drive.tick)
                tune->rs_hold_bus = 0;
            if (rs_drive.tick == 4000)
                tune->rs_hold_bus = motor->vbus;
            if (tune->rs_hold_bus && fabsf(motor->vbus-tune->rs_hold_bus) > 0.03f*tune->rs_hold_bus) {
                motor_rl_abort(motor, CAL_INVALID_DATA);
                return false;
            }
            bool running;
#if XDR_RS_BENCH
            if (tune->low_axis) {
                unsigned phase = (tune->low_axis-1U)/2U;
                float sign = tune->low_axis & 1U ? 1.f : -1.f;
                float x = phase ? -.5f*sign : sign;
                float y = phase ? (phase==1 ? sign : -sign)*MATH_SQRT3_2 : 0.f;
                running = rs_tick(x*ua+y*ub, sign*i[phase], &tune->low_command, true, .65f, .00015f);
                spectral->v_alpha = x*tune->low_command;
                spectral->v_beta = y*tune->low_command;
            } else
#endif
            if (p->active) {
                float x = p->axis ? -.5f : 1.f;
                float y = p->axis == 0 ? 0.f : (p->axis == 1 ? MATH_SQRT3_2 : -MATH_SQRT3_2);
                running = rs_tick(x*ua+y*ub, i[p->axis], &p->command, false, p->voltage_limit,
                                  fmaxf(.00015f, p->voltage_limit / 3000.f));
                spectral->v_alpha = x*p->command;
                spectral->v_beta = y*p->command;
            } else {
                running = rs_tick(ua, i[0], &spectral->v_alpha, false, .65f, .00015f);
            }
            if (running)
                return true;
            if (rs_trace.count != 14) {
                motor_rl_abort(motor, p->active ? CAL_NOISE : CAL_INVALID_DATA);
                return false;
            }
#if XDR_RS_BENCH
            if (tune->rs_only) {
                motor_stop(motor);
                tune->state = MOTOR_RL_DONE;
                tune->result = CAL_OK;
                return false;
            }
#endif
            tune->solve_pending = true;
            return true;
        }
        // 按校准电流设定激励目标，用实测电流锁住增益。回退可以在采样窗内继续，
        // 解调始终使用实际 PWM 重构的电压。
        const bool resistance = previous == XMC_R_SETTLE || previous == XMC_R_MEASURE;
        if (resistance) {
            const float target = tune->diagnostic_limit * (spectral->r_high ? 0.80f : 0.44f);
            // 搜索结束后留出 150 ms 沉降，采样窗内不再抬升激励。
            const uint32_t settle_tail = tune->r_tail_ticks;
            if (phase_peak > target) {
                tune->diagnostic_gain *= 0.998f;
                tune->diagnostic_gain_locked = true;
            } else if (previous == XMC_R_SETTLE && !tune->diagnostic_gain_locked &&
                       spectral->n + settle_tail < spectral->n_end) {
                // 以实际电流决定何时停止升压，旧 Rs 仅用于标定增益尺度。
                const float reference = fmaxf(spectral->v_r, 1e-6f);
                const float gain_cap = 0.10f * motor->vbus / reference;
                tune->diagnostic_gain = fminf(gain_cap,
                    tune->diagnostic_gain + 3.0f * motor->timing.dt / reference);
            }
        } else if (previous == XMC_L750 || previous == XMC_L1000) {
            const float soft_limit = 0.68f * spectral->debug.l_reference_limit_a;
            const uint32_t settle_tail = tune->l_tail_ticks;
            if (phase_peak > soft_limit) {
                tune->diagnostic_gain *= 0.98f;
                tune->diagnostic_gain_locked = true;
            } else if (!tune->diagnostic_gain_locked &&
                       spectral->n + settle_tail < spectral->n_skip) {
                // 按电压斜率搜索，允许超过先验计算出的幅值。
                const float reference = fmaxf(1e-6f,
                    previous == XMC_L750 ? spectral->v_l : spectral->v_l2);
                const float gain_cap = RL_L_VOLTAGE_MAX_BUS_FRACTION * motor->vbus / reference;
                tune->diagnostic_gain = fminf(gain_cap, tune->diagnostic_gain +
                    RL_L_VOLTAGE_SLEW_V_PER_S * motor->timing.dt / reference);
            }
        }
        // This peak consumes the previous peak's current and applied CCRs.
        float ref_sin = tune->sample_sin, ref_cos = tune->sample_cos;
        tune->sample_sin = spectral->drive_sin;
        tune->sample_cos = spectral->drive_cos;
        float ia = (2.0f * i[0] - i[1] - i[2]) / 3.0f;
        float ib = (i[1] - i[2]) * MATH_INSQRT3;
        if (p->active && p->seeded) {
            float id = ia*p->d_cos + ib*p->d_sin;
            float ud = ua*p->d_cos + ub*p->d_sin;
            ib = ib*p->d_cos - ia*p->d_sin;
            ub = ub*p->d_cos - ua*p->d_sin;
            ia = id;
            ua = ud;
        }
        xmc_sample_paired(spectral, ia, ib, ua, ub, ref_sin, ref_cos);
        if (p->active && !tune->hfi_noenc && (previous == XMC_L750 || previous == XMC_L1000)) {
            // Separate bipolar d*cos and q*sin windows. Sum the two complex
            // responses in the same rotor basis by linear superposition.
            // Each window includes its own gain search and integer-cycle DFT.
            float drive = p->quadrature ? spectral->v_beta : spectral->v_alpha;
            spectral->v_alpha = drive * (p->quadrature ? -p->d_sin : p->d_cos);
            spectral->v_beta = drive * (p->quadrature ? p->d_cos : p->d_sin);
            if (spectral->n >= spectral->n_end) {
                if (!p->quadrature) {
                    p->quadrature = true;
                    spectral->n = 0; // retain the d phasors for the matrix solve
                    tune->diagnostic_gain = 0;
                    tune->diagnostic_gain_locked = false;
                    return true;
                }
                p->quadrature = false;
            }
        }
        // Only settling boundaries need synchronous excitation handoff.
        if (spectral->n >= spectral->n_end) {
            spectral->debug.last_stage = previous;
            spectral->debug.peak_phase_a = tune->diagnostic_peak;
            spectral->debug.vbus_v = motor->vbus;
            if (previous == XMC_R_MEASURE) {
                xmc_debug_r_t *debug = spectral->r_high ? &spectral->debug.r : &spectral->debug.r_low;
                debug->gain = tune->diagnostic_gain;
            } else if (previous == XMC_L750)
                spectral->debug.l750.gain = tune->diagnostic_gain;
            else if (previous == XMC_L1000)
                spectral->debug.l1000.gain = tune->diagnostic_gain;
            if (previous == XMC_R_MEASURE || previous == XMC_L750 || previous == XMC_L1000) {
                tune->solve_pending = true;
                return true;
            }
            xmc_poll(spectral);
            return finish_transition(motor, previous);
        }
        return true;
    }
#ifdef XDR_SPECTRAL_RL_ONLY
    // A non-spectral state cannot be entered in this build.
    motor_rl_abort(motor, CAL_INVALID_DATA);
    return false;
#else
    float sin = motor->sensor.sin, cos = motor->sensor.cos;
    eTuneOneState state = tune_rl_update(&tune->rl_ctx,
                                       motor->sensor.i_dq.d,
                                       motor->sensor.i_dq.q,
                                       ua * cos + ub * sin,
                                       ub * cos - ua * sin, voltage_step);
    if (state != TO_RUNNING) {
        eCalibrationResult result;
        switch (state) {
            case TO_DONE: result = CAL_OK; break;
            case TO_DATA_IMBALANCE: result = CAL_IMBALANCE; break;
            case TO_DATA_NOISE: result = CAL_NOISE; break;
            case TO_RS_CROSS_CURRENT: result = CAL_RS_CROSS_CURRENT; break;
            case TO_RS_FIT_RESIDUAL: result = CAL_RS_FIT_RESIDUAL; break;
            case TO_LS_WEAK_SIGNAL: result = CAL_LS_WEAK_SIGNAL; break;
            case TO_TIMEOUT: result = CAL_TIMEOUT; break;
            default: result = CAL_INVALID_DATA; break;
        }
        tune->rl_vbus = motor->vbus;
        motor_stop(motor);
        tune->result = result;
        tune->state = state == TO_DONE ? MOTOR_RL_DONE : MOTOR_RL_FAILED;
        return false;
    }

    tCmdValue next = {.mode = MOTOR_OPENLOOP};
    next.value.openloop.value = tune->rl_ctx.cmd.theta_e;
    next.value.openloop.duty = tune->rl_ctx.cmd.duty;
    // This command belongs to the next PWM period, not the motion slot.
    motion_accept(&motor->motion, &next, &motor->param);
    return true;
#endif
}

bool motor_current_tune(tParameter *p, float pwm_hz) {
    if (!p || !tune_positive(pwm_hz) ||
        !tune_positive(p->motor_rs) || !tune_positive(p->motor_ld) ||
        !tune_positive(p->motor_lq) || !tune_positive(p->dclbw) ||
        !tune_positive(p->qclbw) || !tune_positive(p->clbw_coef) ||
        p->clbw_coef > 1.0f)
        return false;

    // Bandwidth inputs are rad/s. Reserve phase for the one-frame feedback
    // delay, half-frame PWM latch and the current filter.
    const float ceiling = MATH_2PI * pwm_hz / 36.0f;
    const float wd = fminf(p->clbw_coef * p->dclbw, ceiling);
    const float wq = fminf(p->clbw_coef * p->qclbw, ceiling);
#if XDR_DISCRETE_PI
    const float ki_d = wd * p->motor_rs, ki_q = wq * p->motor_rs;
    const float kp_d = mc_discrete_kp(ki_d, p->motor_rs, p->motor_ld, pwm_hz);
    const float kp_q = mc_discrete_kp(ki_q, p->motor_rs, p->motor_lq, pwm_hz);
#else
    const float kp_d = wd * p->motor_ld, ki_d = wd * p->motor_rs;
    const float kp_q = wq * p->motor_lq, ki_q = wq * p->motor_rs;
#endif
    const float filter_hz = fminf(6.0f * fmaxf(wd, wq) / MATH_2PI, pwm_hz / 8.0f);
    const float alpha = -expm1f(-MATH_2PI * filter_hz / pwm_hz);
    if (!tune_positive(kp_d) || !tune_positive(ki_d) ||
        !tune_positive(kp_q) || !tune_positive(ki_q) || !tune_positive(alpha))
        return false;
    p->dclkp = kp_d;
    p->dclki = ki_d;
    p->qclkp = kp_q;
    p->qclki = ki_q;
    p->cfalpha = alpha;
    return true;
}

// Idle-only model-based tuning. No PWM, test motion or persistent writes.
// The speed PI drives peak Iq. Match J*s^2+(B+Kt*Kp)*s+Kt*Ki
// to a critically damped pair for fixed gain. Scheduled mode separates
// disturbance rejection (s coefficient) from integral action (constant).
eCalibrationResult motor_controller_tune(tMotorCtrl *m, tParameter *settings, const tMechanicalFit *fit) {
    if (!m || !settings) return CAL_INVALID_REQUEST;
    if (m->mode != MOTOR_IDLE || m->pwm.enabled || m->rl.state == MOTOR_RL_RUNNING)
        return CAL_BUSY;
    tParameter p = m->param;
    if (!mc_config_valid(&p, &m->timing) ||
        !motor_current_tune(&p, 1.f/m->timing.dt)) return CAL_INVALID_DATA;
    if (fit) {
        p.motor_j = fit->j;
        p.motor_b = fit->b;
        const float kt = mc_torque_constant(&p);
        if (!tune_positive(p.motor_j) || !tune_positive(kt) ||
            !isfinite(p.motor_b) || p.motor_b < 0) return CAL_INVALID_DATA;
        const float inner = fminf(p.dclki, p.qclki) / p.motor_rs;
        const float sample = m->timing.dt * m->timing.medium_div;
        const float w = fminf(2.f*MATH_PI*10.f, fminf(.1f*inner, .05f/sample));
        float sum = 2.f*w;
        float product = w*w;
        if (p.vsched_enable) {
            // Empirical low-speed envelope: 66 Hz, >=7.5x separation
            // from the slower current loop and <=0.21 per velocity sample.
            sum = fminf(MATH_2PI*66.f, fminf(inner/7.5f, .21f/sample));
            // Keep the integral slow. At the smallest Kp the ideal model
            // must still satisfy (B + Kt*Kp)^2 >= 4*J*Kt*Ki.
            const float drag = p.motor_b / p.motor_j;
            const float high_sum = drag + (sum-drag)*p.vsched_ratio;
            product = fminf(.5f*product, .25f*high_sum*high_sum);
        }
        p.vlkp = (p.motor_j*sum - p.motor_b)/kt;
        p.vlki = p.motor_j*product/kt;
        if (!tune_positive(p.vlkp) || !tune_positive(p.vlki)) return CAL_INVALID_DATA;
    }
    if (!mc_config_valid(&p, &m->timing)) return CAL_INVALID_DATA;
    // A host can have written settings without applying them yet.
    if (settings->motor_rs != p.motor_rs || settings->motor_ld != p.motor_ld ||
        settings->motor_lq != p.motor_lq || settings->clbw_coef != p.clbw_coef ||
        settings->dclbw != p.dclbw || settings->qclbw != p.qclbw ||
        (fit && (fit->kt != p.motor_ke || settings->motor_ke != p.motor_ke ||
                 settings->vsched_enable != p.vsched_enable ||
                 settings->vsched_start != p.vsched_start || settings->vsched_end != p.vsched_end ||
                 settings->vsched_ratio != p.vsched_ratio))) return CAL_NOT_READY;
    // Publish the fitted model and gains together without resetting ripple calibration.
    // The next enable builds the PI state from m->param.
    uint32_t key = bsp_critical_enter();
    bool idle = m->mode == MOTOR_IDLE && !m->pwm.enabled && m->rl.state != MOTOR_RL_RUNNING;
    if (idle) {
        m->param.dclkp = settings->dclkp = p.dclkp;
        m->param.dclki = settings->dclki = p.dclki;
        m->param.qclkp = settings->qclkp = p.qclkp;
        m->param.qclki = settings->qclki = p.qclki;
        m->sensor.current_alpha = m->param.cfalpha = settings->cfalpha = p.cfalpha;
        if (fit) {
            m->param.motor_j = settings->motor_j = p.motor_j;
            m->param.motor_b = settings->motor_b = p.motor_b;
            m->param.vlkp = settings->vlkp = p.vlkp;
            m->param.vlki = settings->vlki = p.vlki;
        }
    }
    bsp_critical_exit(key);
    return idle ? CAL_OK : CAL_BUSY;
}

bool motor_rl_apply(tMotorCtrl *motor, tParameter *param) {
    const tMotorRl *tune = &motor->rl;
    if (tune->state != MOTOR_RL_DONE || !tune->apply_allowed)
        return false;

    tParameter candidate = *param;
    tParameter *p = &candidate;
    mc_clear_ripple(p);
    // A basic RL result supersedes the previous motor's phase data.
    // Keep the user's preference dormant until a valid triplet is available.
    p->motor_ru = p->motor_rv = p->motor_rw = 0.f;
    float Vbus = tune->rl_vbus;
    float pwm_hz = 1.0f / motor->timing.dt;
    if (tune->diagnostic) {
        const xmc_result_t *result = &tune->spectral.res;
        if (!result->r_valid || !result->l0_valid)
            return false;
        p->motor_rs = result->Rs;
        const tPrecisionRl *fit = &tune->precision;
        if (fit->active) {
            p->motor_ru = fit->resistance.phase[0];
            p->motor_rv = fit->resistance.phase[1];
            p->motor_rw = fit->resistance.phase[2];
        }
        if (fit->split) {
            p->motor_ld = fit->inductance.ld;
            p->motor_lq = fit->inductance.lq;
        } else {
            p->motor_ld = p->motor_lq = result->L0;
        }
    } else {
#ifdef XDR_SPECTRAL_RL_ONLY
        return false;
#else
        p->motor_rs = tune->rl_ctx.out.rs;
        p->motor_ld = tune->rl_ctx.out.ldq[0];
        p->motor_lq = tune->rl_ctx.out.ldq[1];
#endif
    }
    if (!tune_positive(Vbus) || !tune_positive(p->motor_rs) ||
        !tune_positive(p->motor_ld) || !tune_positive(p->motor_lq))
        return false;

    p->dclbw = fminf(2.0f * p->motor_rs / p->motor_ld, MATH_2PI * pwm_hz / 20.0f);
    p->qclbw = fminf(2.0f * p->motor_rs / p->motor_lq, MATH_2PI * pwm_hz / 20.0f);
    if (!motor_current_tune(p, pwm_hz))
        return false;

    if (!motor_config(motor, &candidate))
        return false;
    *param = candidate;
    return true;
}
