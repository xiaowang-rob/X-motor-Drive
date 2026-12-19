#include "enc_manager.h"

#include "bsp_math.h"
#include "bsp_mcu.h"
#define ENC_CAL_DIV 20U
#if XDR_ENC_TRACE
// Debugger dump, little endian. Publish the magic last, after both sweeps.
volatile struct {
    uint32_t ready, poles, forward, backward, failure;
    float origin, slope_f, slope_b, mse_f, mse_b, delta, offset;
    float samples[1536][2];
} enc_trace;
#endif
#include "bsp_critical.h"
#include "enc_as5047.h"
#include "enc_mt6816.h"
#include "enc_mt6835.h"
#include <string.h>

static const tEncDevHandle *encoder_handle(const tParameter *p) {
    if (p->rotor_enc == ENC_INT && p->enc_chip == ENC_MT6816)
        return Get_EncIntHandle();
    if (p->rotor_enc != ENC_SPI)
        return NULL;
    switch (p->enc_chip) {
    case ENC_MT6816: return Get_EncMT6816Handle();
    case ENC_MT6835: return Get_EncMT6835Handle();
    case ENC_AS5047: return Get_EncAS5047Handle();
    default: return NULL;
    }
}

bool em_config_valid(const tParameter *p) {
    return isfinite(p->theta_offset) && (p->rotor_enc == ENC_NONE || encoder_handle(p));
}

bool em_init(tEncManager *em, tParameter *param, tMotorCtrl *motor, tGateDrv *gate) {
    *em = (tEncManager){.settings = param, .motor = motor, .gate = gate};
    if (!em_config_valid(param))
        return false;
    em_apply_calibration(em, param);
    if (param->rotor_enc == ENC_NONE)
        return true;
    const tEncDevHandle *handle = encoder_handle(param);
    em->rad_per_count = MATH_2PI / (param->enc_chip == ENC_MT6835 ? 2097152.0f : 16384.0f);
    em->enc_active = enc_init(&em->enc, handle, NULL);
    if (em->enc_active) {
        em->active_type = param->rotor_enc;
        em->active_spi_chip = param->enc_chip;
    }
    return em->enc_active;
}

void em_loop_task(tEncManager *em) {
    if (!em->enc_active)
        return;
    bool fresh = enc_task(&em->enc);
    if (em->enc.dstate != DEV_RUNNING ||
        bsp_elapsed_us(bsp_time_us(), em->enc.sample.ts_us) > ENC_MAX_AGE_US) {
        em->raw_sample.referenced = false;
        return;
    }
    if (!fresh)
        return;
    tEncSample sample = em->enc.sample;
    sample.angle_rad = (float)sample.raw * em->rad_per_count;
    if (!sample.referenced || sample.angle_kind != BSP_ANGLE_MECHANICAL ||
        !(sample.angle_rad >= 0 && sample.angle_rad < MATH_2PI)) {
        em->raw_sample.referenced = false;
        return;
    }
    float theta = MATH_ANGLE_2PI(sample.angle_rad * em->positive_drive);
    uint32_t dt = bsp_elapsed_us(sample.ts_us, em->raw_sample.ts_us);
    uint32_t token = bsp_critical_enter();
    em->interval_us = em->raw_sample.referenced ? dt : 0U;
    em->clock_us += em->interval_us ? dt : ENC_MAX_AGE_US + 1U;
    em->raw_sample = sample;
    em->theta_r = theta;
    bsp_critical_exit(token);
}

bool em_feedback_ready(const tEncManager *em) {
    const tParameter *p = &em->motor->param;
    if (!em->motor->sensor.encoder_enabled)
        return true;
    return em->enc_active && p->rotor_enc == em->active_type && p->enc_chip == em->active_spi_chip &&
        em->raw_sample.referenced &&
        bsp_elapsed_us(bsp_time_us(), em->raw_sample.ts_us) <= ENC_MAX_AGE_US;
}

void em_read_sample(const tEncManager *em, tMcSample *out) {
    out->angle = em->theta_r;
    out->angle_timed = true;
    out->angle_time_us = em->clock_us;
    out->angle_age_us = bsp_elapsed_us(bsp_time_us(), em->raw_sample.ts_us);
    out->angle_valid = em->raw_sample.referenced && out->angle_age_us <= ENC_MAX_AGE_US;
}

void em_apply_calibration(tEncManager *em, const tParameter *param) {
    em->positive_drive = param->positive_dir ? 1 : -1;
    if (em->raw_sample.referenced)
        em->theta_r = MATH_ANGLE_2PI(em->raw_sample.angle_rad * em->positive_drive);
}

/* 编码器模型 θe=k*(pos-pos_origin)+b，k=s*p，s=±1。
 * 连续正反扫描分别回归，验证斜率整数残差、方向一致性和拟合 MSE。
 * 两截距按 2π 电周期圆周融合，机械 offset=pos_origin-b/(s*p)。
 * 正反扫描共用连续的电角轨迹，避免回零时跳转到另一磁极。
 * 删除反向 π 跳变判极性：精确反向场的启动方向不唯一，不能用于判零偏。
 * 先以 0.1% 起、0.1% 步长在角度 0 自适应，首次超过目标后回退前一点并锁定，
 * 再固定该占空比正反扫描。开环拖动电流随速度/负载变化，外部须独立限流。
 * 要求低速同步跟随；负载/齿槽导致的滞后仍需台架检查。
 */
void enc_cal_init(tEncCal_ctx *c, tEncCal_cfg cfg) {
#if XDR_ENC_TRACE
    enc_trace.ready = 0;
#endif
    memset(c, 0, sizeof(*c));
    c->cfg = cfg;
    if (!tune_adapt_valid(&cfg.adapt) || !cfg.align_ticks ||
        cfg.timeout_ticks <= cfg.align_ticks || !tune_positive(cfg.delta_e) ||
        !tune_positive(cfg.sample_step_e) || cfg.delta_e > cfg.sample_step_e ||
        !tune_positive(cfg.travel_pos) || !cfg.pole_pairs_expected ||
        !tune_positive(cfg.fit_max_mse))
        c->state = TO_DATA_INVALID;
    if (c->state == TO_RUNNING)
        c->cmd.duty = 0.001f;
}

// Accumulate both possible electrical offsets until the fit establishes direction.
void enc_cal_accum(tEncCal_ctx *c, bool reverse, float x, float y) {
    tLS1D *ls = reverse ? &c->ls_bwd : &c->ls_fwd;
    ls1d_accum(ls, x, y);
    float phase = c->cfg.pole_pairs_expected * x;
    for (unsigned neg = 0; neg < 2; ++neg) {
        float value = neg ? y + phase : y - phase;
        float *mean = &c->residual[reverse][neg].mean;
        float delta = value - *mean;
        *mean += delta / ls->n;
        c->residual[reverse][neg].m2 += delta * (value - *mean);
    }
}

eTuneOneState enc_cal_update(tEncCal_ctx *c, float pos, float id) {
    if (c->state != TO_RUNNING)
        return c->state;
    if (!isfinite(pos) || !isfinite(id)) {
        c->state = TO_DATA_INVALID;
        goto stop;
    }
    if (++c->elapsed_ticks > c->cfg.timeout_ticks) {
        c->state = TO_TIMEOUT;
        goto stop;
    }
    if (c->step == 0) {
        if (++c->wait_tick < c->cfg.adapt.settle_ticks)
            return c->state;
        if (!c->duty_locked) {
            int result =
                    tune_duty_adapt(&c->cfg.adapt, id, &c->cmd.duty, &c->duty_previous);
            if (result < 0) {
                c->fit.failure = ENC_CAL_FIT_DUTY;
                c->state = TO_DATA_INVALID;
                goto stop;
            }
            c->duty_locked = result > 0;
            c->wait_tick = c->tick_cnt = 0;
            return c->state;
        }
        if (++c->tick_cnt >= c->cfg.align_ticks) {
            c->pos_origin = c->pos_start = pos;
            c->step = 1;
            c->tick_cnt = c->elapsed_ticks = 0;
        }
    } else if (c->step == 2) {
        // 保持终点角度和对齐占空比，转子稳定后再开始反扫。
        if (++c->tick_cnt >= c->cfg.align_ticks) {
            c->pos_start = pos;
            c->theta_e_raw = c->theta_e_acc;
            c->elapsed_ticks = 0;
            c->step = 3;
        }
    } else if (c->step == 1 || c->step == 3) {
        // 当前反馈配上一拍真正施加的角度，而非递增后的角度。
        if (fabsf(c->theta_e_acc - c->theta_e_raw) >= c->cfg.sample_step_e) {
#if XDR_ENC_TRACE
            unsigned index = c->ls_fwd.n + c->ls_bwd.n;
            if (index < sizeof(enc_trace.samples) / sizeof(enc_trace.samples[0])) {
                enc_trace.samples[index][0] = pos - c->pos_origin;
                enc_trace.samples[index][1] = c->theta_e_acc;
            }
#endif
            enc_cal_accum(c, c->step == 3, pos - c->pos_origin, c->theta_e_acc);
            c->theta_e_raw = c->theta_e_acc;
        }
        if (fabsf(pos - c->pos_start) >= c->cfg.travel_pos) {
            c->pos_start = pos;
            c->elapsed_ticks = 0;
            c->tick_cnt = 0;
            c->step++;
        }
        if (c->step == 1 || c->step == 3)
            c->theta_e_acc += (c->step == 1 ? 1 : -1) * c->cfg.delta_e;
        c->cmd.theta_e = MATH_ANGLE_2PI(c->theta_e_acc);
    }
stop:
    if (c->state != TO_RUNNING || c->step == 4)
        memset(&c->cmd, 0, sizeof(c->cmd));
    return c->state;
}

// Main loop only, after motor release and the final reverse sweep.
eTuneOneState enc_cal_finish(tEncCal_ctx *c) {
    if (c->state != TO_RUNNING || c->step != 4)
        return c->state;
    float bf, bb;
    bool fwd_ok = ls1d_fit(&c->ls_fwd, &c->fit.slope_fwd, &bf, &c->fit.mse_fwd);
    bool bwd_ok = ls1d_fit(&c->ls_bwd, &c->fit.slope_bwd, &bb, &c->fit.mse_bwd);
    float kf = c->fit.slope_fwd;
    float kb = c->fit.slope_bwd;
    float p = c->cfg.pole_pairs_expected;
    if (!fwd_ok || !bwd_ok || !p || !isfinite(c->pos_origin))
        c->fit.failure = ENC_CAL_FIT_SAMPLES;
    else if ((kf > 0) != (kb > 0))
        c->fit.failure = ENC_CAL_FIT_DIRECTION;
    else if (fabsf(fabsf(kf) - p) > 0.1f || fabsf(fabsf(kb) - p) > 0.1f)
        c->fit.failure = ENC_CAL_FIT_POLE_PAIRS;

    if (c->fit.failure != ENC_CAL_FIT_NONE) {
        c->state = c->fit.failure == ENC_CAL_FIT_POLE_PAIRS ?
            TO_DATA_IMBALANCE : TO_DATA_INVALID;
        return c->state;
    }

    // 用相同的整数斜率比较截距，避免斜率差被误判为正反扫零偏差。
    const unsigned neg = kf < 0;
    bf = c->residual[0][neg].mean;
    bb = c->residual[1][neg].mean;
    c->fit.mse_fwd = c->residual[0][neg].m2 / c->ls_fwd.n;
    c->fit.mse_bwd = c->residual[1][neg].m2 / c->ls_bwd.n;
    c->fit.offset_delta_e = MATH_ANGLE_PI(bb - bf);
    if (!(c->fit.mse_fwd <= c->cfg.fit_max_mse && c->fit.mse_bwd <= c->cfg.fit_max_mse))
        c->fit.failure = ENC_CAL_FIT_RESIDUAL;
    else if (fabsf(c->fit.offset_delta_e) > 0.5f)
        c->fit.failure = ENC_CAL_FIT_OFFSET;
    if (c->fit.failure != ENC_CAL_FIT_NONE) {
        c->state = TO_DATA_INVALID;
        return c->state;
    }
    c->out.pole_pairs = c->cfg.pole_pairs_expected;
    c->out.direction = kf > 0;
    float b = bf + 0.5f * c->fit.offset_delta_e;
    // Equivalent poles share one commutation offset in [0, 2*pi/p).
    float phase = p * c->pos_origin - (kf > 0 ? b : -b);
    c->out.theta_offset = MATH_ANGLE_2PI(phase) / p;
    c->state = TO_DONE;
    return c->state;
}

static eCalibrationResult start_spi_calibration(tEncManager *em, float current, float velocity) {
    if (!isfinite(current) || current <= 0.0f ||
        current > em->motor->param.motor_rated_current || current > em->gate->max_current ||
        !isfinite(velocity) || velocity < 0.1f)
        return CAL_INVALID_REQUEST;
    if (em->motor->mode != MOTOR_IDLE || em->cal.active || em->cal.fit_pending)
        return CAL_BUSY;
    if (!em->enc_active || em->motor->param.rotor_enc != em->active_type ||
        !em->gate->sp.zero_ready ||
        em->gate->fault != FAULT_NONE || em->motor->param.enc_chip != em->active_spi_chip ||
        em->settings->motor_polepairs != em->motor->param.motor_polepairs)
        return CAL_NOT_READY;

    const tEncSample sample = em->raw_sample;
    if (!sample.referenced || bsp_elapsed_us(bsp_time_us(), sample.ts_us) > ENC_MAX_AGE_US)
        return CAL_ENCODER_SIGNAL;

    const bool regulate_current = em->motor->param.enc_chip == ENC_MT6816;
    const float rs = em->motor->param.motor_rs;
    const float ld = em->motor->param.motor_ld, lq = em->motor->param.motor_lq;
    if (regulate_current && (!tune_positive(rs) || !tune_positive(ld) || !tune_positive(lq)))
        return CAL_NOT_READY;

    const float dt = em->motor->timing.dt * ENC_CAL_DIV;
    const uint8_t pole_pairs = em->motor->param.motor_polepairs;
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
    enc_cal_init(&em->calibration, cfg);
    if (em->calibration.state != TO_RUNNING)
        return CAL_INVALID_REQUEST;

    const tCmdCfg openloop = {.mode = MOTOR_OPENLOOP};
    uint32_t token = bsp_critical_enter();
    bool started = motor_cmd_cfg(em->motor, &openloop);
    if (started) {
        if (regulate_current) {
            // Voltage-form PI: Kp = L*wc, Ki = Rs*wc, with a 100 Hz initial target.
            const float bandwidth = MATH_2PI * 100.0f;
            const float pwm_dt = em->motor->timing.dt;
            // Match the observed fixed-duty sweep excitation while retaining the hard limit.
            const float target = 0.7080f * current;
            pi_init(&em->motor->enc_current.d, ld * bandwidth, rs * bandwidth, pwm_dt, 0.0f, 0.0f);
            pi_init(&em->motor->enc_current.q, lq * bandwidth, rs * bandwidth, pwm_dt, 0.0f, 0.0f);
            em->motor->enc_current.reference = 0.0f;
            em->motor->enc_current.ramp_step = target * pwm_dt / 0.10f;
            em->motor->enc_current.target = target;
            em->calibration.duty_locked = true;
        }
        em->cal.limit = current;
        em->cal.raw_prev = em->cal.position = sample.angle_rad;
        em->cal.last_sample_us = sample.ts_us;
        em->cal.last_command_us = sample.ts_us;
        em->cal.tick_div = 0U;
        em->cal.result = CAL_ABORTED;
        em->motor->sensor.current_alpha = 1.0f;
        em->cal.fit_pending = false;
        em->cal.active = true;
    }
    bsp_critical_exit(token);
    return started ? CAL_OK : CAL_BUSY;
}

eCalibrationResult em_cal_start(tEncManager *em, float current, float velocity) {
    const tParameter *configured = em->settings;
    const tParameter *active = &em->motor->param;
    if (configured->sensorless != SENSORLESS_NONE ||
        (configured->rotor_enc != ENC_SPI && configured->rotor_enc != ENC_INT) ||
        configured->enc_chip > ENC_AS5047)
        return CAL_UNSUPPORTED;
    if (active->sensorless != configured->sensorless ||
        active->rotor_enc != configured->rotor_enc || active->enc_chip != configured->enc_chip)
        return CAL_NOT_READY;
    return start_spi_calibration(em, current, velocity);
}

void em_cal_abort(tEncManager *em, eCalibrationResult result) {
    uint32_t token = bsp_critical_enter();
    if (em->cal.fit_pending) {
        em->cal.fit_pending = false;
        em->cal.result = result;
    }
    if (em->cal.active) {
        motor_stop(em->motor);
        em->motor->sensor.current_alpha = em->motor->param.cfalpha;
        em->cal.result = result;
        em->cal.active = false;
    }
    bsp_critical_exit(token);
}

bool em_cal_finished(tEncManager *em, eCalibrationResult *result) {
    if (em->cal.active)
        return false;
    if (em->cal.fit_pending) {
        eTuneOneState state = enc_cal_finish(&em->calibration);
#if XDR_ENC_TRACE
        const tEncCal_ctx *c = &em->calibration;
        enc_trace.poles = c->cfg.pole_pairs_expected;
        enc_trace.forward = c->ls_fwd.n;
        enc_trace.backward = c->ls_bwd.n;
        enc_trace.failure = c->fit.failure;
        enc_trace.origin = c->pos_origin;
        enc_trace.slope_f = c->fit.slope_fwd;
        enc_trace.slope_b = c->fit.slope_bwd;
        enc_trace.mse_f = c->fit.mse_fwd;
        enc_trace.mse_b = c->fit.mse_bwd;
        enc_trace.delta = c->fit.offset_delta_e;
        enc_trace.offset = c->out.theta_offset;
        enc_trace.ready = 0x454E4301U;
#endif
        em->cal.result = em->gate->fault != FAULT_NONE ? CAL_PROTECTION :
            state == TO_DONE ? CAL_OK :
            state == TO_DATA_IMBALANCE ? CAL_ENCODER_POLE_PAIRS : CAL_ENCODER_FIT;
        em->cal.fit_pending = false;
    }
    *result = em->cal.result;
    return true;
}

bool em_cal_apply(tEncManager *em) {
    const tEncCal_ctx *cal = &em->calibration;
    if (em->cal.active || em->cal.result != CAL_OK || cal->state != TO_DONE)
        return false;

    tMotorCtrl *m = em->motor;
    if (!isfinite(cal->out.theta_offset) || !cal->out.pole_pairs ||
        cal->out.pole_pairs != m->param.motor_polepairs)
        return false;

    uint32_t token = bsp_critical_enter();
    bool applied = em->gate->fault == FAULT_NONE && !em->gate->enable &&
                   m->mode == MOTOR_IDLE && !m->pwm.enabled;
    if (applied) {
        bool reversed = m->param.positive_dir != cal->out.direction;
        m->param.theta_offset = cal->out.theta_offset;
        m->param.positive_dir = cal->out.direction;
        em_apply_calibration(em, &m->param);
        m->ripple_enabled = false;
        memset(m->ripple_slots,0,sizeof m->ripple_slots);
        sensor_apply_encoder(&m->sensor, &m->param, reversed);
    }
    bsp_critical_exit(token);
    if (applied) {
        em->settings->theta_offset = cal->out.theta_offset;
        em->settings->positive_dir = cal->out.direction;
    }
    return applied;
}

void em_cal_tick(tEncManager *em) {
    if (!(em->motor->vbus >= em->gate->min_voltage)) {
        gd_trip(em->gate, FAULT_UNDERVOLTAGE);
        return;
    }
    if (em->motor->vbus > em->gate->max_voltage) {
        gd_trip(em->gate, FAULT_OVERVOLTAGE);
        return;
    }
    if (em->gate->Temp > em->gate->max_temp) {
        gd_trip(em->gate, FAULT_OVERTEMP);
        return;
    }
    for (unsigned phase = 0; phase < 3; ++phase) {
        if (!(fabsf(em->motor->sensor.is[phase]) <= em->cal.limit)) {
            gd_trip(em->gate, FAULT_OVERCURRENT);
            return;
        }
    }

    const tEncSample sample = em->raw_sample;
    const uint32_t now = bsp_time_us();
    const uint32_t sample_age = bsp_elapsed_us(now, sample.ts_us);
    if (!sample.referenced || sample_age > ENC_MAX_AGE_US) {
        em_cal_abort(em, CAL_ENCODER_SIGNAL);
        return;
    }
    if (++em->cal.tick_div < ENC_CAL_DIV || !em->motor->pwm.enabled)
        return;
    const uint32_t pwm_apply_us =
        (uint32_t)(em->motor->timing.dt * (em->motor->timing.medium_div + 1U) * 1e6f);
    if (sample.ts_us == em->cal.last_sample_us ||
        bsp_elapsed_us(now, em->cal.last_command_us) < sample_age + pwm_apply_us)
        return;
    em->cal.tick_div = 0U;
    em->cal.last_sample_us = sample.ts_us;
    em->cal.position += MATH_ANGLE_PI(sample.angle_rad - em->cal.raw_prev);
    em->cal.raw_prev = sample.angle_rad;

    tEncCal_ctx *cal = &em->calibration;
    const uint8_t previous_step = cal->step;
    eTuneOneState state = enc_cal_update(cal, em->cal.position, em->motor->sensor.i_dq.d);
    if (em->motor->enc_current.target > 0.0f && previous_step == 0U && cal->step == 1U &&
        (!(fabsf(em->motor->sensor.i_dq.d - em->motor->enc_current.target) <=
             0.20f * em->motor->enc_current.target) ||
         !(fabsf(em->motor->sensor.i_dq.q) <= 0.20f * em->motor->enc_current.target))) {
        em_cal_abort(em, CAL_INVALID_DATA);
        return;
    }
    if (state == TO_RUNNING && cal->step == 4U) {
        motor_stop(em->motor);
        em->motor->sensor.current_alpha = em->motor->param.cfalpha;
        em->cal.fit_pending = true;
        em->cal.active = false;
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
        em_cal_abort(em, result);
        return;
    }

    // 开环命令由中频槽接收；只用在下一次命令生效后采到的角度。
    tCmdValue command = {.mode = MOTOR_OPENLOOP};
    command.value.openloop.value = cal->cmd.theta_e;
    command.value.openloop.duty = cal->cmd.duty;
    if (motor_cmd_set(em->motor, &command))
        em->cal.last_command_us = bsp_time_us();
    else
        em_cal_abort(em, CAL_ABORTED);
}
