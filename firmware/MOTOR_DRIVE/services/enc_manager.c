#include "enc_manager.h"

#include "bsp_math.h"
#include "bsp_mcu.h"
#include "enc_sincos_cal.h"
static tScCal sc_cal;
static tScSweep sc_run;
static tScCal sc_workspace;
static const float sc_volts = 3.3f / 4095.0f;
static tSinCosEncCfg sc_cfg;
tScObservation sc_observation;
volatile struct {
    uint32_t stage, valid, rejected;
    tSinCosEncCfg fit;
    float rms, signal_rad;
} sc_result;

static void publish_sc_vector(float x, float y) {
    // Foreground math must not reconfigure the PWM interrupt's CORDIC.
    sc_observation.angle = MATH_ANGLE_2PI(atan2f(y, x));
    sc_observation.sin_norm = y;
    sc_observation.cos_norm = x;
}

void em_sincos_observe(uint16_t pa6, uint16_t pa7) {
    // Publish raw samples immediately. Do not hold a stale vector on invalid input.
    sc_observation = (tScObservation){.sin_raw = pa6, .cos_raw = pa7};
    if (sc_result.stage != SC_READY) {
        eScStage stage = sc_cal_step(&sc_cal, pa6, pa7, &sc_cfg);
        if (stage == SC_READY) {
            sc_result.fit = sc_cfg;
            sc_result.rms = sc_cal.rms;
        }
        sc_result.stage = stage;
        if (stage != SC_READY) return;
    }
    float x, y;
    if (!enc_sincos_vector(&sc_cfg, pa6, pa7, &x, &y)) {
        ++sc_result.rejected;
        return;
    }
    publish_sc_vector(x, y);
    sc_result.signal_rad = sc_observation.angle;
    ++sc_result.valid;
}
#define ENC_CAL_DIV 20U
#define ENC_CAL_SPEED_E 10.0f // electrical rad/s for SPI and SinCos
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
    switch (p->rotor_enc) {
    case ENC_INT:    return Get_EncIntHandle();
    case ENC_MT6816: return Get_EncMT6816Handle();
    case ENC_MT6835: return Get_EncMT6835Handle();
    case ENC_AS5047: return Get_EncAS5047Handle();
    default:         return NULL;
    }
}

bool em_config_valid(const tParameter *p) {
    return isfinite(p->theta_offset) &&
           (p->rotor_enc == ENC_NONE || p->rotor_enc == ENC_SINCOS || encoder_handle(p));
}

bool em_init(tEncManager *em, tParameter *param, tMotorCtrl *motor, tGateDrv *gate) {
    *em = (tEncManager){.settings = param, .motor = motor, .gate = gate};
    if (!em_config_valid(param))
        return false;
    em_apply_calibration(em, param);
    // SinCos acquisition runs on ADC2. Open loop needs no rotor reference.
    if (param->rotor_enc == ENC_SINCOS)
        em->active_type = ENC_SINCOS;
    if (param->rotor_enc == ENC_NONE || param->rotor_enc == ENC_SINCOS)
        return true;
    const tEncDevHandle *handle = encoder_handle(param);
    em->rad_per_count = MATH_2PI / (param->rotor_enc == ENC_MT6835 ? 2097152.0f : 16384.0f);
    em->enc_active = enc_init(&em->enc, handle, NULL);
    if (em->enc_active)
        em->active_type = param->rotor_enc;
    return em->enc_active;
}

static void publish_angle(tEncManager *em, tEncSample sample) {
    float theta = MATH_ANGLE_2PI(sample.angle_rad * em->positive_drive);
    uint32_t dt = bsp_elapsed_us(sample.ts_us, em->raw_sample.ts_us);
    uint32_t token = bsp_critical_enter();
    em->interval_us = em->raw_sample.referenced ? dt : 0U;
    em->clock_us += em->interval_us ? dt : ENC_MAX_AGE_US + 1U;
    em->raw_sample = sample;
    em->theta_r = theta;
    bsp_critical_exit(token);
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
    publish_angle(em, sample);
}

// At 10 kHz the oldest nominal peak sees 125 us. A full missing pair
// makes signal unwrapping ambiguous at speed. Preview/sweep run at 1 kHz.
static uint32_t sc_age_limit(const tEncManager *em) {
    return em->sc_fast ? 190U : 2000U;
}

const char *em_feedback_error(const tEncManager *em) {
    const tParameter *p = &em->motor->param;
    const bool sc = p->rotor_enc == ENC_SINCOS;
    if (sc) {
        if (em->active_type != ENC_SINCOS || !em->sc_calibrated ||
            em->sc_cycles * p->sincos_ratio != p->motor_polepairs || !em->motor->sensor.encoder_enabled)
            return "SC_CFG";
        if (!em->raw_sample.referenced && em->sc_reject) return em->sc_reject;
    } else {
        if (!em->motor->sensor.encoder_enabled) return NULL;
        if (!em->enc_active || p->rotor_enc != em->active_type)
            return "SPI_CFG";
    }
    if (!em->raw_sample.referenced) return "NO_REF";
    return bsp_elapsed_us(bsp_time_us(), em->raw_sample.ts_us) > (sc ? sc_age_limit(em) : ENC_MAX_AGE_US)
        ? "STALE" : NULL;
}

void em_read_sample(const tEncManager *em, tMcSample *out) {
    out->angle = em->theta_r;
    out->angle_timed = true;
    out->angle_time_us = em->clock_us;
    out->angle_age_us = bsp_elapsed_us(bsp_time_us(), em->raw_sample.ts_us);
    out->angle_valid = em->raw_sample.referenced &&
        out->angle_age_us <= (em->active_type == ENC_SINCOS ? sc_age_limit(em) : ENC_MAX_AGE_US);
}

static bool sc_parameters_valid(const tParameter *param) {
    return fabsf(param->sincos_cross) < 1.0f &&
        param->sin_amp >= SC_MIN_AMPLITUDE * sc_volts && param->sin_amp <= 1.65f &&
        param->cos_amp >= SC_MIN_AMPLITUDE * sc_volts && param->cos_amp <= 1.65f &&
        param->sin_offset > 0 && param->sin_offset < 3.3f &&
        param->cos_offset > 0 && param->cos_offset < 3.3f;
}

void em_apply_calibration(tEncManager *em, const tParameter *param) {
    em->sc_fast = false;
    em->sc_calibrated = false;
    if (param->rotor_enc == ENC_SINCOS) {
        const uint8_t ratio = param->sincos_ratio;
        const uint8_t cycles = ratio && param->motor_polepairs % ratio == 0 ?
            param->motor_polepairs / ratio : 0;
        em->sc_calibrated = sc_parameters_valid(param) && cycles &&
            isfinite(param->theta_offset) && param->sensorless == SENSORLESS_NONE;
        if (!em->sc_calibrated || em->sc_cycles != cycles)
            em->raw_sample.referenced = false;
        em->sc_cycles = cycles;
        // The uncalibrated default (2) lies outside the ellipse solver's range.
        if (sc_parameters_valid(param)) {
            sc_cfg = (tSinCosEncCfg){
                .sin_gain = sc_volts / param->sin_amp, .cos_gain = sc_volts / param->cos_amp,
                .sin_offset = param->sin_offset / sc_volts, .cos_offset = param->cos_offset / sc_volts,
                .cross = param->sincos_cross};
            sc_result.fit = sc_cfg;
            sc_result.stage = SC_READY;
        } else {
            sc_cal.stage = SC_COLLECT;
            sc_cal.count = 0;
            sc_result.stage = SC_COLLECT;
        }
    }
    em->positive_drive = param->positive_dir ? 1 : -1;
    if (em->raw_sample.referenced)
        em->theta_r = MATH_ANGLE_2PI(em->raw_sample.angle_rad * em->positive_drive);
}

/* theta_e = k * (signal - origin) + b. For SPI |k| = motor pole pairs.
 * For SinCos |k| = pole pairs / signal cycles per rotor turn.
 * Mechanical offset = (|k| * origin - sign(k) * b) / pole pairs.
 * 正反扫描共用连续的电角轨迹，避免回零时跳转到另一磁极。
 * 删除反向 π 跳变判极性：精确反向场的启动方向不唯一，不能用于判零偏。
 * 对齐时用 100 ms 建立设定的 d 轴电流，扫描期间继续跟踪，q 轴目标为零。
 * 要求低速同步跟随；负载/齿槽导致的滞后仍需台架检查。
 */
void enc_cal_init(tEncCal_ctx *c, tEncCal_cfg cfg) {
#if XDR_ENC_TRACE
    enc_trace.ready = 0;
#endif
    memset(c, 0, sizeof(*c));
    c->cfg = cfg;
    if (!cfg.align_ticks ||
        cfg.timeout_ticks <= cfg.align_ticks || !tune_positive(cfg.delta_e) ||
        !tune_positive(cfg.sample_step_e) || cfg.delta_e > cfg.sample_step_e ||
        !tune_positive(cfg.travel_pos) || !cfg.pole_pairs_expected ||
        !tune_positive(cfg.fit_max_mse))
        c->state = TO_DATA_INVALID;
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
        if (++c->tick_cnt >= c->cfg.align_ticks) {
            c->pos_origin = c->pos_start = pos;
            c->step = 1;
            c->tick_cnt = c->elapsed_ticks = 0;
        }
    } else if (c->step == 2) {
        // 保持终点角度和励磁电流，转子稳定后再开始反扫。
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
    else {
        // Report a different integer only if both sweeps independently support it.
        float candidate = roundf(fabsf(kf));
        if (candidate >= 1 && candidate <= UINT8_MAX &&
            fabsf(fabsf(kf) - candidate) <= .1f && fabsf(fabsf(kb) - candidate) <= .1f &&
            c->fit.mse_fwd <= c->cfg.fit_max_mse && c->fit.mse_bwd <= c->cfg.fit_max_mse)
            c->fit.fitted_ratio = (uint8_t)candidate;
        if (c->cfg.multiple_periods && c->fit.fitted_ratio &&
            c->cfg.pole_pairs_expected % c->fit.fitted_ratio == 0)
            p = c->fit.fitted_ratio;
        if (fabsf(fabsf(kf) - p) > .1f || fabsf(fabsf(kb) - p) > .1f)
            c->fit.failure = ENC_CAL_FIT_POLE_PAIRS;
    }

    if (c->fit.failure != ENC_CAL_FIT_NONE) {
        c->state = c->fit.failure == ENC_CAL_FIT_POLE_PAIRS ?
            TO_DATA_IMBALANCE : TO_DATA_INVALID;
        return c->state;
    }

    // 用相同的整数斜率比较截距，避免斜率差被误判为正反扫零偏差。
    const unsigned neg = kf < 0;
    if (p == c->cfg.pole_pairs_expected) {
        bf = c->residual[0][neg].mean;
        bb = c->residual[1][neg].mean;
        c->fit.mse_fwd = c->residual[0][neg].m2 / c->ls_fwd.n;
        c->fit.mse_bwd = c->residual[1][neg].m2 / c->ls_bwd.n;
    } else {
        // Project each free fit onto the same integer slope.
        const float k = neg ? -p : p;
        bf = c->ls_fwd.mean_y - k * c->ls_fwd.mean_x;
        bb = c->ls_bwd.mean_y - k * c->ls_bwd.mean_x;
        c->fit.mse_fwd += (kf-k)*(kf-k) * c->ls_fwd.sxx / c->ls_fwd.n;
        c->fit.mse_bwd += (kb-k)*(kb-k) * c->ls_bwd.sxx / c->ls_bwd.n;
    }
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
    c->fit.fitted_ratio = (uint8_t)p;
    c->out.direction = kf > 0;
    float b = bf + 0.5f * c->fit.offset_delta_e;
    // Equivalent poles share one commutation offset in [0, 2*pi/p).
    float phase = p * c->pos_origin - (kf > 0 ? b : -b);
    c->out.theta_offset = MATH_ANGLE_2PI(phase) / c->out.pole_pairs;
    c->state = TO_DONE;
    return c->state;
}

// 1 kHz calibration task. The caller supplies the frame paired with the previous
// command and owns the independent PWM-rate current and shutdown checks.
void em_sc_begin(tScSweep *s, tScCal *workspace, uint8_t poles) {
    *workspace = (tScCal){0};
    const float step = ENC_CAL_SPEED_E * 0.001f;
    const uint32_t timeout = 1500U + (uint32_t)(14.0f * poles / step);
    *s = (tScSweep){.shape = workspace, .collect_limit = 2000U + (uint32_t)(60.0f * poles / step)};
    // Before ratio identification, allow up to one signal cycle per electrical turn.
    // Keep dense collection if a full turn would undersample the signal.
    if (poles * SC_VERIFY_BINS <= SC_FIT_POINTS)
        s->turn_ticks = (uint32_t)(MATH_2PI * poles / step + 0.5f);
    s->total_limit = s->collect_limit + 2U * timeout + 2000U;
    enc_cal_init(&s->sweep, (tEncCal_cfg){
        .align_ticks = 300, .timeout_ticks = timeout,
        .delta_e = step, .sample_step_e = 0.05f, .travel_pos = 2*MATH_2PI,
        .pole_pairs_expected = poles, .multiple_periods = true, .fit_max_mse = 0.18f*0.18f
    });
    s->released = s->sweep.state != TO_RUNNING;
}

static eTuneOneState sc_end(tScSweep *s, eTuneOneState state) {
    memset(&s->sweep.cmd, 0, sizeof(s->sweep.cmd));
    s->released = true;
    return s->sweep.state = state;
}

static bool sc_shape_ready(tScSweep *s, uint16_t a, uint16_t b) {
    // Spread the fit across one commanded rotor turn. A rejected point can be
    // retried next tick. Keep the solve and independent verification at 1 kHz.
    if (s->shape->stage == SC_COLLECT) {
        if (!s->shape->count) s->shape_start = s->ticks;
        if ((s->ticks - s->shape_start) * SC_FIT_POINTS < s->shape->count * s->turn_ticks)
            return false;
    }
    return sc_cal_step(s->shape, a, b, &s->fit) == SC_READY;
}

eTuneOneState em_sc_step(tScSweep *s, uint16_t a, uint16_t b, float id,
                         bool startup, bool healthy) {
    tEncCal_ctx *c = &s->sweep;
    if (c->state != TO_RUNNING) return c->state;
    if (!healthy || !isfinite(id)) return sc_end(s, TO_DATA_INVALID);
    if (s->released) return c->state;
    if (++s->ticks > s->total_limit) return sc_end(s, TO_TIMEOUT);
    if (startup) {
        if (s->ticks > 10) return sc_end(s, TO_TIMEOUT);
        return TO_RUNNING;
    }
    if (!a || !b || a >= 4095 || b >= 4095) return sc_end(s, TO_DATA_INVALID);
    // A stationary rotor must not wait out the entire low-speed acquisition.
    if (c->step == 1 || c->step == 3) {
        if (!s->travel_since_anchor) {
            s->anchor_a = a;
            s->anchor_b = b;
        }
        s->travel_since_anchor += c->cfg.delta_e;
        if (s->travel_since_anchor >= 1.0f) {
            int da = a - s->anchor_a, db = b - s->anchor_b;
            if (da*da + db*db < 32*32) return sc_end(s, TO_TIMEOUT);
            s->travel_since_anchor = 0;
        }
    } else s->travel_since_anchor = 0;
    if (!s->tracking) {
        if (!c->step) {
            enc_cal_update(c, 0, id);
            if (c->state != TO_RUNNING) return sc_end(s, c->state);
            return TO_RUNNING;
        }
        if (++c->elapsed_ticks > s->collect_limit) return sc_end(s, TO_TIMEOUT);
        // A rotor near the opposite pole can move backwards as the field
        // starts turning. Keep monitoring it, but let it settle before fitting.
        if (c->elapsed_ticks <= c->cfg.align_ticks || !sc_shape_ready(s, a, b)) {
            c->cmd.theta_e = MATH_ANGLE_2PI(c->cmd.theta_e + c->cfg.delta_e);
            return TO_RUNNING;
        }
        // Keep the field continuous. Fit relative to the held field angle.
        s->tracking = true;
        c->step = 0;
        c->elapsed_ticks = c->tick_cnt = 0;
        c->theta_e_acc = c->theta_e_raw = c->cmd.theta_e;
        s->previous = NAN;
    }
    float x, y;
    if (!enc_sincos_vector(&s->fit, a, b, &x, &y)) return sc_end(s, TO_DATA_INVALID);
    float angle = atan2f(y,x);
    if (!isfinite(s->previous)) s->position = angle;
    else {
        float delta = MATH_ANGLE_PI(angle-s->previous);
        if (!(fabsf(delta) < 0.5f)) return sc_end(s, TO_DATA_INVALID);
        // Last 128 ms of each hold. Second differences reject constant drift.
        if ((c->step == 0 || c->step == 2) && c->tick_cnt + 128U >= c->cfg.align_ticks) {
            float d2 = delta - s->last_delta;
            s->noise_sum += d2 * d2;
            ++s->noise_count;
        }
        s->last_delta = delta;
        s->position += delta;
    }
    s->previous = angle;
    enc_cal_update(c, s->position, id);
    if (c->state != TO_RUNNING || c->step == 4) return sc_end(s, c->state);
    return TO_RUNNING;
}

eTuneOneState em_sc_finish(tScSweep *s, bool outputs_off) {
    if (!outputs_off || !s->released) return TO_DATA_INVALID;
    return enc_cal_finish(&s->sweep);
}

#if XDR_SINCOS_CAPTURE == 3
// CPU-only replay. No PWM, gate driver, motor command or parameter access.
volatile struct {
    uint32_t done, max_cycles;
    struct { uint32_t ticks, result, positive, neutral; float offset, rms; } run[7];
} sc_replay;

void em_sc_replay(void) {
    static tScSweep s;
    for (unsigned mode = 0; mode < 7; ++mode) {
        em_sc_begin(&s, &sc_cal, 1);
        float field = 0;
        for (unsigned tick = 0; tick < 12500 && !s.released; ++tick) {
            float t = 6.25f + (mode == 1 ? -field : field) * (mode == 5 ? 2 : 1);
            uint16_t a = 1280 + 640*sinf(t+0.06f), b = 1275 + 705*cosf(t);
            if (mode == 4 && s.tracking) a = 4095;
            uint32_t start = DWT->CYCCNT;
            em_sc_step(&s, a, b, 1.f, tick < 3, mode != 3 || tick < 400);
            uint32_t cycles = DWT->CYCCNT - start;
            if (cycles > sc_replay.max_cycles) sc_replay.max_cycles = cycles;
            if (mode != 2 && !(mode == 6 && s.tracking))
                field += MATH_ANGLE_PI(s.sweep.cmd.theta_e-field);
        }
        sc_replay.run[mode].result = em_sc_finish(&s, true);
        sc_replay.run[mode].ticks = s.ticks;
        sc_replay.run[mode].positive = s.sweep.out.direction;
        sc_replay.run[mode].neutral = s.released && !s.sweep.cmd.theta_e;
        sc_replay.run[mode].offset = s.sweep.out.theta_offset;
        sc_replay.run[mode].rms = sc_cal.rms;
        sc_replay.done = mode + 1;
    }
    sc_cal = (tScCal){0};
}
#endif

// Both encoders use an open-loop field angle and closed-loop d/q currents.
// Called inside the start critical section before the first PWM tick.
static bool start_sweep(tMotorCtrl *m, float current) {
    if (!motor_cmd_cfg(m, &(tCmdCfg){.mode = MOTOR_OPENLOOP}))
        return false;
    m->enc_current.ramp_step = current * m->timing.dt / 0.10f;
    m->enc_current.target = current;
    m->sensor.current_alpha = m->param.cfalpha;
    return true;
}

static eCalibrationResult start_spi_calibration(tEncManager *em, float current) {
    if (em->motor->mode != MOTOR_IDLE || em->cal.active || em->cal.fit_pending)
        return CAL_BUSY;
    if (!em->enc_active || em->motor->param.rotor_enc != em->active_type ||
        !em->gate->sp.zero_ready || em->gate->fault != FAULT_NONE ||
        em->settings->motor_polepairs != em->motor->param.motor_polepairs)
        return CAL_NOT_READY;

    const tEncSample sample = em->raw_sample;
    if (!sample.referenced || bsp_elapsed_us(bsp_time_us(), sample.ts_us) > ENC_MAX_AGE_US)
        return CAL_ENCODER_SIGNAL;

    const float dt = em->motor->timing.dt * ENC_CAL_DIV;
    const uint8_t pole_pairs = em->motor->param.motor_polepairs;
    const float speed = ENC_CAL_SPEED_E / pole_pairs;
    const float travel = MATH_2PI + 0.02f;
    const float fit_max_rms_e = 0.18f; // 电角度 rad，供正反扫各自判定
    tEncCal_cfg cfg = {
        .align_ticks = (uint32_t)(0.30f / dt),
        .timeout_ticks = (uint32_t)((travel / speed + 10.0f) / dt),
        .delta_e = ENC_CAL_SPEED_E * dt,
        .sample_step_e = MATH_PI / 18.0f,
        .travel_pos = travel,
        .pole_pairs_expected = pole_pairs,
        .fit_max_mse = fit_max_rms_e * fit_max_rms_e,
    };
    enc_cal_init(&em->calibration, cfg);
    if (em->calibration.state != TO_RUNNING)
        return CAL_INVALID_REQUEST;

    uint32_t token = bsp_critical_enter();
    bool started = start_sweep(em->motor, current);
    if (started) {
        em->cal.raw_prev = em->cal.position = sample.angle_rad;
        em->cal.last_sample_us = sample.ts_us;
        em->cal.last_command_us = sample.ts_us;
        em->cal.tick_div = 0U;
        em->cal.result = CAL_ABORTED;
        em->cal.fit_pending = false;
        em->cal.active = true;
    }
    bsp_critical_exit(token);
    return started ? CAL_OK : CAL_BUSY;
}

static eCalibrationResult start_sc_calibration(tEncManager *em, float current) {
    tMotorCtrl *m = em->motor;
    if (em->cal.active || em->cal.fit_pending || m->mode != MOTOR_IDLE) return CAL_BUSY;
    if (em->active_type != ENC_SINCOS || !em->gate->sp.zero_ready ||
        em->gate->fault != FAULT_NONE || m->param.motor_polepairs != em->settings->motor_polepairs)
        return CAL_NOT_READY;
    if (!(sc_observation.sin_raw > 0 && sc_observation.sin_raw < 4095 &&
          sc_observation.cos_raw > 0 && sc_observation.cos_raw < 4095) ||
        bsp_elapsed_us(bsp_time_us(), em->cal.last_sample_us) > ENC_MAX_AGE_US)
        return CAL_ENCODER_SIGNAL;

    em_sc_begin(&sc_run, &sc_workspace, m->param.motor_polepairs);
    if (sc_run.released) return CAL_INVALID_REQUEST;
    uint32_t token = bsp_critical_enter();
    bool started = start_sweep(m, current);
    if (started) {
        em->sc_fast = false;
        em->raw_sample.referenced = false;
        em->cal.tick_div = 0;
        em->cal.result = CAL_ABORTED;
        em->cal.active = true;
    }
    bsp_critical_exit(token);
    return started ? CAL_OK : CAL_BUSY;
}

// Only consume fresh ADC2 pairs. Keep the ellipse solve outside the PWM ISR.
static void apply_sweep_step(tEncManager *em, const tEncCal_ctx *cal, eTuneOneState state) {
    if (state == TO_RUNNING && cal->step == 4U) {
        motor_stop(em->motor);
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

    // Check alignment quality once before sweeping. Gate protection runs independently.
    if (cal->step == 1U && cal->elapsed_ticks == 0U) {
        const float target = em->motor->enc_current.target;
        const tDq measured = em->motor->sensor.i_dq;
        if (!(fabsf(measured.d - target) <= 0.20f * target &&
              fabsf(measured.q) <= 0.20f * target)) {
            em_cal_abort(em, CAL_INVALID_DATA);
            return;
        }
    }
    // 开环命令由中频槽接收；只用在下一次命令生效后采到的角度。
    tCmdValue command = {.mode = MOTOR_OPENLOOP};
    command.value.openloop.value = cal->cmd.theta_e;
    if (motor_cmd_set(em->motor, &command))
        em->cal.last_command_us = bsp_time_us();
    else
        em_cal_abort(em, CAL_ABORTED);
}

void em_sincos_sample(tEncManager *em, uint16_t a, uint16_t b, uint32_t ts_us) {
    em->sc_a = a;
    em->sc_b = b;
    em->sc_delta = 0.f;
    em->sc_dt_us = 0U;
    const uint32_t limit = sc_age_limit(em);
    if (bsp_elapsed_us(bsp_time_us(), ts_us) > limit) {
        em->sc_reject = "SC_AGE";
        em->raw_sample.referenced = false;
        if (em->cal.active) em_cal_abort(em, CAL_ENCODER_SIGNAL);
        return;
    }
    em->cal.last_sample_us = ts_us;
    if (!em->cal.active || em->active_type != ENC_SINCOS) {
        em_sincos_observe(a,b);
        if (!em->sc_calibrated || !em->sc_cycles ||
            (!sc_observation.sin_norm && !sc_observation.cos_norm)) {
            em->sc_reject = !a || !b || a >= 4095 || b >= 4095 ? "SC_RAIL" : "SC_NORM";
            em->raw_sample.referenced = false;
            return;
        }
        // Track signal wraps within one rotor turn. Initial sector is relative.
        float phase = sc_observation.angle;
        if (em->raw_sample.referenced) {
            float delta = phase - em->sc_phase;
            uint32_t interval = bsp_elapsed_us(ts_us, em->raw_sample.ts_us);
            em->sc_delta = MATH_ANGLE_PI(delta);
            em->sc_dt_us = interval;
            if (!interval || interval > limit || fabsf(em->sc_delta) >= MATH_PI * .5f) {
                em->sc_reject = !interval || interval > limit ? "SC_GAP" : "SC_JUMP";
                em->raw_sample.referenced = false;
                return;
            }
            if (delta < -MATH_PI)
                em->sc_sector = (em->sc_sector + 1U) % em->sc_cycles;
            else if (delta > MATH_PI)
                em->sc_sector = em->sc_sector ? em->sc_sector - 1U : em->sc_cycles - 1U;
        } else em->sc_sector = 0;
        em->sc_reject = NULL;
        em->sc_phase = phase;
        float mech = (phase + MATH_2PI * em->sc_sector) / em->sc_cycles;
        const float weight = em->motor->param.sincos_fl;
        if (em->raw_sample.referenced && weight > 0.f && weight <= 1.f) {
            // Fade the history term during motion. Correction <= 0.01 electrical rad.
            float error = MATH_ANGLE_PI(em->raw_sample.angle_rad - mech);
            float scaled = error * em->motor->param.motor_polepairs / 0.02f;
            mech = MATH_ANGLE_2PI(mech + weight * error / (1.f + scaled * scaled));
        }
        publish_angle(em, (tEncSample){.ts_us=ts_us, .referenced=true,
            .angle_kind=BSP_ANGLE_MECHANICAL, .angle_rad=mech});
        return;
    }
    sc_observation = (tScObservation){.sin_raw = a, .cos_raw = b};
    tMotorCtrl *m = em->motor;
    bool startup = em->gate->startup_pending || !m->pwm.enabled;
    eTuneOneState state = em_sc_step(&sc_run, a, b, m->sensor.i_dq.d, startup,
                                    em->gate->fault == FAULT_NONE);
    float x, y;
    const tSinCosEncCfg *preview = sc_run.tracking ? &sc_run.fit : &sc_cfg;
    if ((sc_run.tracking || sc_result.stage == SC_READY) &&
        enc_sincos_vector(preview, a, b, &x, &y))
        publish_sc_vector(x, y);
    uint32_t token = bsp_critical_enter();
    if (em->cal.active) {
        em->cal.tick_div = 0;
        if (state == TO_DATA_INVALID)
            em_cal_abort(em, CAL_ENCODER_SIGNAL);
        else if (!startup || state != TO_RUNNING)
            apply_sweep_step(em, &sc_run.sweep, state);
    }
    bsp_critical_exit(token);
}

static const float sl_cal_hfi_v[3] = {0.50f, 0.80f, 1.00f};
static const float sl_cal_pol_v[3] = {0.85f, 1.10f, 1.40f};

static eCalibrationResult start_sl_calibration(tEncManager *em) {
    tMotorCtrl *m = em->motor;
    const tParameter *p = &m->param;
    if (em->gate->fault != FAULT_NONE || !em->gate->sp.zero_ready || m->mode != MOTOR_IDLE)
        return CAL_NOT_READY;
    float lmax = fmaxf(p->motor_ld, p->motor_lq);
    if (!(p->motor_rs > 0.0f && p->motor_ld > 0.0f && p->motor_lq > 0.0f &&
          p->motor_polepairs > 0u &&
          fabsf(p->motor_lq - p->motor_ld) >= 0.05f * lmax))
        return CAL_INVALID_REQUEST;
    em->cal.sl_saved_hfi_v = p->sl_hfi_volt;
    em->cal.sl_saved_pol_v = p->sl_pol_volt;
    em->cal.sl_cand = 0u;
    em->cal.sl_ticks = 0u;
    em->cal.sl_ok = false;
    m->param.sl_hfi_volt = sl_cal_hfi_v[0];
    m->param.sl_pol_volt = sl_cal_pol_v[0];
    if (em->cal.sl_mode == 2u) {
        /* Wait 200 ms after encoder sweep for current & rotor to settle before HFI/polarity. */
        uint32_t token = bsp_critical_enter();
        em->cal.sl_running = true;
        em->cal.active = true;
        em->cal.fit_pending = false;
        em->cal.result = CAL_OK;
        em->cal.tick_div = 4000u;
        bsp_critical_exit(token);
        return CAL_OK;
    }
    tCmdCfg cfg = {.mode = MOTOR_CURRENT_MODE};
    tCmdValue val = {.mode = MOTOR_CURRENT_MODE, .value.current = 0.0f};
    uint32_t token = bsp_critical_enter();
    bool ok = motor_cmd_cfg(m, &cfg) && motor_cmd_set(m, &val);
    if (ok) {
        m->sl.cal_force = 1u;
        em->cal.sl_running = true;
        em->cal.active = true;
        em->cal.fit_pending = false;
        em->cal.result = CAL_OK;
        em->cal.tick_div = 0u;
    } else {
        m->param.sl_hfi_volt = em->cal.sl_saved_hfi_v;
        m->param.sl_pol_volt = em->cal.sl_saved_pol_v;
    }
    bsp_critical_exit(token);
    return ok ? CAL_OK : CAL_NOT_READY;
}

eCalibrationResult em_cal_start(tEncManager *em, float current) {
    const tParameter *configured = em->settings;
    const tParameter *active = &em->motor->param;
    bool has_sl = configured->sensorless == SENSORLESS_HFISMO;
    bool has_enc = configured->rotor_enc != ENC_NONE;
    if (!has_sl && !has_enc)
        return CAL_UNSUPPORTED;
    if (active->sensorless != configured->sensorless || active->rotor_enc != configured->rotor_enc)
        return CAL_NOT_READY;

    em->cal.sl_mode = has_sl ? (has_enc ? 2u : 1u) : 0u;
    em->cal.sl_running = false;
    em->cal.sl_ok = false;
    em->cal.enc_done = false;

    if (em->cal.sl_mode == 1u)
        return start_sl_calibration(em);

    if (!tune_positive(current) || !(current <= active->motor_rated_current &&
        current <= em->gate->max_current) || !active->motor_polepairs)
        return CAL_INVALID_REQUEST;
    if (!(active->dclkp > 0 || active->dclki > 0) ||
        !(active->qclkp > 0 || active->qclki > 0) || !tune_positive(em->motor->timing.dt))
        return CAL_NOT_READY;
    if (configured->rotor_enc == ENC_SINCOS)
        return start_sc_calibration(em, current);
    if (!em_enc_is_spi(configured->rotor_enc) && configured->rotor_enc != ENC_INT)
        return CAL_UNSUPPORTED;
    return start_spi_calibration(em, current);
}

void em_cal_abort(tEncManager *em, eCalibrationResult result) {
    uint32_t token = bsp_critical_enter();
    if (em->cal.sl_running) {
        em->motor->sl.cal_force = 0u;
        em->motor->param.sl_hfi_volt = em->cal.sl_saved_hfi_v;
        em->motor->param.sl_pol_volt = em->cal.sl_saved_pol_v;
        em->cal.sl_running = false;
    }
    if (em->cal.fit_pending) {
        em->cal.fit_pending = false;
        em->cal.result = result;
    }
    if (em->cal.active) {
        motor_stop(em->motor);
        em->cal.result = result;
        em->cal.active = false;
    }
    bsp_critical_exit(token);
}

bool em_cal_finished(tEncManager *em, eCalibrationResult *result) {
    if (em->cal.active)
        return false;
    if (em->cal.fit_pending) {
        eTuneOneState state = em->active_type == ENC_SINCOS ?
            em_sc_finish(&sc_run, !em->gate->enable && !em->motor->pwm.enabled &&
                         em->motor->mode == MOTOR_IDLE) : enc_cal_finish(&em->calibration);
        const tEncCal_ctx *c = em->active_type == ENC_SINCOS ? &sc_run.sweep : &em->calibration;
        em->cal.fitted_ratio = c->fit.fitted_ratio;
#if XDR_ENC_TRACE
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
        if (em->cal.result == CAL_OK) {
            em->cal.enc_done = true;
            if (em->cal.sl_mode == 2u) {
                eCalibrationResult sl_res = start_sl_calibration(em);
                if (sl_res == CAL_OK)
                    return false;
                em->cal.result = sl_res;
            }
        }
    }
    *result = em->cal.result;
    return true;
}

bool em_cal_apply(tEncManager *em) {
    if (em->cal.active || em->cal.result != CAL_OK)
        return false;
    tMotorCtrl *m = em->motor;

    if (em->cal.sl_mode == 1u) {
        if (!em->cal.sl_ok) return false;
        uint32_t token = bsp_critical_enter();
        bool ok = em->gate->fault == FAULT_NONE && !em->gate->enable &&
                  m->mode == MOTOR_IDLE && !m->pwm.enabled;
        if (ok) {
            em->settings->sl_hfi_volt = m->param.sl_hfi_volt = em->cal.sl_hfi_v;
            em->settings->sl_pol_volt = m->param.sl_pol_volt = em->cal.sl_pol_v;
            em->settings->hfi_smo_threshold = m->param.hfi_smo_threshold = em->cal.sl_thresh;
        }
        bsp_critical_exit(token);
        return ok;
    }

    bool sc = em->active_type == ENC_SINCOS;
    const tEncCal_ctx *cal = sc ? &sc_run.sweep : &em->calibration;
    if (cal->state != TO_DONE)
        return false;
    if (!isfinite(cal->out.theta_offset) || !cal->out.pole_pairs ||
        !m->param.motor_polepairs || cal->out.pole_pairs != m->param.motor_polepairs)
        return false;

    tParameter result = m->param;
    if (sc) {
        const tSinCosEncCfg *fit = &sc_run.fit;
        result.sin_amp = sc_volts / fit->sin_gain;
        result.cos_amp = sc_volts / fit->cos_gain;
        result.sin_offset = sc_volts * fit->sin_offset;
        result.cos_offset = sc_volts * fit->cos_offset;
        result.sincos_cross = fit->cross;
        // White noise: Var(second difference) = 6 sigma^2. For a first-order
        // filter with history weight w, Var(out)/Var(in) = (1-w)/(1+w).
        if (sc_run.noise_count == 256U) {
            const float k = cal->fit.fitted_ratio;
            float variance = sc_run.noise_sum * k * k / (6.f * sc_run.noise_count);
            const float target = 0.0015f * 0.0015f; // electrical rad^2
            result.sincos_fl = MATH_CLAMP((variance - target) / (variance + target), 0.f, 0.75f);
        }
        if (!sc_parameters_valid(&result)) return false;
    }
    uint32_t token = bsp_critical_enter();
    bool applied = em->gate->fault == FAULT_NONE && !em->gate->enable &&
                   m->mode == MOTOR_IDLE && !m->pwm.enabled;
    if (applied) {
        bool reversed = m->param.positive_dir != cal->out.direction;
        if (sc) {
            em->settings->sin_amp = m->param.sin_amp = result.sin_amp;
            em->settings->cos_amp = m->param.cos_amp = result.cos_amp;
            em->settings->sin_offset = m->param.sin_offset = result.sin_offset;
            em->settings->cos_offset = m->param.cos_offset = result.cos_offset;
            em->settings->sincos_cross = m->param.sincos_cross = result.sincos_cross;
            em->settings->sincos_ratio = m->param.sincos_ratio = cal->fit.fitted_ratio;
            em->settings->sincos_fl = m->param.sincos_fl = result.sincos_fl;
            sc_result.rms = sc_workspace.rms;
        }
        m->param.theta_offset = cal->out.theta_offset;
        m->param.positive_dir = cal->out.direction;
        em_apply_calibration(em, &m->param);
        mc_clear_ripple(&m->param);
        mc_clear_ripple(em->settings);
        m->ripple_enabled = false;
        memset(m->ripple_slots,0,sizeof m->ripple_slots);
        sensor_apply_encoder(&m->sensor, &m->param, reversed);
    }
    bsp_critical_exit(token);
    if (applied) {
        em->settings->theta_offset = m->param.theta_offset;
        em->settings->positive_dir = cal->out.direction;
        if (em->cal.sl_mode == 2u && em->cal.sl_ok) {
            em->settings->sl_hfi_volt = m->param.sl_hfi_volt = em->cal.sl_hfi_v;
            em->settings->sl_pol_volt = m->param.sl_pol_volt = em->cal.sl_pol_v;
            em->settings->hfi_smo_threshold = m->param.hfi_smo_threshold = em->cal.sl_thresh;
        }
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
    if (em->cal.sl_running) {
        tMotorCtrl *m = em->motor;
        if (em->cal.tick_div > 0u) {
            if (--em->cal.tick_div == 0u) {
                tCmdCfg cfg = {.mode = MOTOR_CURRENT_MODE};
                tCmdValue val = {.mode = MOTOR_CURRENT_MODE, .value.current = 0.0f};
                if (!motor_cmd_cfg(m, &cfg) || !motor_cmd_set(m, &val)) {
                    em_cal_abort(em, CAL_NOT_READY);
                    return;
                }
                m->sl.cal_force = 1u;
            }
            return;
        }
        ++em->cal.sl_ticks;
        bool failed = (m->mode == MOTOR_IDLE) || (m->sl.fault_code != 0u);
        bool done = !failed && (m->sl.stage == 3u) && (em->cal.sl_ticks >= 300u);
        if (done && m->sl.hfi_good >= 15u && fabsf(m->sl.pol_delta) >= 0.10f) {
            float pp = (float)m->param.motor_polepairs;
            em->cal.sl_hfi_v = sl_cal_hfi_v[em->cal.sl_cand];
            em->cal.sl_pol_v = sl_cal_pol_v[em->cal.sl_cand];
            em->cal.sl_thresh = (m->param.hfi_smo_threshold > 1.0f)
                ? m->param.hfi_smo_threshold
                : MATH_CLAMP(280.0f / pp, 12.0f, 30.0f);
            em->cal.sl_ok = true;
            em->cal.sl_running = false;
            m->sl.cal_force = 0u;
            m->param.sl_hfi_volt = em->cal.sl_saved_hfi_v;
            m->param.sl_pol_volt = em->cal.sl_saved_pol_v;
            motor_stop(m);
            em->cal.result = CAL_OK;
            em->cal.active = false;
            return;
        }
        if (failed || em->cal.sl_ticks >= 320u) {
            if (++em->cal.sl_cand < 3u) {
                motor_stop(m);
                em->cal.sl_ticks = 0u;
                m->param.sl_hfi_volt = sl_cal_hfi_v[em->cal.sl_cand];
                m->param.sl_pol_volt = sl_cal_pol_v[em->cal.sl_cand];
                tCmdCfg cfg = {.mode = MOTOR_CURRENT_MODE};
                tCmdValue val = {.mode = MOTOR_CURRENT_MODE, .value.current = 0.0f};
                if (!motor_cmd_cfg(m, &cfg) || !motor_cmd_set(m, &val)) {
                    em_cal_abort(em, CAL_NOT_READY);
                } else {
                    m->sl.cal_force = 1u;
                }
            } else {
                em_cal_abort(em, CAL_INVALID_DATA);
            }
        }
        return;
    }
    if (em->active_type == ENC_SINCOS) {
        if (++em->cal.tick_div >= ENC_CAL_DIV * 5U)
            em_cal_abort(em, CAL_ENCODER_SIGNAL);
        return;
    }

    const tEncSample sample = em->raw_sample;
    const uint32_t now = bsp_time_us();
    const uint32_t sample_age = bsp_elapsed_us(now, sample.ts_us);
    if (!sample.referenced || sample_age > ENC_MAX_AGE_US) {
        em_cal_abort(em, CAL_ENCODER_SIGNAL);
        return;
    }
    if (em->gate->startup_pending || ++em->cal.tick_div < ENC_CAL_DIV || !em->motor->pwm.enabled)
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
    eTuneOneState state = enc_cal_update(cal, em->cal.position, em->motor->sensor.i_dq.d);
    apply_sweep_step(em, cal, state);
}
