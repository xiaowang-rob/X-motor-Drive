#include "tune_alg.h"

#include "bsp_math.h"
#include <string.h>

static float dft_mag(float re, float im, uint16_t n) {
    return 2.0f * hypotf(re, im) / (float) n;
}

enum {
    RS_SEARCH,
    RS_ALIGN,
    RS_APPROACH_LOW,
    RS_HOLD_LOW_BEFORE,
    RS_RISE,
    RS_HOLD_HIGH,
    RS_FALL,
    RS_HOLD_LOW_AFTER,
    RS_ROTATE,
    LS_ALIGN,
    LS_MEASURE,
};

#define RS_MIN_GOOD_WINDOWS 9U
#define RS_HOLD_SETTLE_WINDOWS 2U
#define RS_BIAS_RATIO 0.65f
#define RS_SEARCH_CURRENT_RATIO 0.80f
#define RS_PEAK_CONFIRM_RATIO 0.75f
#define RS_DUTY_TOP_RATIO 0.95f
#define RS_DIRECTION_STEP (MATH_2PI / 3.0f)

void tune_rl_init(tTune_rl_ctx *c, tTune_rl_cfg cfg) {
    memset(c, 0, sizeof(*c));
    c->cfg = cfg;
    if (!tune_positive(cfg.current_limit) || !tune_positive(cfg.duty_max) ||
        cfg.duty_max > 0.5f || !tune_positive(cfg.dt) ||
        !tune_positive(cfg.search_duty_step) || !cfg.window_ticks ||
        !cfg.rs_align_ticks || !cfg.ls_align_ticks || !cfg.transition_ticks ||
        cfg.window_ticks > cfg.timeout_ticks / RL_RS_SWEEP_WINDOWS ||
        cfg.timeout_ticks <= cfg.rs_align_ticks || cfg.timeout_ticks <= cfg.ls_align_ticks ||
        cfg.timeout_ticks <= cfg.transition_ticks ||
        !tune_positive(cfg.rs_min) || !isfinite(cfg.rs_max) || cfg.rs_max <= cfg.rs_min ||
        !tune_positive(cfg.rs_phase_diff_thr_coef) || !tune_positive(cfg.omega_h) ||
        !tune_positive(cfg.omega_dt) || cfg.n_per_cycle < 8 ||
        fabsf(cfg.omega_dt * cfg.n_per_cycle - MATH_2PI) > 1e-3f ||
        !cfg.avg_cycles || !tune_positive(cfg.ls_min) || !isfinite(cfg.ls_max) ||
        cfg.ls_max <= cfg.ls_min) {
        c->state = TO_DATA_INVALID;
        return;
    }
    // 电压和电流用同一滤波器；电流端点和窗口积分来自同一滤波序列。
    c->filter_alpha = cfg.dt / (cfg.dt + 0.0005f);
}

static void rl_next(tTune_rl_ctx *c, uint8_t step) {
    c->step = step;
    c->tick_cnt = 0;
}

/* 仅重试一次清楚偏离其余窗口的样本；上下坡保留各自最少窗口数。 */
static bool rs_refit_outlier(tTune_rl_ctx *c, float r, float l, float offset, float rmse) {
    const uint32_t count = c->rs_fit.n;
    uint32_t worst = count;
    float worst_error = 2.5f * rmse;
    for (uint32_t i = 0; i < count; ++i) {
        const tRlRsWindow *w = &c->rs_windows[i];
        const uint8_t leg_count = i < c->rise_window_end ?
            c->rise_good_windows : c->sweep_good_windows;
        if (w->ramp && leg_count <= RS_MIN_GOOD_WINDOWS)
            continue;
        float error = fabsf(w->voltage - (r * w->current + l * w->current_rate + offset));
        if (error > worst_error) {
            worst_error = error;
            worst = i;
        }
    }
    if (worst == count)
        return false;

    tLS3D fit = {0};
    float min_i = INFINITY, max_i = -INFINITY;
    for (uint32_t i = 0; i < count; ++i) {
        if (i == worst)
            continue;
        const tRlRsWindow *w = &c->rs_windows[i];
        ls3d_accum(&fit, w->current, w->current_rate, w->voltage);
        min_i = MATH_MINF(min_i, w->current);
        max_i = MATH_MAXF(max_i, w->current);
    }

    float new_r, new_l, new_offset;
    if (!ls3d_fit(&fit, &new_r, &new_l, &new_offset) || fabsf(new_r - r) > 0.10f * r)
        return false;
    c->rs_fit = fit;
    c->min_i = min_i;
    c->max_i = max_i;
    c->rs_rejected_windows[c->angle_idx] = 1U;
    return true;
}

static eTuneOneState rs_fit_direction(tTune_rl_ctx *c) {
    float resistance;
    const tLS3D *fit = &c->rs_fit;
    for (;;) {
        float inductance, offset;
        float current_span = c->max_i - c->min_i;
        if (current_span < 0.2f * c->cfg.current_limit ||
            !ls3d_fit(fit, &resistance, &inductance, &offset) ||
            !tune_positive(resistance))
            return TO_DATA_INVALID;

        float voltage_span = resistance * current_span;
        if (voltage_span < 3.0f * c->voltage_step)
            return TO_DATA_INVALID;

        float mse = (fit->syy - resistance * fit->s1y - inductance * fit->s2y) / fit->n;
        float rmse = sqrtf(fmaxf(0.0f, mse));
        float limit = fmaxf(0.10f * voltage_span, 0.5f * c->voltage_step);
        c->rs_fit_rmse[c->angle_idx] = rmse;
        c->rs_fit_limit[c->angle_idx] = limit;
        if (isfinite(mse) && rmse <= limit)
            break;
        if (!isfinite(mse) || c->rs_rejected_windows[c->angle_idx] ||
            !rs_refit_outlier(c, resistance, inductance, offset, rmse))
            return TO_RS_FIT_RESIDUAL;
    }
    c->rs_meas[c->angle_idx] = resistance;

    if (c->angle_idx == 2U) {
        const float *r = c->rs_meas;
        c->out.rs = (r[0] + r[1] + r[2]) / 3.0f;
        if (c->out.rs < c->cfg.rs_min || c->out.rs > c->cfg.rs_max)
            return TO_DATA_INVALID;
        // 星形等效相电阻 R_phase = 2*R_direction - Rs。
        float lo = MATH_MINF(r[0], MATH_MINF(r[1], r[2]));
        float hi = MATH_MAXF(r[0], MATH_MAXF(r[1], r[2]));
        if (2.0f * (hi - lo) > c->cfg.rs_phase_diff_thr_coef * c->out.rs)
            return TO_DATA_IMBALANCE;
    }
    return TO_RUNNING;
}

/* 固定角度、同极性扫幅。每窗用梯形积分，随后除以窗口时长，
 * 把 ∫u=R∫i+LΔi+bT 转成平均电压对平均电流和 Δi/T 的回归。
 */
static void rs_collect_window(tTune_rl_ctx *c, float previous_i, bool ramp) {
    if (c->window_count == 0U)
        c->window_start_i = previous_i;
    c->sum_i += 0.5f * (previous_i + c->filtered_i);
    c->sum_u += c->filtered_u;
    c->sum_q_sq += c->filtered_q * c->filtered_q;
    if (++c->window_count == c->cfg.window_ticks) {
        float mean_i = c->sum_i / c->window_count;
        float rms_q = sqrtf(c->sum_q_sq / c->window_count);
        c->rs_peak_q_rms[c->angle_idx] = MATH_MAXF(c->rs_peak_q_rms[c->angle_idx], rms_q);
        if (rms_q <= 0.15f * c->cfg.current_limit) {
            const float window_time = c->cfg.dt * c->window_count;
            tRlRsWindow window = {
                .current = mean_i,
                .current_rate = (c->filtered_i - c->window_start_i) / window_time,
                .voltage = c->sum_u / c->window_count,
                .ramp = ramp,
            };
            c->rs_windows[c->rs_fit.n] = window;
            ls3d_accum(&c->rs_fit, window.current, window.current_rate, window.voltage);
            c->min_i = MATH_MINF(c->min_i, mean_i);
            c->max_i = MATH_MAXF(c->max_i, mean_i);
            if (ramp)
                ++c->sweep_good_windows;
        }
        c->window_count = 0U;
        c->sum_i = c->sum_u = c->sum_q_sq = 0.0f;
    }
}

static eTuneOneState rs_sweep(tTune_rl_ctx *c, float previous_i) {
    rs_collect_window(c, previous_i, true);
    uint32_t sweep_ticks = RL_RS_SWEEP_WINDOWS * c->cfg.window_ticks;
    float progress = (float)c->tick_cnt / (float)sweep_ticks;
    bool rising = c->step == RS_RISE;
    float fraction = rising ? progress : 1.0f - progress;
    c->cmd.duty = c->duty_peak *
        (RS_BIAS_RATIO + fraction * (RS_DUTY_TOP_RATIO - RS_BIAS_RATIO));
    if (c->tick_cnt < sweep_ticks)
        return TO_RUNNING;
    // 上升和下降分别要求有足够窗口，避免单侧数据拟合 R、L 和截距。
    if (c->sweep_good_windows < RS_MIN_GOOD_WINDOWS)
        return TO_RS_CROSS_CURRENT;
    if (rising) {
        c->rise_good_windows = c->sweep_good_windows;
        rl_next(c, RS_HOLD_HIGH);
    } else {
        rl_next(c, RS_HOLD_LOW_AFTER);
    }
    return TO_RUNNING;
}

/* 保持占空比，跳过边沿暂态后取稳态窗口。两段斜坡仍单独检查有效窗口数。 */
static eTuneOneState rs_hold(tTune_rl_ctx *c, float previous_i) {
    const uint32_t settle_ticks = RS_HOLD_SETTLE_WINDOWS * c->cfg.window_ticks;
    if (c->tick_cnt > settle_ticks)
        rs_collect_window(c, previous_i, false);
    if (c->tick_cnt < settle_ticks + RL_RS_HOLD_WINDOWS * c->cfg.window_ticks)
        return TO_RUNNING;

    switch (c->step) {
        case RS_HOLD_LOW_BEFORE:
            rl_next(c, RS_RISE);
            return TO_RUNNING;
        case RS_HOLD_HIGH:
            c->rise_window_end = (uint8_t)c->rs_fit.n;
            c->sweep_good_windows = 0U;
            rl_next(c, RS_FALL);
            return TO_RUNNING;
        default: {
            eTuneOneState result = rs_fit_direction(c);
            if (result == TO_RUNNING)
                rl_next(c, RS_ROTATE);
            return result;
        }
    }
}

static eTuneOneState rs_update(tTune_rl_ctx *c, float id, float iq, float ud) {
    const float previous_i = c->filtered_i;
    c->filtered_i += c->filter_alpha * (id - c->filtered_i);
    c->filtered_q += c->filter_alpha * (iq - c->filtered_q);
    c->filtered_u += c->filter_alpha * (ud - c->filtered_u);
    if (fabsf(c->filtered_i) > c->cfg.current_limit ||
        fabsf(c->filtered_q) > c->cfg.current_limit)
        return TO_DATA_INVALID;

    switch (c->step) {
        case RS_SEARCH:
            if (c->peak_hold_ticks == 0U &&
                c->filtered_i >= RS_SEARCH_CURRENT_RATIO * c->cfg.current_limit) {
                c->peak_hold_ticks = 1U;
                c->peak_hold_sum = 0.0f;
                break;
            }
            if (c->peak_hold_ticks != 0U) {
                // 先等一个窗口消除转场/升压暂态，再用下一个窗口均值确认峰值。
                if (c->peak_hold_ticks > c->cfg.window_ticks)
                    c->peak_hold_sum += c->filtered_i;
                if (c->peak_hold_ticks++ < 2U * c->cfg.window_ticks)
                    break;
                c->peak_hold_ticks = 0U;
                if (c->peak_hold_sum / c->cfg.window_ticks >=
                    RS_PEAK_CONFIRM_RATIO * c->cfg.current_limit) {
                    c->duty_peak = c->cmd.duty;
                    if (c->angle_idx == 0U)
                        c->inductance_duty = 0.5f * c->duty_peak;
                    rl_next(c, RS_ALIGN);
                    break;
                }
            }
            if (c->cmd.duty >= c->cfg.duty_max)
                return TO_DATA_INVALID;
            c->cmd.duty = MATH_MINF(c->cmd.duty + c->cfg.search_duty_step, c->cfg.duty_max);
            break;
        case RS_ALIGN: {
            const float top = RS_DUTY_TOP_RATIO * c->duty_peak;
            c->cmd.duty = MATH_MAXF(top, c->cmd.duty - c->cfg.search_duty_step);
            if (c->cmd.duty > top)
                c->tick_cnt = 0U;
            else if (c->tick_cnt >= c->cfg.rs_align_ticks)
                rl_next(c, RS_APPROACH_LOW);
            break;
        }
        case RS_APPROACH_LOW: {
            const float bias = RS_BIAS_RATIO * c->duty_peak;
            c->cmd.duty = MATH_MAXF(bias, c->cmd.duty - c->cfg.search_duty_step);
            if (c->cmd.duty == bias) {
                c->rs_fit = (tLS3D){0};
                c->sweep_good_windows = 0U;
                c->voltage_step = 0.0f;
                c->min_i = INFINITY;
                c->max_i = -INFINITY;
                rl_next(c, RS_HOLD_LOW_BEFORE);
            }
            break;
        }
        case RS_HOLD_LOW_BEFORE:
        case RS_HOLD_HIGH:
        case RS_HOLD_LOW_AFTER:
            return rs_hold(c, previous_i);
        case RS_RISE:
        case RS_FALL:
            return rs_sweep(c, previous_i);
        case RS_ROTATE:
            // 保留扫幅低点励磁，缓慢拖动转子；转场不累计样本。
            c->cmd.theta_e = RS_DIRECTION_STEP *
                (c->angle_idx + (float)c->tick_cnt / (float)c->cfg.transition_ticks);
            if (c->tick_cnt == c->cfg.transition_ticks) {
                ++c->angle_idx;
                if (c->angle_idx < 3U) {
                    rl_next(c, RS_SEARCH);
                } else {
                    c->cmd.theta_e = 0.0f;
                    rl_next(c, LS_ALIGN);
                }
            }
            break;
        default:
            return TO_DATA_INVALID;
    }
    return TO_RUNNING;
}

eTuneOneState tune_rl_update(tTune_rl_ctx *c, float id, float iq, float ud,
                             float uq, float voltage_step) {
    if (c->state != TO_RUNNING)
        return c->state;
    if (!isfinite(id) || !isfinite(iq) || !isfinite(ud) || !isfinite(uq)) {
        c->state = TO_DATA_INVALID;
        goto stop;
    }
    if (++c->tick_cnt > c->cfg.timeout_ticks) {
        c->state = TO_TIMEOUT;
        goto stop;
    }
    if (c->step < LS_ALIGN) {
        c->voltage_step = fmaxf(c->voltage_step, voltage_step);
        c->state = rs_update(c, id, iq, ud);
    } else if (c->step == LS_ALIGN) {
        const float error = c->inductance_duty - c->cmd.duty;
        const float step = c->cfg.search_duty_step;
        c->cmd.duty = fabsf(error) <= step ? c->inductance_duty :
            c->cmd.duty + copysignf(step, error);
        if (c->cmd.duty != c->inductance_duty)
            c->tick_cnt = 0U;
        else if (c->tick_cnt >= c->cfg.ls_align_ticks)
            rl_next(c, LS_MEASURE);
    } else {
        // 偏置和注入均取 α 方向峰值的一半，合成命令不超过扫幅峰值。
        // 保留原有单频 DFT 和 PWM 零阶保持电感模型。
        float co = MATH_COS(c->cmd.theta_e), si = MATH_SIN(c->cmd.theta_e);
        float ia = id * co - iq * si, ib = id * si + iq * co;
        float ua = ud * co - uq * si, ub = ud * si + uq * co;
        float phase = c->cfg.omega_dt * c->dft_cnt;
        float sn = MATH_SIN(phase), cs = MATH_COS(phase);
        float i = c->uidx == 0 ? ia : ib, u = c->uidx == 0 ? ua : ub;
        c->sum_re += i * cs;
        c->sum_im += i * sn;
        c->sum_ure += u * cs;
        c->sum_uim += u * sn;
        if (++c->dft_cnt >= c->cfg.n_per_cycle) {
            c->dft_cnt = 0;
            if (c->cycle_cnt >= 2) {
                c->amp_sum += dft_mag(c->sum_re, c->sum_im, c->cfg.n_per_cycle);
                c->uamp_sum +=
                        dft_mag(c->sum_ure, c->sum_uim, c->cfg.n_per_cycle);
            }
            c->sum_re = c->sum_im = c->sum_ure = c->sum_uim = 0;
            if (++c->cycle_cnt >= (uint16_t) c->cfg.avg_cycles + 2) {
                float im = c->amp_sum / c->cfg.avg_cycles,
                        um = c->uamp_sum / c->cfg.avg_cycles;
                if (im < 1e-6f || !tune_positive(im) || !tune_positive(um)) {
                    c->state = TO_LS_WEAK_SIGNAL;
                    goto stop;
                }
                float z = um / im, r = c->out.rs;
                float sh, ch;
                MATH_SIN_COS(c->cfg.omega_dt * 0.5f, &sh, &ch);
                float q = (z * z - r * r) / (4 * r * r * sh * sh);
                if (!tune_positive(q)) {
                    c->state = TO_DATA_INVALID;
                    goto stop;
                }
                float one_minus_a = 2 / (1 + sqrtf(1 + 4 * q));
                float l = -r * (c->cfg.omega_dt / c->cfg.omega_h) /
                          log1pf(-one_minus_a);
                if (!isfinite(l) || l < c->cfg.ls_min || l > c->cfg.ls_max) {
                    c->state = TO_DATA_INVALID;
                    goto stop;
                }
                c->out.ldq[c->uidx] = l;
                if (c->uidx == 1) {
                    c->state = TO_DONE;
                    goto stop;
                }
                c->uidx = 1;
                c->cycle_cnt = 0;
                c->tick_cnt = 0;
                c->amp_sum = c->uamp_sum = 0;
            }
        }
        float h = c->inductance_duty * MATH_SIN(c->cfg.omega_dt * c->dft_cnt);
        float da = c->inductance_duty + (c->uidx == 0 ? h : 0), db = c->uidx == 1 ? h : 0;
        c->cmd.duty = hypotf(da, db);
        c->cmd.theta_e = MATH_ANGLE_2PI(atan2f(db, da));
    }
stop:
    if (c->state != TO_RUNNING)
        memset(&c->cmd, 0, sizeof(c->cmd));
    return c->state;
}
