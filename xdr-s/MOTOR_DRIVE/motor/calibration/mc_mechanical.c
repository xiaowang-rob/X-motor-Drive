#include "mc_mechanical.h"

#include "bsp_math.h"
#include <string.h>

/* J/B 模型 Te=1.5*p*ψf*iq=J*α+B*ω+TL。
 * 正向加速与制动两段联合拟合；单一恒转矩段三参数可能共线，必须同时激励。
 * α 来自机械速度差分；α、ω、Te 用相同低通，保证滤波后的模型时间一致。
 * 只在正向运动范围采样，TL 可包含该方向的库仑摩擦；越零立即停止制动。
 * 输出为电机轴折算总惯量；负载近似恒定，id≈0，忽略磁阻转矩。
 * 噪声仍会造成自变量误差偏置，需用台架数据检查残差和参数重复性。
 */
void tune_jb_init(tTune_JB_ctx *c, tTune_JB_cfg cfg) {
    memset(c, 0, sizeof(*c));
    c->cfg = cfg;
    if (!tune_positive(cfg.psi_f) || !cfg.pole_pairs || !tune_positive(cfg.iq_high) ||
        !tune_positive(cfg.vel_settle) || !isfinite(cfg.vel_max) ||
        cfg.vel_max <= cfg.vel_settle || !tune_positive(cfg.alpha_lpf) ||
        cfg.alpha_lpf > 1 || cfg.min_samples < 10 ||
        cfg.timeout_ticks <= cfg.skip_ticks || cfg.timeout_ticks <= 500)
        c->state = TO_DATA_INVALID;
}

eTuneOneState tune_jb_update(tTune_JB_ctx *c, float vel, float iq, float ts) {
    if (c->state != TO_RUNNING)
        return c->state;
    if (!isfinite(vel) || !isfinite(iq) || !tune_positive(ts)) {
        c->state = TO_DATA_INVALID;
        goto stop;
    }
    if (++c->tick_cnt > c->cfg.timeout_ticks) {
        c->state = TO_TIMEOUT;
        goto stop;
    }
    float te = 1.5f * c->cfg.pole_pairs * c->cfg.psi_f * iq;
    float a = (vel - c->vel_prev) / ts;
    c->vel_prev = vel;
    float f = c->cfg.alpha_lpf;
    c->alpha_filt += f * (a - c->alpha_filt);
    c->vel_filt += f * (vel - c->vel_filt);
    c->torque_filt += f * (te - c->torque_filt);
    c->cmd.iq = 0;
    if (c->step == 0) {
        if (fabsf(vel) < c->cfg.vel_settle)
            c->samples_accel++;
        else
            c->samples_accel = 0;
        if (c->samples_accel >= 500) {
            c->samples_accel = 0;
            c->tick_cnt = 0;
            c->step = 1;
            c->alpha_filt = 0;
            c->vel_filt = vel;
            c->torque_filt = te;
        }
    } else if (c->step == 1) {
        c->cmd.iq = c->cfg.iq_high;
        if (vel < -c->cfg.vel_settle) {
            c->state = TO_DATA_INVALID;
            goto stop;
        }
        if (c->tick_cnt > c->cfg.skip_ticks && vel > c->cfg.vel_settle) {
            ls3d_accum(&c->ls, c->alpha_filt, c->vel_filt, c->torque_filt);
            c->samples_accel++;
        }
        if (vel >= c->cfg.vel_max) {
            c->step = 2;
            c->tick_cnt = 0;
            c->cmd.iq = -c->cfg.iq_high;
        }
    } else if (c->step == 2) {
        c->cmd.iq = -c->cfg.iq_high;
        if (vel <= c->cfg.vel_settle) {
            c->step = 3;
            c->cmd.iq = 0;
        } else if (c->tick_cnt > c->cfg.skip_ticks) {
            ls3d_accum(&c->ls, c->alpha_filt, c->vel_filt, c->torque_filt);
            c->samples_decel++;
        }
    }
    if (c->step == 3) {
        float j, b, tl;
        if (c->ls.n < c->cfg.min_samples || c->samples_accel < 5 ||
            c->samples_decel < 5)
            c->state = TO_DATA_NOISE;
        else if (!ls3d_fit(&c->ls, &j, &b, &tl) || j < 1e-7f || j > 100 ||
                 b < 0)
            c->state = TO_DATA_INVALID;
        else {
            float residual =
                    fmaxf(0, c->ls.syy - j * c->ls.s1y - b * c->ls.s2y);
            if (!isfinite(residual) || !tune_positive(c->ls.syy) ||
                residual > 0.1f * c->ls.syy)
                c->state = TO_DATA_NOISE;
            else {
                c->out.j = j;
                c->out.b = b;
                c->out.tl = tl;
                c->state = TO_DONE;
            }
        }
    }
stop:
    if (c->state != TO_RUNNING)
        c->cmd.iq = 0;
    return c->state;
}
