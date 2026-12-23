#include "mc_psif.h"

#include "bsp_math.h"
#include <string.h>

/* 磁链模型 uq=Rs*iq+Lq*diq/dt+ωe*(Ld*id+ψf)。
 * 稳态且 id≈0 时 y=uq-Rs*iq=ψf*ωe+b；跨多个转速拟合 ψf，
 * 截距 b 吸收近似固定电压偏差。持续在速度带内等待，再采样；失稳重新等待。
 * 调用者保证电流稳态、无弱磁、实际 uq 可信；速度带只检查转速，不证明 diq/dt≈0。
 * Ke=p*ψf，单位 V/(rad/s mech)，为相电压峰值约定，不能直接与线电压 RMS Kv
 * 混用。
 */
void tune_psif_init(tTune_psif_ctx *c, tTune_psif_cfg cfg) {
    memset(c, 0, sizeof(*c));
    c->cfg = cfg;
    if (!tune_positive(cfg.rs_known) || !tune_positive(cfg.vel_low) ||
        !isfinite(cfg.vel_high) || cfg.vel_high <= cfg.vel_low ||
        cfg.num_points < 2 || !cfg.pole_pairs || !cfg.steady_ticks ||
        !cfg.sample_ticks || !tune_positive(cfg.vel_band) ||
        !tune_positive(cfg.fit_max_mse) ||
        (uint64_t) cfg.timeout_ticks <=
        (uint64_t) cfg.steady_ticks + cfg.sample_ticks)
        c->state = TO_DATA_INVALID;
}

eTuneOneState tune_psif_update(tTune_psif_ctx *c, float uq, float iq,
                               float vel) {
    if (c->state != TO_RUNNING)
        return c->state;
    if (!isfinite(uq) || !isfinite(iq) || !isfinite(vel)) {
        c->state = TO_DATA_INVALID;
        goto stop;
    }
    if (++c->elapsed_ticks > c->cfg.timeout_ticks) {
        c->state = TO_TIMEOUT;
        goto stop;
    }
    float target = c->cfg.vel_low + (c->cfg.vel_high - c->cfg.vel_low) *
                   c->point_idx /
                   (float) (c->cfg.num_points - 1);
    c->cmd.vel = target;
    if (fabsf(vel - target) > c->cfg.vel_band) {
        c->tick_cnt = 0;
        // 已取得的稳态样本仍有效；只重置当前连续稳态等待。
        return c->state;
    }
    if (c->tick_cnt < c->cfg.steady_ticks) {
        c->tick_cnt++;
        return c->state;
    }
    ls1d_accum(&c->ls, vel * c->cfg.pole_pairs, uq - c->cfg.rs_known * iq);
    if (++c->samples >= c->cfg.sample_ticks) {
        c->point_idx++;
        c->tick_cnt = c->samples = c->elapsed_ticks = 0;
        if (c->point_idx >= c->cfg.num_points) {
            float k, b, mse;
            if (!ls1d_fit(&c->ls, &k, &b, &mse) || !tune_positive(k) || k > 1.0f ||
                mse > c->cfg.fit_max_mse)
                c->state = TO_DATA_INVALID;
            else {
                c->out.psi_f = k;
                c->out.ke = k * c->cfg.pole_pairs;
                c->out.kt = 1.5f * c->out.ke;
                c->state = TO_DONE;
            }
        } else
            c->cmd.vel = c->cfg.vel_low + (c->cfg.vel_high - c->cfg.vel_low) *
                         c->point_idx /
                         (float) (c->cfg.num_points - 1);
    }
stop:
    if (c->state != TO_RUNNING)
        c->cmd.vel = 0;
    return c->state;
}
