#ifndef MC_PSIF_H
#define MC_PSIF_H

#include "tune_common.h"

/* 磁链：稳态 id≈0 时 uq-Rs*iq=ωe*ψf；多速度带截距拟合斜率。
 * uq 是实际施加 q 轴电压反馈（V），不是开环控制指令。
 */
typedef struct {
    float rs_known, vel_low, vel_high;
    uint8_t num_points;
    uint32_t steady_ticks, sample_ticks, timeout_ticks; // 每点总超时
    float vel_band, fit_max_mse;                        // 拟合 MSE 单位 V²
    uint8_t pole_pairs;
} tTune_psif_cfg;
typedef struct {
    eTuneOneState state;
    tTune_psif_cfg cfg;
    struct {
        float vel;
    } cmd;
    uint8_t point_idx;
    uint32_t tick_cnt, elapsed_ticks, samples;
    tLS1D ls;
    struct {
        float psi_f, ke, kt; // Wb, phase peak V/(mechanical rad/s), N m/peak A
    } out;
} tTune_psif_ctx;
void tune_psif_init(tTune_psif_ctx *ctx, tTune_psif_cfg cfg);
// vel 已换到电角正方向的机械 rad/s；id≈0、无弱磁，由调用者保证。
eTuneOneState tune_psif_update(tTune_psif_ctx *ctx, float uq, float iq,
                               float vel);

#endif
