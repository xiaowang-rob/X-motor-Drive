#ifndef MC_MECHANICAL_H
#define MC_MECHANICAL_H

#include "tune_common.h"

/* J/B：Te=J*dω/dt+B*ω+TL，正负电流两段激励后带截距回归。
 * Te=1.5*p*ψf*iq；正向运动段内假设 TL 恒定、id≈0。
 */
typedef struct {
    float psi_f;
    uint8_t pole_pairs;
    float iq_high, vel_max, vel_settle, alpha_lpf;
    uint32_t skip_ticks, min_samples, timeout_ticks; // 每段总超时
} tTune_JB_cfg;
typedef struct {
    eTuneOneState state;
    tTune_JB_cfg cfg;
    uint8_t step;
    struct {
        float iq;
    } cmd;
    uint32_t tick_cnt, samples_accel, samples_decel;
    float vel_prev, alpha_filt, vel_filt, torque_filt;
    tLS3D ls;
    struct {
        float j, b, tl;
    } out;
} tTune_JB_ctx;
void tune_jb_init(tTune_JB_ctx *ctx, tTune_JB_cfg cfg);
// vel 与 iq 转矩正方向一致，ts>0，机械角速度单位 rad/s。
eTuneOneState tune_jb_update(tTune_JB_ctx *ctx, float vel, float iq, float ts);

#endif
