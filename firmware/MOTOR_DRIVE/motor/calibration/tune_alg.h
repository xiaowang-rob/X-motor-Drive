#ifndef TUNE_ALG_H
#define TUNE_ALG_H

#include "tune_common.h"
#include "bsp_math.h"

typedef struct {
    float current_limit, duty_max, dt, search_duty_step;
    uint32_t window_ticks, rs_align_ticks, ls_align_ticks, transition_ticks, timeout_ticks;
    float rs_min, rs_max, rs_phase_diff_thr_coef;
    float omega_h, omega_dt;
    uint16_t n_per_cycle;
    uint8_t avg_cycles;
    float ls_min, ls_max;
} tTune_rl_cfg;
#define RL_RS_SWEEP_WINDOWS 12U
#define RL_RS_HOLD_WINDOWS 2U

typedef struct {
    float current, current_rate, voltage;
    bool ramp;
} tRlRsWindow;

typedef struct {
    eTuneOneState state;
    tTune_rl_cfg cfg;
    struct {
        float duty, theta_e;
    } cmd;
    uint8_t step, angle_idx, uidx, sweep_good_windows;
    uint32_t tick_cnt, window_count, peak_hold_ticks;
    float duty_peak, inductance_duty, peak_hold_sum;
    float filtered_i, filtered_q, filtered_u, filter_alpha;
    float window_start_i, sum_i, sum_u, sum_q_sq;
    float min_i, max_i, voltage_step;
    tLS3D rs_fit;
    tRlRsWindow rs_windows[2U * RL_RS_SWEEP_WINDOWS + 3U * RL_RS_HOLD_WINDOWS];
    uint8_t rise_window_end, rise_good_windows, rs_rejected_windows[3];
    float rs_meas[3], rs_fit_rmse[3], rs_fit_limit[3], rs_peak_q_rms[3];
    float sum_re, sum_im, sum_ure, sum_uim, amp_sum, uamp_sum;
    uint16_t dft_cnt, cycle_cnt;
    struct {
        float rs, ldq[2];
    } out;
} tTune_rl_ctx;
void tune_rl_init(tTune_rl_ctx *ctx, tTune_rl_cfg cfg);
/* id/iq、ud/uq 均对应上一拍 cmd.theta_e；ud/uq 是实际限幅后电压 V。
 * 先采集再 update 再施加新 cmd；函数内部将两组 dq 反馈转回固定 αβ。
 * ud/uq 由上一拍 PWM 和母线电压重构，voltage_step 为一计数对应电压；未知传 0。
 */
eTuneOneState tune_rl_update(tTune_rl_ctx *ctx, float id, float iq, float ud,
                             float uq, float voltage_step);

#endif
