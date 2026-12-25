#ifndef MC_RL_H
#define MC_RL_H

#include "tune_alg.h"
#include "cmd_list.h"
#include "xmotor_calib.h"
#include "mc_phase_fit.h"

typedef enum {
    MOTOR_RL_IDLE,
    MOTOR_RL_RUNNING,
    MOTOR_RL_DONE,
    MOTOR_RL_FAILED,
} eMotorRlState;

typedef struct {
    float min_voltage;
    float max_voltage;
    float max_current;
} tMotorRlLimits;

typedef struct {
    volatile eMotorRlState state;
    eCalibrationResult result;
    tMotorRlLimits limits;
    tTune_rl_ctx rl_ctx;
    float rl_vbus;
    bool diagnostic;
    volatile bool solve_pending; // ISR freezes the completed measurement until main publishes the result
    bool apply_allowed;
    bool staircase;
    float rs_hold_bus;
#if XDR_RS_BENCH
    bool rs_only;
    uint8_t low_axis; // 1..6: +U, -U, +V, -V, +W, -W
    float low_command;
#endif
    uint32_t r_tail_ticks, l_tail_ticks;
    float sample_sin, sample_cos; // Reference applied during the completed ADC frame
    float diagnostic_limit;
    float diagnostic_gain, diagnostic_peak;
    bool diagnostic_gain_locked;
    xmc_phase_t diagnostic_overcurrent_phase;
    xmc_cfg_t spectral_cfg;
    xmc_t spectral;
    tPrecisionRl precision;
    bool hfi_probe, hfi_noenc;
    uint16_t hfi_ticks, hfi_cnt;
    float hfi_last_ia, hfi_last_ib;
    float hfi_da, hfi_ba, hfi_ab, hfi_bb;
    float hfi_aa_s, hfi_ba_s, hfi_ab_s, hfi_bb_s;
} tMotorRl;

typedef struct { float target, u, i, ripple, drift; } tRsPoint;
typedef struct {
    uint32_t count;
    float limit, peak;
    tRsPoint points[14];
} tRsTrace;
extern volatile tRsTrace rs_trace;
#if XDR_RS_BENCH
typedef struct {
    uint32_t sequence, adc;
    float current[3], vbus, angle;
    uint32_t age_us; // UINT32_MAX for invalid encoder feedback
    uint16_t compare[3];
    uint8_t pair, sector;
} tRsFrame;
typedef struct {
    uint32_t step, count, period;
    tRsFrame frames[800];
} tRsWindow;
extern volatile tRsWindow rs_windows[2];
#endif
typedef struct {
    uint32_t first, last; // 1-based, inclusive. Zero means no accepted window.
    float ohm, rms_v, direction, spread;
} tRsFit;
extern volatile tRsFit rs_fit;
bool rs_bench_fit(void);
bool rs_common_fit(const tRsTrace trace[3], tPrecisionRl *p);

#endif
