#ifndef __ENC_MANAGER_H
#define __ENC_MANAGER_H

#include "enc.h"
#include "mc_motor.h"
#include "gate_drv.h"
#include "parameters.h"
#include "tune_common.h"
#include "enc_sincos_cal.h"

// 输入为展开后的 SPI 原始机械角，采样前不可应用安装零偏或方向。
/* 编码器：θe=s*p*(pos-offset)，正反向线性拟合斜率和相位。
 * pos
 * 为同一零点下连续展开的机械弧度；对齐及扫描期间由电流环跟踪用户设定的励磁电流。
 */
typedef struct {
    uint32_t align_ticks, timeout_ticks; // 每段超时
    float delta_e, sample_step_e, travel_pos;
    uint8_t pole_pairs_expected;
    bool multiple_periods;
    float fit_max_mse;
} tEncCal_cfg;
typedef enum {
    ENC_CAL_FIT_NONE = 0,
    ENC_CAL_FIT_SAMPLES = 2,
    ENC_CAL_FIT_RESIDUAL,
    ENC_CAL_FIT_DIRECTION,
    ENC_CAL_FIT_POLE_PAIRS,
    ENC_CAL_FIT_OFFSET,
} eEncCalFitFailure;

typedef struct {
    eTuneOneState state;
    tEncCal_cfg cfg;
    struct {
        float theta_e;
    } cmd;
    uint8_t step;
    uint32_t tick_cnt, elapsed_ticks;
    float pos_start, pos_origin, theta_e_acc, theta_e_raw;
    tLS1D ls_fwd, ls_bwd;
    struct { float mean, m2; } residual[2][2]; // sweep, negative encoder direction
    struct {
        eEncCalFitFailure failure;
        uint8_t fitted_ratio; // Electrical turns per measured turn, zero if inconclusive.
        float slope_fwd, slope_bwd;
        float mse_fwd, mse_bwd;
        float offset_delta_e;
    } fit;
    struct {
        uint8_t pole_pairs; // 电机极对数
        bool direction;     // true: 编码器正方向与电角正方向相同
        float theta_offset; // 机械零点偏移 rad，等价周期为 2π/p
    } out;
} tEncCal_ctx;
eTuneOneState enc_cal_finish(tEncCal_ctx *ctx);
void enc_cal_accum(tEncCal_ctx *ctx, bool reverse, float x, float y);
void enc_cal_init(tEncCal_ctx *ctx, tEncCal_cfg cfg);
eTuneOneState enc_cal_update(tEncCal_ctx *ctx, float pos, float id);

// Fit the ellipse before passing unwrapped signal angles to the shared sweep.
typedef struct {
    tEncCal_ctx sweep;
    tScCal *shape;
    tSinCosEncCfg fit;
    float previous, position;
    float last_delta, noise_sum;
    uint16_t noise_count;
    uint32_t ticks, collect_limit, total_limit;
    uint32_t shape_start, turn_ticks;
    uint16_t anchor_a, anchor_b;
    float travel_since_anchor;
    bool tracking, released;
} tScSweep;
void em_sc_begin(tScSweep *s, tScCal *workspace, uint8_t poles);
eTuneOneState em_sc_step(tScSweep *s, uint16_t a, uint16_t b, float id,
                         bool startup, bool healthy);
eTuneOneState em_sc_finish(tScSweep *s, bool outputs_off);

static inline bool em_enc_is_spi(uint8_t enc) {
    return enc == ENC_MT6816 || enc == ENC_MT6835 || enc == ENC_AS5047;
}

typedef struct {
    tEncoder enc;
    bool enc_active; // 编码器激活
    eEncList active_type;
    tEncSample raw_sample; // 已发布的 SPI 原始角，供 PWM 节拍使用
    tEncCal_ctx calibration;

    int positive_drive; //正方向
    tMotorCtrl *motor;
    tGateDrv *gate;
    tParameter *settings;
    uint32_t interval_us, clock_us;
    float rad_per_count;
    float sc_phase;
    float sc_delta;
    uint32_t sc_dt_us;
    uint8_t sc_sector, sc_cycles;
    bool sc_calibrated;
    volatile bool sc_fast; // ADC2 consumer is the valley ISR until calibration starts.
    const char *sc_reject;
    uint16_t sc_a, sc_b;
    struct {
        volatile bool active, fit_pending;
        uint8_t fitted_ratio;
        eCalibrationResult result;
        float raw_prev, position;
        uint32_t last_sample_us, last_command_us;
        unsigned tick_div;
        /* Stationary HFI+polarity sensorless calibration (0:off 1:sl_only 2:enc_then_sl) */
        uint8_t sl_mode;
        bool sl_running, sl_ok, enc_done;
        uint8_t sl_cand;
        uint16_t sl_ticks;
        float sl_saved_hfi_v, sl_saved_pol_v;
        float sl_hfi_v, sl_pol_v, sl_thresh;
    } cal;
    float theta_r; // 转子角度
} tEncManager;

// The valley ISR owns calibrated feedback. Preview and sweep stay at 1 kHz.
static inline bool em_sc_tracking(const tEncManager *em) {
    return em->sc_calibrated && !em->cal.active && !em->cal.fit_pending;
}


typedef struct {
    float sin_raw, cos_raw, sin_norm, cos_norm, angle;
} tScObservation;
extern tScObservation sc_observation;
void em_sincos_observe(uint16_t pa6, uint16_t pa7);
void em_sincos_sample(tEncManager *em, uint16_t pa6, uint16_t pa7, uint32_t ts_us);
#if XDR_SINCOS_CAPTURE == 3
void em_sc_replay(void);
#endif
bool em_config_valid(const tParameter *p);
bool em_init(tEncManager *em, tParameter *param, tMotorCtrl *motor, tGateDrv *gate);
eCalibrationResult em_cal_start(tEncManager *em, float current);
void em_cal_abort(tEncManager *em, eCalibrationResult result);
bool em_cal_finished(tEncManager *em, eCalibrationResult *result);
bool em_cal_apply(tEncManager *em);
void em_cal_tick(tEncManager *em);


const char *em_feedback_error(const tEncManager *em);
static inline bool em_feedback_ready(const tEncManager *em) { return !em_feedback_error(em); }
void em_read_sample(const tEncManager *em, tMcSample *out);
void em_loop_task(tEncManager *em);

void em_apply_calibration(tEncManager *em, const tParameter *param);

#endif
