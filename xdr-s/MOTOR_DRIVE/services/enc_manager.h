#ifndef __ENC_MANAGER_H
#define __ENC_MANAGER_H

#include "enc.h"
#include "mc_motor.h"
#include "gate_drv.h"
#include "parameters.h"
#include "tune_common.h"

// 输入为展开后的 SPI 原始机械角，采样前不可应用安装零偏或方向。
/* 编码器：θe=s*p*(pos-offset)，正反向线性拟合斜率和相位。
 * pos
 * 为同一零点下连续展开的机械弧度；对齐时寻找首次超标前的占空比，扫描保持该占空比。
 */
typedef struct {
    tDutyAdapt adapt;
    uint32_t align_ticks, timeout_ticks; // 每段超时
    float delta_e, sample_step_e, travel_pos;
    uint8_t pole_pairs_expected;
    float fit_max_mse;
} tEncCal_cfg;
typedef enum {
    ENC_CAL_FIT_NONE = 0,
    ENC_CAL_FIT_DUTY,
    ENC_CAL_FIT_SAMPLES,
    ENC_CAL_FIT_RESIDUAL,
    ENC_CAL_FIT_DIRECTION,
    ENC_CAL_FIT_POLE_PAIRS,
    ENC_CAL_FIT_OFFSET,
} eEncCalFitFailure;

typedef struct {
    eTuneOneState state;
    tEncCal_cfg cfg;
    struct {
        float theta_e, duty;
    } cmd;
    uint8_t step;
    uint32_t tick_cnt, elapsed_ticks, wait_tick;
    float duty_previous;
    bool duty_locked;
    float pos_start, pos_origin, theta_e_acc, theta_e_raw;
    tLS1D ls_fwd, ls_bwd;
    struct { float mean, m2; } residual[2][2]; // sweep, negative encoder direction
    struct {
        eEncCalFitFailure failure;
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

typedef struct {
    tEncoder enc;
    bool enc_active; // 编码器激活
    eEncList active_type;
    eSpiEncList active_spi_chip;
    tEncSample raw_sample; // 已发布的 SPI 原始角，供 PWM 节拍使用
    tEncCal_ctx calibration;

    int positive_drive; //正方向
    tMotorCtrl *motor;
    tGateDrv *gate;
    tParameter *settings;
    uint32_t interval_us, clock_us;
    float rad_per_count;
    struct {
        volatile bool active, fit_pending;
        eCalibrationResult result;
        float limit, raw_prev, position;
        uint32_t last_sample_us, last_command_us;
        unsigned tick_div;
    } cal;
    float theta_r; // 转子角度
} tEncManager;


bool em_config_valid(const tParameter *p);
bool em_init(tEncManager *em, tParameter *param, tMotorCtrl *motor, tGateDrv *gate);
eCalibrationResult em_cal_start(tEncManager *em, float current, float velocity);
void em_cal_abort(tEncManager *em, eCalibrationResult result);
bool em_cal_finished(tEncManager *em, eCalibrationResult *result);
bool em_cal_apply(tEncManager *em);
void em_cal_tick(tEncManager *em);


bool em_feedback_ready(const tEncManager *em);
void em_read_sample(const tEncManager *em, tMcSample *out);
void em_loop_task(tEncManager *em);

void em_apply_calibration(tEncManager *em, const tParameter *param);

#endif
