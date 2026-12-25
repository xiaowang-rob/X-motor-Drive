#ifndef MC_MOTOR_H
#define MC_MOTOR_H

#include "core/mc_config.h"
#include "calibration/mc_rl.h"
#include "control/mc_motion.h"
#include "control/mc_ripple.h"
#include "control/mc_controller.h"
#include "control/mc_pwm.h"
#include "sensor/mc_sensor.h"
#include "sensor/observer/mc_sensorless.h"

enum {
    MC_SLOT_MOTION,
    MC_SLOT_MEASURE,
    MC_SLOT_CONFIG,
    MC_SLOT_POSITION,
    MC_SLOT_VELOCITY,
    MC_SLOT_FAST
};

typedef struct {
    /* 服务层负责采样与 PWM 同步，以及反馈监管。回调不可重入 motor。 */
    void (*read_sample)(tMcSample *sample);
    tPwmFrame (*prepare_pwm)(const tPwm *pwm); // outside critical section
    void (*write_pwm)(const tPwmFrame *frame); // NULL: neutral after disable
    void (*set_enable)(bool enabled);
    bool (*can_enable)(void);
} tMotorOps;

/* 应用持有实例，可直接读取反馈。跨中断读取同一拍的多个字段时使用临界区。
 * 参数通过 motor_config() 应用，以同步重建控制器和传感器状态。 */
typedef struct {
    tParameter param;             /* 当前协议参数快照 */
    tMotorTiming timing;
    tMotorOps port;
    eMotorState mode;
    tCmdCfg pending_config;
    struct {
        volatile bool active;
        volatile eCalibrationResult result;
        float elapsed, peak, acceleration, tracking_time;
        float hold_speed;
        bool schedule_kp, trial_map;
        uint8_t crawl; // 0 off, 1 harmonic, 2 full turn, 3 installed pair
        tRippleMap crawl_map, midpoints;
        uint32_t map_hash;
        uint8_t map_blocks;
        int8_t low_direction; // 0 identification, +1/-1 verification
    } sweep;
    tCmdValue pending_value;
    bool value_pending;
    tMcMotion motion;
    struct {
        tRippleMap table[2], mid[2];
        uint32_t hash[2];
        uint8_t count;
        bool enabled;
    } anticog;
    tRippleMap ripple, ripple_high;
    bool ripple_enabled;
    uint8_t ripple_slots[40]; // second bank present only for direction-specific maps
    tCtrl ctrl;
    tMcSensor sensor;
    tSensorless sl;
    tMotorRl rl;
    struct {
        float target, ramp_step;
    } enc_current;
    tPwm pwm;                     /* 提交给驱动的电压指令和同拍母线电压 */
    uint16_t medium_slot;
    float vbus;
} tMotorCtrl;

// NULL disables compensation. Only accepted while idle.
bool motor_set_ripple(tMotorCtrl *m, const tRippleMap *map);
bool motor_ripple_request(tMotorCtrl *m, const uint8_t *data, unsigned len);

/* 所有 API 以有效指针、已完成初始化、有限输入和正确端口为调用前提。
 * init 只调用一次或在 tick 完全停止、输出已关闭后调用。 */
void motor_init(tMotorCtrl *motor, const tParameter *param,
                        const tMotorTiming *timing, const tMotorOps *port);
/* IDLE 时应用参数。服务层负责配置和指令有效性。 */
bool motor_config(tMotorCtrl *motor, const tParameter *param);
/* Only after validation, with idle PWM disabled and control dispatch excluded. */
void motor_apply_idle_config(tMotorCtrl *motor, const tParameter *param);
/* IDLE 时提交配置，配置时隙完成后开始运行。 */
bool motor_cmd_cfg(tMotorCtrl *motor, const tCmdCfg *cfg);
bool motor_anticog_request(tMotorCtrl *m, const uint8_t *data, unsigned len);
float motor_anticog_step(tMotorCtrl *m, float theta, float ref);
bool motor_map_block(tMotorCtrl *m, const uint8_t *data, unsigned len);
bool motor_crawl_start(tMotorCtrl *m, float kt, float current, int speed, const uint8_t *slots, unsigned len);
bool motor_sweep_start(tMotorCtrl *motor, float kt, float current, int profile);
/* 提交当前模式的新目标值，在下一个运动时隙消费。 */
bool motor_cmd_set(tMotorCtrl *motor, const tCmdValue *cmd);
/* 服务层调用此接口立即关断 PWM。 */
void motor_stop(tMotorCtrl *motor);
void motor_zero(tMotorCtrl *motor);
bool motor_rl_precision_start(tMotorCtrl *motor, float current, tMotorRlLimits limits);
bool motor_rl_start(tMotorCtrl *motor, float current, tMotorRlLimits limits);
#ifndef XDR_SPECTRAL_RL_ONLY
// 保留三方向扫幅入口供对照验证。
bool motor_rl_sweep_start(tMotorCtrl *motor, float current, tMotorRlLimits limits);
#endif
#if XDR_RS_BENCH
bool motor_low_rs_start(tMotorCtrl *motor, unsigned axis, tMotorRlLimits limits);
bool motor_rs_bench_start(tMotorCtrl *motor, float current, tMotorRlLimits limits);
#endif
bool motor_rl_diagnostic_start(tMotorCtrl *motor, float current, tMotorRlLimits limits);
void motor_rl_poll(tMotorCtrl *motor);
void motor_rl_abort(tMotorCtrl *motor, eCalibrationResult result);
typedef struct { float kt, j, b; } tMechanicalFit;
eCalibrationResult motor_controller_tune(tMotorCtrl *motor, tParameter *settings, const tMechanicalFit *fit);
bool motor_current_tune(tParameter *param, float pwm_hz);
bool motor_rl_apply(tMotorCtrl *motor, tParameter *param);
/* 每 dt 调用一次，单一周期入口，不得并发/重入。 */
void motor_tick(tMotorCtrl *motor);
enum { LIMIT_CURRENT = 1, LIMIT_SPEED = 2, LIMIT_POSITION = 4 };
uint8_t motor_limit_flags(const tMotorCtrl *m);

#endif
