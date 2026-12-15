#ifndef MC_TYPES_H
#define MC_TYPES_H

#include <stdbool.h>
#define ENC_MAX_AGE_US 5000U
#include <stdint.h>

#include "data_list.h"

static inline bool mc_mode_is_active(eMotorState mode) {
    return mode >= MOTOR_OPENLOOP && mode <= MOTOR_MIT_MODE;
}

typedef struct { float d, q; } tDq;
typedef struct { float alpha, beta; } tAb;

typedef struct {
    float duty[3];
    bool enabled;
} tPwm;

typedef struct {
    float current[3]; /* 服务层提供的 U、V、W 三相电流，单位 A */
    float vbus; /* V，必须为本次有效测量 */
    uint32_t angle_time_us, angle_age_us;
    bool angle_timed, angle_valid;
    float angle; /* 原始单圈机械角 rad */
    uint16_t pwm_compare[3]; /* 上一拍写入的 U、V、W 比较值 */
    uint16_t pwm_period; /* 0 表示端口未提供比较值 */
} tMcSample;

typedef struct {
    float theta, theta_e;
    float vel, vel_e;
    float pos; /* 连续机械位置 rad */
} tRotor;

typedef struct {
    float pos, vel;
    float iq, tau_ff;
    float theta_e, vel_e;
    float openloop_duty; /* d 轴占空比，以 Vmax 为基准 */
} tRef;

#endif
