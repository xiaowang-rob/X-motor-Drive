#ifndef MC_TYPES_H
#define MC_TYPES_H

#include <stdbool.h>
#define ENC_MAX_AGE_US 5000U
#include <stdint.h>
#include <string.h>

// newlib-nano memset stores one byte per iteration. Keep word stores in TIM1.
// Fixed-size memcpy avoids aliasing a float or a struct through uint32_t *.
#if defined(__GNUC__) && !defined(__clang__) && defined(__arm__)
__attribute__((optimize("no-tree-loop-distribute-patterns")))
#endif
static inline void mc_clear(void *object, size_t size) {
    unsigned char *dst = object;
    const uint32_t zero = 0;
    while (size >= sizeof zero) {
        memcpy(dst, &zero, sizeof zero);
        dst += sizeof zero;
        size -= sizeof zero;
    }
    if (size) memset(dst, 0, size);
}

#include "data_list.h"

static inline bool mc_mode_is_active(eMotorState mode) {
    return mode >= MOTOR_OPENLOOP && mode <= MOTOR_MIT_MODE;
}

typedef struct { float d, q; } tDq;
typedef struct { float alpha, beta; } tAb;

typedef struct {
    tAb voltage; /* stationary frame, V */
    float vbus;
    bool enabled;
} tPwm;

typedef struct {
    uint16_t compare[3];
    uint8_t sector;
} tPwmFrame;

typedef struct {
    float current[3]; /* 服务层提供的 U、V、W 三相电流，单位 A */
    float vbus; /* V，必须为本次有效测量 */
    float driver_temp;
    float voltage_base; /* V at 100% modulation, same sample as vbus */
    uint32_t angle_time_us, angle_age_us;
    bool angle_timed, angle_valid;
    bool startup_hold; /* Keep PWM neutral, encoder live and current loop paused. */
    float angle; /* 原始单圈机械角 rad */
    uint16_t pwm_compare[3]; /* 上一拍写入的 U、V、W 比较值 */
    uint16_t pwm_period; /* 0 表示端口未提供比较值 */
#if XDR_RS_BENCH
    uint32_t adc_word, adc_sequence;
    uint8_t adc_pair, sampled_sector;
#endif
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
