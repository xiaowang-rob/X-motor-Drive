#ifndef MC_CONFIG_H
#define MC_CONFIG_H

#include "parameter_list.h"
#include "mc_types.h"

// Wire field 0x09 retains its historical name and torque-per-peak-amp value.
static inline float mc_torque_constant(const tParameter *p) {
    return p->motor_ke;
}

enum { MC_MEDIUM_MIN_DIV = 5, MC_PVC_DIV = 5 };

/* TODO(parameter): 控制周期/分频缺少协议字段，暂由初始化时提供。 */
typedef struct {
    float dt;
    float modulation_limit;
    uint16_t medium_div; /* PWM 周期数，至少容纳 5 个中频时隙 */
} tMotorTiming;

tMotorTiming mc_timing_default(float dt);
static inline void mc_clear_ripple(tParameter *p) {
    p->ripple_order1 = p->ripple_order2 = 0;
    p->ripple_cos1 = p->ripple_sin1 = p->ripple_cos2 = p->ripple_sin2 = 0;
    p->ripple_enable = false;
}

bool mc_ripple_valid(const tParameter *p);
bool mc_config_valid(const tParameter *param, const tMotorTiming *timing);

#endif
