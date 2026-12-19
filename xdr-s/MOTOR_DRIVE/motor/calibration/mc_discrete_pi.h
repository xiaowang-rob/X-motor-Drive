#ifndef MC_DISCRETE_PI_H
#define MC_DISCRETE_PI_H

#include <math.h>

// Offline candidate. The PI uses the previous integral, so its zero is
// 1 - Ki*Ts/Kp. Match that zero to exp(-R*Ts/L), keeping Ki unchanged.
// The RL zero cancellation does not cancel the ADC delay or the PWM hold.
static inline float mc_discrete_kp(float ki, float r, float l, float hz) {
    const float pole_delta = -expm1f(-(r / l) / hz);
    if (!(pole_delta > 0.f) || !isfinite(pole_delta))
        return NAN;
    return (ki / hz) / pole_delta;
}

#endif
