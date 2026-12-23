#pragma once
#include "core/mc_types.h"
#include "bsp_math.h"

// 100% open-loop command, before sampling headroom.
static inline float gd_voltage_base(float bus) {
    return bus * MATH_INSQRT3;
}

static inline float gd_command_duty(const tPwm *out) {
    if (!out->enabled || !(out->vbus > 0.0f))
        return 0.0f;
    return MATH_HYPOT(out->voltage.alpha, out->voltage.beta) / gd_voltage_base(out->vbus);
}

static inline void inv_clarke(tAb modulation, float *u, float *v, float *w) {
    *u = modulation.alpha;
    float half_alpha = -0.5f * *u;
    float half_beta = MATH_SQRT3_2 * modulation.beta;
    *v = half_alpha + half_beta;
    *w = half_alpha - half_beta;
}

// Centered SVPWM. Use the same bus sample as the controller.
static inline bool gd_modulate(tAb voltage, float bus, float phases[3]) {
    if (!(bus > 0.0f) || !isfinite(bus) || !isfinite(voltage.alpha) || !isfinite(voltage.beta))
        return false;
    const float inv = 1.0f / bus;
    tAb modulation = {voltage.alpha * inv, voltage.beta * inv};
    float u, v, w;
    inv_clarke(modulation, &u, &v, &w);
    float high = MATH_MAXF(u, MATH_MAXF(v, w));
    float low = MATH_MINF(u, MATH_MINF(v, w));
    float center = 0.5f - 0.5f * (high + low);

    phases[0] = MATH_CLAMP(u + center, 0.0f, 1.0f);
    phases[1] = MATH_CLAMP(v + center, 0.0f, 1.0f);
    phases[2] = MATH_CLAMP(w + center, 0.0f, 1.0f);
    return true;
}
