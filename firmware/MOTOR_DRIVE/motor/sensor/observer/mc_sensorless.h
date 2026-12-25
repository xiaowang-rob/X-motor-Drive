#pragma once
/* V18 production HFI+SMO full-speed sensorless observer. */
#include "core/mc_types.h"
#include "parameter_list.h"
#include "bsp_math.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float theta_hfi, omega_hfi;
    float theta_smo, omega_smo;
    float theta_blend, omega_blend;
    float blend_alpha;
    float pol_delta;
    uint8_t stage;       /* 0:idle 1:hfi_lock 2:polarity 3:run */
    uint8_t hfi_on;
    uint8_t smo_ok;
    uint8_t fault_code;  /* 0:ok 1:weak_hfi 2:weak_pol 3:hfi_lost 4:overlap_div 5:smo_lost */
    uint32_t tick;
    float last_ia, last_ib;
    float da_p, ba_p, ab_p, bb_p;
    float aa_f, ba_f, ab_f, bb_f;
    float hfi_int;
    uint16_t hfi_good, hfi_bad, div_bad;
    uint16_t pol_idx;
    float pol_pos_sum, pol_neg_sum, pol_axis;
    tAb last_vfund;
    tAb smo_i, smo_v, smo_err, smo_emf;
    float smo_phase, smo_speed;
    uint16_t smo_good, smo_bad;
    bool smo_primed;
} tSensorless;

static inline float sl_wrap_pi(float a) {
    while (a > MATH_PI) a -= MATH_2PI;
    while (a < -MATH_PI) a += MATH_2PI;
    return a;
}

static inline float sl_wrap_half_pi(float a) {
    while (a > 0.5f * MATH_PI) a -= MATH_PI;
    while (a < -0.5f * MATH_PI) a += MATH_PI;
    return a;
}

static inline void sl_reset(tSensorless *s) {
    *s = (tSensorless){0};
}

static inline float sl_hfi_amp(const tParameter *p, float vbus) {
    float cap = fminf(1.00f, 0.08f * vbus);
    float target = 0.80f;
    if (p->motor_rated_current < 3.0f)
        target *= p->motor_rated_current / 3.0f;
    return fminf(fmaxf(target, 0.25f), cap);
}

/* Pre-PWM (<0.2 us): supply HFI/polarity injection and previous tick's sensorless angle. */
static inline tAb sl_pre(const tSensorless *s, const tParameter *p, float vbus,
                         bool *hold_zero_fund, float *out_theta, float *out_omega_e) {
    *hold_zero_fund = (s->stage < 3u);
    tAb inj = {0.0f, 0.0f};
    float hfi_v = sl_hfi_amp(p, vbus);
    if (s->stage == 2u) {
        float pol_v = fminf(1.10f, 0.10f * vbus);
        static const int8_t pat[16] = {1,0,0,0, -1,0,0,0, -1,0,0,0, 1,0,0,0};
        float u = pol_v * (float)pat[s->pol_idx & 15u];
        float sn = 0.0f, cs = 1.0f;
        MATH_SIN_COS(s->pol_axis, &sn, &cs);
        inj.alpha = u * cs;
        inj.beta = u * sn;
        return inj;
    }
    if (s->stage == 0u || s->hfi_on) {
        uint32_t ph = s->tick & 7u;
        if (ph == 0u) inj.alpha = hfi_v;
        else if (ph == 1u) inj.alpha = -hfi_v;
        else if (ph == 4u) inj.beta = hfi_v;
        else if (ph == 5u) inj.beta = -hfi_v;
    }
    if (s->stage == 3u) {
        *out_theta = s->theta_blend;
        *out_omega_e = s->omega_blend;
    }
    return inj;
}

/* Post-PWM: runs after write_pwm() so TIM1 preload margin is untouched. */
bool sl_post(tSensorless *s, const tParameter *p, float ia, float ib);
