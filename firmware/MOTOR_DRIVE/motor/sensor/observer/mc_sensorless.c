#include "sensor/observer/mc_sensorless.h"

/* Fast branch-light atan2f (~25 cycles, <0.25 deg max error) for 20 kHz ISR budget. */
static float sl_atan2(float y, float x) {
    float ay = fabsf(y) + 1e-12f;
    float r, ang;
    if (x >= 0.0f) {
        r = (x - ay) / (x + ay);
        ang = 0.78539816f - 0.78539816f * r + (0.1963f * r * r - 0.1963f) * r;
    } else {
        r = (x + ay) / (ay - x);
        ang = 2.35619449f - 0.78539816f * r + (0.1963f * r * r - 0.1963f) * r;
    }
    return y < 0.0f ? -ang : ang;
}

static float sl_smo_inject(float di, float v, float ldt, float r, float gain, float *err) {
    float res = v - ldt * di + (ldt - 0.5f * r) * (*err);
    float z = MATH_CLAMP(0.9f * res, -gain, gain);
    *err = (res - z) / (ldt + 0.5f * r);
    return z;
}

bool sl_post(tSensorless *s, const tParameter *p, float ia, float ib) {
    if (s->stage == 0u) {
        s->stage = 1u;
        s->tick = 0u;
        s->hfi_on = 1u;
        s->last_ia = ia;
        s->last_ib = ib;
        return false;
    }

    uint32_t t = s->tick++;
    float di_a = ia - s->last_ia;
    float di_b = ib - s->last_ib;
    s->last_ia = ia;
    s->last_ib = ib;

    float rs = p->motor_rs;
    float lq = p->motor_lq;
    float psif = p->motor_psif;
    float pp = (float)p->motor_polepairs;
    float blend_ratio = (p->sl_blend_ratio >= 1.1f && p->sl_blend_ratio <= 4.0f) ? p->sl_blend_ratio : 1.75f;
    float hfi_bw = (p->sl_hfi_bw >= 0.2f && p->sl_hfi_bw <= 3.0f) ? p->sl_hfi_bw : 1.0f;
    float smo_gain_scale = (p->sl_smo_gain >= 0.2f && p->sl_smo_gain <= 3.0f) ? p->sl_smo_gain : 1.0f;
    float w_lo = (p->hfi_smo_threshold > 1.0f) ? (p->hfi_smo_threshold * pp) : 280.0f;
    float w_hi = w_lo * blend_ratio;
    float w_span = fmaxf(w_hi - w_lo, 50.0f);

    /* 1. Standalone 20 kHz SMO */
    tAb cur = {ia, ib};
    tAb vf = s->last_vfund;
    if (!s->smo_primed) {
        s->smo_primed = true;
        s->smo_i = cur;
        s->smo_v = vf;
    } else if (psif > 1e-6f && !s->cal_force) {
        float ldt = lq * 20000.0f;
        float w_est = fabsf(s->smo_speed);
        float gain = fmaxf(2400.0f, 1.5f * w_est) * psif * smo_gain_scale;
        float xa = sl_smo_inject(cur.alpha - s->smo_i.alpha, 0.5f * (vf.alpha + s->smo_v.alpha),
                                 ldt, rs, gain, &s->smo_err.alpha);
        float xb = sl_smo_inject(cur.beta - s->smo_i.beta, 0.5f * (vf.beta + s->smo_v.beta),
                                 ldt, rs, gain, &s->smo_err.beta);
        s->smo_i = cur;
        s->smo_v = vf;
        float wc = MATH_CLAMP(1.25f * w_est, 1000.0f, 6000.0f);
        float lpf_a = (wc * 0.00005f) / (1.0f + wc * 0.00005f);
        s->smo_emf.alpha += lpf_a * (xa - s->smo_emf.alpha);
        s->smo_emf.beta += lpf_a * (xb - s->smo_emf.beta);
        float amp2 = s->smo_emf.alpha * s->smo_emf.alpha + s->smo_emf.beta * s->smo_emf.beta;
        float min_amp = 45.0f * psif;
        if (amp2 < min_amp * min_amp || !isfinite(amp2)) {
            s->smo_good = 0u;
            s->smo_bad = 40u;
            s->smo_speed = 0.0f;
        } else {
            float err = sl_wrap_pi(sl_atan2(s->smo_emf.beta, s->smo_emf.alpha) - s->smo_phase);
            s->smo_speed = MATH_CLAMP(s->smo_speed + 8.0f * err, -6500.0f, 6500.0f);
            float now = sl_wrap_pi(s->smo_phase + 0.04f * err);
            s->smo_phase = sl_wrap_pi(now + 0.00005f * s->smo_speed);
            float w = fabsf(s->smo_speed);
            float tw = s->smo_speed / wc + 0.000025f * s->smo_speed;
            float ratio2 = amp2 * (1.0f + tw * tw) / (psif * psif);
            float err_lim = s->smo_ok ? 0.35f : 0.15f;
            float r_lo = s->smo_ok ? 0.36f : 0.5625f;
            float r_hi = s->smo_ok ? 2.25f : 1.69f;
            if (w >= 140.0f && w <= 6000.0f && fabsf(err) < err_lim &&
                ratio2 > r_lo * w * w && ratio2 < r_hi * w * w) {
                if (s->smo_good < 400u) ++s->smo_good;
                s->smo_bad = 0u;
            } else if (s->smo_ok) {
                if (++s->smo_bad >= 40u)
                    s->smo_good = 0u;
            } else {
                s->smo_good = 0u;
            }
            if (s->smo_good >= 400u) {
                float lag = tw / (1.0f + 0.28f * tw * tw);
                s->theta_smo = sl_wrap_pi(now + lag - copysignf(0.5f * MATH_PI, s->smo_speed));
                s->omega_smo = s->smo_speed;
            }
        }
    }
    bool prev_smo_ok = s->smo_ok != 0u;
    s->smo_ok = (s->smo_good >= 400u) ? 1u : 0u;

    /* 2. Blend alpha & HFI hysteresis */
    float w_abs = s->smo_ok ? fabsf(s->omega_smo) : fabsf(s->omega_hfi);
    float alpha = 0.0f;
    if (s->smo_ok && w_abs > w_lo) {
        alpha = (w_abs - w_lo) / w_span;
        if (alpha > 1.0f) alpha = 1.0f;
    }
    if (s->stage == 3u && prev_smo_ok && !s->smo_ok && !s->hfi_on) {
        /* Sudden stall in SMO zone: re-catch rotor via HFI+polarity instead of dropping motor. */
        s->stage = 1u;
        s->tick = 0u;
        s->hfi_on = 1u;
        s->hfi_good = 0u;
        s->hfi_bad = 0u;
        s->div_bad = 0u;
        s->blend_alpha = 0.0f;
        s->obs_stage = 1.0f;
        return false;
    }
    s->blend_alpha = alpha;

    bool need_hfi = (s->stage < 3u) || (!s->smo_ok) || (w_abs < w_hi + 20.0f) || (s->hfi_on && w_abs < w_hi + 50.0f);
    if (need_hfi && !s->hfi_on && s->smo_ok) {
        s->theta_hfi = s->theta_smo;
        s->omega_hfi = s->omega_smo;
        s->hfi_int = s->omega_smo;
        s->hfi_bad = 0u;
    }
    s->hfi_on = need_hfi ? 1u : 0u;

    /* 3. Polarity identification stage (128 ticks = 6.4 ms) */
    if (s->stage == 2u) {
        uint16_t pi = s->pol_idx++;
        if (pi >= 18u) {
            uint32_t prev = (pi - 2u) & 15u;
            float di_proj = di_a * s->pol_cos + di_b * s->pol_sin;
            if (prev == 0u || prev == 12u) s->pol_pos_sum += di_proj;
            else if (prev == 4u || prev == 8u) s->pol_neg_sum += -di_proj;
        }
        if (s->pol_idx >= 128u) {
            s->pol_delta = (s->pol_pos_sum - s->pol_neg_sum) * (1.0f / 14.0f);
            if (!isfinite(s->pol_delta) || fabsf(s->pol_delta) < 0.03f) {
                s->fault_code = 2u;
                s->obs_fault = 2.0f;
                return true;
            }
            s->theta_hfi = sl_wrap_pi(s->pol_axis + (s->pol_delta >= 0.0f ? 0.0f : MATH_PI));
            s->theta_blend = s->theta_hfi;
            s->omega_hfi = 0.0f;
            s->omega_blend = 0.0f;
            s->hfi_int = 0.0f;
            s->stage = 3u;
            s->obs_stage = 3.0f;
        }
        s->obs_stage = (float)s->stage;
        return false;
    }

    /* 4. 8-step zero-gap HFI demodulation at d=2 ticks */
    if (s->hfi_on) {
        if (t >= 16u) {
            uint32_t pd = (t - 2u) & 7u;
            if (pd == 0u) { s->da_p = di_a; s->ba_p = di_b; }
            else if (pd == 1u) {
                s->aa_f = 0.5f * (s->da_p - di_a);
                s->ba_f = 0.5f * (s->ba_p - di_b);
            } else if (pd == 4u) { s->ab_p = di_a; s->bb_p = di_b; }
            else if (pd == 5u) {
                s->ab_f = 0.5f * (s->ab_p - di_a);
                s->bb_f = 0.5f * (s->bb_p - di_b);
                float dc = s->aa_f - s->bb_f;
                float ds = s->ba_f + s->ab_f;
                float tr = s->aa_f + s->bb_f;
                if (tr > 0.4f && (dc * dc + ds * ds) > 0.0064f * tr * tr) {
                    float ax = 0.5f * sl_atan2(ds, dc);
                    ++s->hfi_good;
                    s->hfi_bad = 0u;
                    if (s->stage == 1u && t < 40u) {
                        s->theta_hfi = ax;
                    } else {
                        float e = sl_wrap_half_pi(ax - s->theta_hfi);
                        s->hfi_int = MATH_CLAMP(s->hfi_int + 9.0f * hfi_bw * hfi_bw * e, -700.0f, 700.0f);
                        s->omega_hfi = s->hfi_int + 210.0f * hfi_bw * e;
                        s->theta_hfi = sl_wrap_pi(s->theta_hfi + 0.0004f * s->omega_hfi);
                    }
                } else {
                    if (++s->hfi_bad >= 60u && s->stage == 3u && alpha < 0.8f) {
                        s->fault_code = 3u;
                        s->obs_fault = 3.0f;
                        return true;
                    }
                }
            }
        }
        if (s->stage == 1u && t >= 160u) {
            if (s->hfi_good < 10u) {
                s->fault_code = 1u;
                s->obs_fault = 1.0f;
                return true;
            }
            s->pol_axis = s->theta_hfi;
            MATH_SIN_COS(s->pol_axis, &s->pol_sin, &s->pol_cos);
            s->pol_idx = 0u;
            s->pol_pos_sum = 0.0f;
            s->pol_neg_sum = 0.0f;
            s->stage = 2u;
            s->obs_stage = 2.0f;
            return false;
        }
    } else if (s->smo_ok) {
        s->theta_hfi = s->theta_smo;
        s->omega_hfi = s->omega_smo;
    }

    /* 5. Shortest-arc fusion & overlap consistency guard */
    if (alpha <= 0.0f) {
        s->theta_blend = s->theta_hfi;
        s->omega_blend = s->omega_hfi;
        s->div_bad = 0u;
    } else if (alpha >= 1.0f) {
        s->theta_blend = s->theta_smo;
        s->omega_blend = s->omega_smo;
        s->div_bad = 0u;
    } else {
        float diff = sl_wrap_pi(s->theta_smo - s->theta_hfi);
        if (fabsf(diff) > 0.7854f) {
            if (++s->div_bad >= 50u) {
                if (s->hfi_bad == 0u) {
                    /* HFI healthy while SMO diverged (e.g. sudden stall in blend zone): drop SMO and hold HFI. */
                    s->smo_good = 0u;
                    s->smo_ok = 0u;
                    s->div_bad = 0u;
                    s->blend_alpha = 0.0f;
                    s->theta_blend = s->theta_hfi;
                    s->omega_blend = s->omega_hfi;
                    s->obs_omega_mech = pp > 0.0f ? (s->omega_blend / pp) : 0.0f;
                    s->obs_stage = (float)s->stage;
                    s->obs_fault = (float)s->fault_code;
                    return false;
                }
                s->fault_code = 4u;
                s->obs_fault = 4.0f;
                return true;
            }
        } else {
            s->div_bad = 0u;
        }
        s->theta_blend = sl_wrap_pi(s->theta_hfi + alpha * diff);
        s->omega_blend = s->omega_hfi + alpha * (s->omega_smo - s->omega_hfi);
    }
    s->obs_omega_mech = pp > 0.0f ? (s->omega_blend / pp) : 0.0f;
    s->obs_stage = (float)s->stage;
    s->obs_fault = (float)s->fault_code;
    return false;
}
