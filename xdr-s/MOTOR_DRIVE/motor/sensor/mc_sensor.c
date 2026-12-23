#include "mc_sensor.h"
#include "bsp_math.h"
#include <string.h>

static inline tAb clarke(float u, float v, float w) {
    return (tAb){u, (v - w) * MATH_INSQRT3};
}

static inline tDq park(tAb current, float sin, float cos) {
    return (tDq){
        current.alpha * cos + current.beta * sin,
        current.beta * cos - current.alpha * sin
    };
}

void sensor_init(tMcSensor *s, const tParameter *p, float dt) {
    memset(s, 0, sizeof(*s));
    s->dt = dt;
    s->current_alpha = p->cfalpha;
    s->cos = 1.0f;
    s->encoder_enabled = p->rotor_enc != ENC_NONE && p->sensorless == SENSORLESS_NONE;
    s->polepairs = p->motor_polepairs;
    sensor_apply_encoder(s, p, false);
}

void sensor_apply_encoder(tMcSensor *s, const tParameter *p, bool reversed) {
    // Only commutation uses the mounting offset. Preserve mechanical zero and turns.
    s->commutation_offset = p->positive_dir ? p->theta_offset : -p->theta_offset;
    s->current_seeded = false;
    if (reversed) {
        // Mirror the unwrapped coordinate, including the wrap of a nonzero raw angle.
        s->turns = (int32_t)(-(int64_t)s->turns - (s->angle_raw != 0.0f));
        s->zero = -s->zero;
        s->angle_raw = MATH_ANGLE_2PI(-s->angle_raw);
        s->angle = s->angle_raw;
        s->rotor.pos = -s->rotor.pos;
        s->rotor.vel = s->rotor.vel_e = 0.0f;
        s->vel = s->innovation = 0.0f;
    }
}

static void update_angle(tMcSensor *s, float raw, float dt) {
    // Preserve the nearest turn across PLL resets, assuming motion below half a turn.
    if (s->seeded) {
        float delta = raw - s->angle_raw;
        if (delta < -MATH_PI)
            ++s->turns;
        else if (delta > MATH_PI)
            --s->turns;
    }
    if (!s->seeded || dt == 0.0f) {
        s->angle = raw;
        s->vel = s->innovation = 0;
        s->seeded = true;
    } else {
        // Predict and correct at the encoder timestamp.
#if (XDR_PSIF_BENCH || defined(XDR_SPEED_ACCEPTANCE)) && defined(XDR_PLL_TRIAL)
        const float omega = XDR_PLL_TRIAL;
#else
        // Keep the quieter observer for idle, direct position, torque and open-loop modes.
        const float omega = (s->speed_mode || s->flux_calibration) ? 750.f : 300.f;
#endif
        float prior = s->angle + s->vel * dt;
        float error = MATH_ANGLE_PI(raw - prior);
        float g = omega * dt;
        float k = g * (MATH_SQRT2 + g);
        float inv = 1.0f / (1.0f + k);
        s->innovation = error;
        s->angle = MATH_ANGLE_2PI(prior + k * inv * error);
        s->vel += omega * g * inv * error;
    }
    s->angle_raw = raw;
    s->rotor.pos = raw - s->zero + (float)s->turns * MATH_2PI;
    s->rotor.vel = s->vel;
    s->rotor.vel_e = s->vel * s->polepairs;
}

float sensor_electrical_angle(const tMcSensor *s, float angle, float age_s) {
    return MATH_ANGLE_2PI((angle - s->commutation_offset) * s->polepairs + s->rotor.vel_e * age_s);
}

void sensor_feedback(tMcSensor *s, const tMcSample *sample) {
    if (!s->encoder_enabled)
        return;
    float theta;
    if (sample->angle_timed) {
        if (!sample->angle_valid)
            return;
        uint32_t elapsed = sample->angle_time_us - s->last_time_us;
        if (!s->seeded || elapsed) {
            update_angle(s, sample->angle, elapsed > ENC_MAX_AGE_US ? 0.0f : elapsed * 1e-6f);
            s->last_time_us = sample->angle_time_us;
        }
        // Anchor commutation to the measurement. Keep PLL phase private to the estimator.
        theta = MATH_ANGLE_2PI(s->angle_raw + s->vel * (sample->angle_age_us * 1e-6f));
    } else {
        update_angle(s, sample->angle, s->dt);
        theta = s->angle_raw;
    }
    s->rotor.theta = theta;
    s->rotor.theta_e = sensor_electrical_angle(s, theta, 0.0f);
}

void sensor_angle(tMcSensor *s, float raw) {
    sensor_feedback(s, &(tMcSample){.angle = raw});
}

void sensor_current(tMcSensor *s, const float current[3]) {
    // Keep raw phase samples for protection, calibration and deadtime sign.
    // Filter the rotating frame so a steady iq does not acquire a false id.
    memcpy(s->is, current, sizeof(s->is));
    tDq dq = park(clarke(current[0], current[1], current[2]), s->sin, s->cos);
    float alpha = s->current_alpha;
    if (!s->current_seeded || alpha <= 0.0f || alpha >= 1.0f) {
        s->i_dq = dq;
        s->current_seeded = true;
    } else {
        s->i_dq.d += alpha * (dq.d - s->i_dq.d);
        s->i_dq.q += alpha * (dq.q - s->i_dq.q);
    }
}

void sensor_set_electrical_angle(tMcSensor *s, float angle) {
    // sensor_init seeds angle=0, sin=0, cos=1. Never quantize a changing angle.
    if (angle == s->transform_angle)
        return;
    MATH_SIN_COS(angle, &s->sin, &s->cos);
    s->transform_angle = angle;
}

void sensor_zero(tMcSensor *s) {
    s->zero = s->angle_raw;
    s->turns = 0;
    s->rotor.pos = 0.0f;
}
