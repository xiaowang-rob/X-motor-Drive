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
}

static void update_angle(tMcSensor *s, float raw, float dt) {
    if (!s->seeded) {
        s->angle = raw;
        s->vel = s->innovation = 0;
        s->seeded = true;
    } else {
        float delta = raw - s->angle_raw;
        if (delta < -MATH_PI)
            ++s->turns;
        else if (delta > MATH_PI)
            --s->turns;
        // Predict then correct at the encoder timestamp (300 rad/s, damped PLL).
        float prior = s->angle + s->vel * dt;
        float error = MATH_ANGLE_PI(raw - prior);
        float g = 300.0f * dt;
        float k = g * (MATH_SQRT2 + g);
        float inv = 1.0f / (1.0f + k);
        s->innovation = error;
        s->angle = MATH_ANGLE_2PI(prior + k * inv * error);
        s->vel += 300.0f * g * inv * error;
    }
    s->angle_raw = raw;
    s->rotor.pos = raw - s->zero + (float)s->turns * MATH_2PI;
    s->rotor.vel = s->vel;
    s->rotor.vel_e = s->vel * s->polepairs;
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
            if (elapsed > ENC_MAX_AGE_US)
                s->seeded = false;
            update_angle(s, sample->angle, elapsed * 1e-6f);
            s->last_time_us = sample->angle_time_us;
        }
        // Extrapolate only the transform, never feed prediction back as a measurement.
        theta = MATH_ANGLE_2PI(s->angle + s->vel * (sample->angle_age_us * 1e-6f));
    } else {
        update_angle(s, sample->angle, s->dt);
        theta = s->angle;
    }
    s->rotor.theta = theta;
    s->rotor.theta_e = MATH_ANGLE_2PI(theta * s->polepairs);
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
