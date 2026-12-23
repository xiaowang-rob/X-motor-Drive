#include "mc_motion.h"
#include "bsp_math.h"

static float position_limit(float x, const tParameter *p) {
    if (p->pos_limit_mode & POS_LIMIT_MIN)
        x = MATH_MAXF(x, p->pos_min_limit);
    if (p->pos_limit_mode & POS_LIMIT_MAX)
        x = MATH_MINF(x, p->pos_max_limit);
    return x;
}

void motion_begin(tMcMotion *s, const tCmdCfg *cfg, const tParameter *p,
                  const tRotor *r, const tMotorTiming *timing) {
    float dt = timing->dt * timing->medium_div;
    bool sweep = cfg->mode == MOTOR_SPEED_MODE && cfg->calibration_speed > 0.f;
    float limit = sweep ? cfg->calibration_speed : p->velocity_limit;
    float initial = MATH_CLAMP(r->vel, -limit, limit);
    tCmdCfg config = *cfg;
    mc_clear(s, sizeof *s);
    s->cfg = config;
    s->ref.pos = s->target_pos = r->pos;
    s->ref.vel = config.mode == MOTOR_SPEED_MODE ? initial : 0.0f;
    s->target_speed = initial;
    s->dt = dt;
    s->inv_dt = 1.0f / dt;
    s->speed_limit = limit;
    s->accel_step = p->acceleration_limit * dt;
    s->decel_step = p->deceleration_limit * dt;
    s->pwm_dt = timing->dt;
    s->phase = r->theta_e;
    if (sweep)
        s->accel_step = s->decel_step = cfg->acceleration_cap * dt;
    else if (cfg->mode == MOTOR_SPEED_MODE && cfg->acceleration_cap > 0.f &&
        (!s->accel_step || s->accel_step > cfg->acceleration_cap * dt))
        s->accel_step = cfg->acceleration_cap * dt;
}

void motion_accept(tMcMotion *s, const tCmdValue *c, const tParameter *p) {
    switch (s->cfg.mode) {
    case MOTOR_OPENLOOP:
        if (s->cfg.config.openloop_speed_control) {
            float limit = p->velocity_limit * p->motor_polepairs;
            s->ref.vel_e = MATH_CLAMP(c->value.openloop.value, -limit, limit);
            s->phase_step = s->ref.vel_e * s->pwm_dt;
        } else
            s->phase = MATH_ANGLE_2PI(c->value.openloop.value);
        s->ref.openloop_duty = MATH_CLAMP(c->value.openloop.duty, 0.0f, 1.0f);
        break;
    case MOTOR_CURRENT_MODE: {
        float iq = c->value.current;
        if (s->cfg.config.torque_control)
            iq /= mc_torque_constant(p);
        s->ref.iq = MATH_CLAMP(iq, -p->motor_rated_current, p->motor_rated_current);
        break;
    }
    case MOTOR_SPEED_MODE:
        s->target_speed = MATH_CLAMP(c->value.vel, -s->speed_limit, s->speed_limit);
        break;
    case MOTOR_POSITION_MODE:
        s->target_pos = position_limit(c->value.position.pos, p);
        if (s->accel_step == 0 && s->decel_step == 0)
            s->ref.pos = s->target_pos;
        break;
    case MOTOR_MIT_MODE:
        s->ref.pos = position_limit(c->value.mit.pos, p);
        s->ref.vel = MATH_CLAMP(c->value.mit.vel, -p->velocity_limit, p->velocity_limit);
        s->ref.tau_ff = MATH_CLAMP(c->value.mit.tau_ff, -p->mit_tmax, p->mit_tmax);
        break;
    case MOTOR_IDLE:
    case MOTOR_STARTING:
        break;
    }
}

static float ramp(tMcMotion *s, float target) {
    float speed = s->ref.vel;
    if ((speed > 0 && target < 0) || (speed < 0 && target > 0))
        target = 0;
    float step = fabsf(target) > fabsf(speed) ? s->accel_step : s->decel_step;
    float delta = target - speed;
    if (step <= 0 || fabsf(delta) <= step) {
        s->speed_residual = 0;
        return target;
    }
    float increment = copysignf(step, delta);
    if (s->cfg.mode != MOTOR_SPEED_MODE)
        return speed + increment;
    // Preserve sub-ULP increments across repeated commands at high speed.
    increment += s->speed_residual;
    float next = speed + increment;
    s->speed_residual = next == target ? 0 : increment - (next - speed);
    return next;
}

void motion_step(tMcMotion *s) {
    if (s->cfg.mode == MOTOR_SPEED_MODE) {
        s->ref.vel = ramp(s, s->target_speed);
        return;
    }
    if (s->cfg.mode != MOTOR_POSITION_MODE || (!s->accel_step && !s->decel_step))
        return;

    float distance = (s->target_pos - s->ref.pos) - s->position_residual;
    if (distance == 0) {
        s->ref.vel = 0;
        return;
    }
    float travel = fabsf(distance) * s->inv_dt;
    float limit = s->speed_limit;
    if (s->decel_step > 0 && (travel - limit) * s->decel_step < limit * limit) {
        // n discrete steps cover n*v - n*(n-1)*dv/2 before stopping.
        float n = MATH_MAXF(1, ceilf(0.5f * (MATH_SQRTF(1 + 8 * travel / s->decel_step) - 1)));
        limit = MATH_MINF(limit, travel / n + 0.5f * (n - 1) * s->decel_step);
    }
    float v = ramp(s, copysignf(limit, distance));
    // Avoid cumulative rounding drift on the braking envelope.
    if (v * distance > 0 && fabsf(v) > limit)
        v = copysignf(limit, distance);
    if (v * distance > 0 && fabsf(v) >= travel) {
        // A shortened target takes priority over continuing past the new endpoint.
        s->ref.pos = s->target_pos;
        s->position_residual = 0;
        s->ref.vel = copysignf(travel, distance);
        return;
    }
    // Retain increments smaller than one float ULP at large multi-turn positions.
    float step = v * s->dt + s->position_residual;
    float next = s->ref.pos + step;
    s->position_residual = step - (next - s->ref.pos);
    s->ref.pos = next;
    s->ref.vel = v;
}

float motion_openloop_angle(tMcMotion *s) {
    s->ref.theta_e = s->phase;
    if (s->cfg.config.openloop_speed_control)
        s->phase = MATH_ANGLE_2PI(s->phase + s->phase_step);
    return s->ref.theta_e;
}
