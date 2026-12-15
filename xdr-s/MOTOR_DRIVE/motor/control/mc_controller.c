#include "mc_controller.h"
#include "bsp_math.h"

void ctrl_configure(tCtrl *c, const tParameter *p, const tMotorTiming *t,
                    const tCmdCfg *cfg) {
    *c = (tCtrl){.mode = cfg->mode, .imax = p->motor_rated_current,
                 .q_limit = p->motor_rated_current, .velocity_limit = p->velocity_limit};
    c->medium_dt = t->dt * t->medium_div;
    if (cfg->mode == MOTOR_OPENLOOP)
        return;

    c->modulation_limit = t->modulation_limit;
    c->id = (tPI){.kp = p->dclkp, .ki_dt = p->dclki * t->dt};
    c->iq = (tPI){.kp = p->qclkp, .ki_dt = p->qclki * t->dt};
    if (p->current_feedforward != CURRENT_FF_OFF) {
        c->ld = p->motor_ld;
        c->lq = p->motor_lq;
        if (p->current_feedforward == CURRENT_FF_FLUX)
            c->flux = p->motor_psif;
    }

    switch (cfg->mode) {
    case MOTOR_POSITION_MODE: {
        c->cascade_position = p->pos_pidmode == POS_PID_PVC;
        float dt = c->cascade_position ? c->medium_dt * MC_PVC_DIV : c->medium_dt;
        float limit = c->cascade_position ? c->velocity_limit : c->imax;
        pid_init(&c->pos, p->plkp, p->plki, p->plkd, p->plalpha, dt, -limit, limit);
        if (c->cascade_position)
            pi_init(&c->vel, p->vlkp, p->vlki, c->medium_dt, -c->imax, c->imax);
        break;
    }
    case MOTOR_SPEED_MODE:
        pi_init(&c->vel, p->vlkp, p->vlki, c->medium_dt, -c->imax, c->imax);
        c->fw_enable = cfg->config.fw_enable;
        if (c->fw_enable) {
            c->fw_duty_threshold = p->fw_duty_threshold;
            float fw_current_max = c->imax * p->fw_current_ratio;
            pi_init(&c->fw, p->fwlkp, p->fwlki, c->medium_dt, -fw_current_max, 0.0f);
        }
        break;
    case MOTOR_MIT_MODE:
        c->inv_kt = 1.0f / p->motor_ke;
        c->mit = (tMIT){
            .kp = MATH_CLAMP(cfg->config.mit.kp, 0.0f, p->mit_kpmax),
            .kd = MATH_CLAMP(cfg->config.mit.kd, 0.0f, p->mit_kdmax),
            .tmax = MATH_MINF(p->mit_tmax, c->imax * p->motor_ke)
        };
        break;
    default:
        break;
    }
}

void ctrl_measure(tCtrl *c, tDq current) {
    c->current_fb = MATH_SQRTF(MATH_NORM2(current.d, current.q));
    if (c->fw_enable)
        c->duty_output = MATH_HYPOT(c->duty.d, c->duty.q) / c->modulation_limit;
}

void ctrl_position_step(tCtrl *c, const tRef *ref, const tRotor *rotor) {
    if (c->mode == MOTOR_MIT_MODE) {
        float torque = mit_update(&c->mit, ref->pos, rotor->pos, ref->vel, rotor->vel, ref->tau_ff);
        c->qref = MATH_CLAMP(torque * c->inv_kt, -c->imax, c->imax);
    } else if (c->mode == MOTOR_POSITION_MODE) {
        if (c->cascade_position && c->pvc_remaining) {
            --c->pvc_remaining;
            return;
        }
        float error = ref->pos - rotor->pos;
        bool hold = (c->saturated && c->voltage.q * error > 0) ||
                    (c->cascade_position && fabsf(c->qref) >= c->q_limit && c->qref * error > 0);
        float output = pid_limited(&c->pos, ref->pos, rotor->pos, hold,
                                   c->cascade_position ? ref->vel : 0.0f);
        if (c->cascade_position) {
            c->vref = output;
            c->pvc_remaining = MC_PVC_DIV - 1u;
        } else {
            c->qref = output;
        }
    }
}

void ctrl_velocity_step(tCtrl *c, const tRef *ref, const tRotor *rotor) {
    if (c->mode != MOTOR_SPEED_MODE && !(c->mode == MOTOR_POSITION_MODE && c->cascade_position))
        return;

    if (c->mode == MOTOR_SPEED_MODE)
        c->vref = ref->vel;
    if (c->fw_enable) {
        float id = pi_update(&c->fw, c->fw_duty_threshold, c->duty_output);
        c->iref.d = id;
        c->q_limit = MATH_SQRTF(MATH_MAXF(0.0f, (c->imax - id) * (c->imax + id)));
        c->vel.minimum = -c->q_limit;
        c->vel.maximum = c->q_limit;
        c->vel.integral = MATH_CLAMP(c->vel.integral, -c->q_limit, c->q_limit);
    }
    bool hold = c->saturated && c->voltage.q * (c->vref - rotor->vel) > 0;
    c->qref = pi_limited(&c->vel, c->vref, rotor->vel, hold);
}

// The integrator is in volts. Feed back only the vector clipping error.
static inline void integrate_axis(tPI *pi, float error, float clipped, float limit) {
    if (pi->ki_dt > 0.0f)
        pi->integral = MATH_CLAMP(pi->integral + pi->ki_dt * error + 0.25f * clipped,
                                  -limit, limit);
}

tDq ctrl_step(tCtrl *c, const tRef *ref, tDq current, float vbus, float omega_e) {
    if (c->mode == MOTOR_OPENLOOP) {
        c->duty = (tDq){ref->openloop_duty, 0.0f};
        return c->duty;
    }

    float iq = c->mode == MOTOR_CURRENT_MODE ? ref->iq : c->qref;
    c->iref.q = MATH_CLAMP(iq, -c->q_limit, c->q_limit);
    if (!(vbus > 0.0f) || !isfinite(vbus)) {
        c->id.integral = c->iq.integral = 0;
        c->saturated = false;
        c->voltage = c->duty = (tDq){0};
        return c->duty;
    }
    const float base = vbus * MATH_INSQRT3;
    const float limit = base * c->modulation_limit;
    const float ed = c->iref.d - current.d, eq = c->iref.q - current.q;
    tDq u = {
        c->id.kp * ed + c->id.integral + base * (c->voltage_compensation_duty.d + c->hfi_duty_d),
        c->iq.kp * eq + c->iq.integral + base * c->voltage_compensation_duty.q
    };
    if (c->ld > 0.0f) {
        u.d -= omega_e * c->lq * current.q;
        u.q += omega_e * (c->ld * current.d + c->flux);
    }
    const float norm2 = MATH_NORM2(u.d, u.q);
    c->saturated = norm2 > limit * limit;
    const float scale = c->saturated ? limit / MATH_SQRTF(norm2) : 1.0f;
    c->voltage = (tDq){u.d * scale, u.q * scale};
    integrate_axis(&c->id, ed, c->voltage.d - u.d, limit);
    integrate_axis(&c->iq, eq, c->voltage.q - u.q, limit);
    const float inv = 1.0f / base;
    c->duty = (tDq){c->voltage.d * inv, c->voltage.q * inv};
    return c->duty;
}
