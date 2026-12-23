#include "mc_controller.h"
#include "mc_boost.h"
#include "bsp_math.h"
#include <math.h>

// Remove the common-mode voltage before Park transformation. The existing
// current PI handles average Rs. Only compensate deviations from that mean.
void ctrl_phase_voltage(tCtrl *c, const float i[3], float sn, float cs) {
    float u=c->phase_dr[0]*i[0], v=c->phase_dr[1]*i[1], w=c->phase_dr[2]*i[2];
    float alpha=(2.f*u-v-w)/3.f, beta=(v-w)*MATH_INSQRT3;
    c->phase_voltage=(tDq){alpha*cs+beta*sn, beta*cs-alpha*sn};
}

void ctrl_prepare(tCtrl *c, const tParameter *p, const tMotorTiming *t,
                  const tCmdCfg *cfg) {
    mc_clear(c, sizeof *c);
    c->mode = MOTOR_IDLE;
    c->imax = c->q_limit = p->motor_rated_current;
    c->velocity_limit = p->velocity_limit;
    if (cfg->mode == MOTOR_SPEED_MODE && cfg->speed_current_cap > 0.f)
        c->q_limit = c->imax = fminf(c->imax, cfg->speed_current_cap);
#ifdef XDR_POSITION_ACCEPTANCE
    if (cfg->mode == MOTOR_POSITION_MODE)
        c->q_limit = c->imax = fminf(c->imax, 2.f);
#endif
    c->medium_dt = t->dt * t->medium_div;
    c->id = (tPI){.kp = p->dclkp, .ki_dt = p->dclki * t->dt};
    c->iq = (tPI){.kp = p->qclkp, .ki_dt = p->qclki * t->dt};
    if (p->phase_r_enable && cfg->mode != MOTOR_OPENLOOP && !cfg->flux_calibration &&
        p->motor_ru>0 && p->motor_rv>0 && p->motor_rw>0) {
        float mean=(p->motor_ru+p->motor_rv+p->motor_rw)/3.f;
        float hi=fmaxf(p->motor_ru,fmaxf(p->motor_rv,p->motor_rw));
        float lo=fminf(p->motor_ru,fminf(p->motor_rv,p->motor_rw));
        if (isfinite(mean) && isfinite(p->motor_rs) && mean>0 &&
            hi-lo <= .100001f*mean && fabsf(mean-p->motor_rs) <= .001f*mean) {
            c->phase_dr[0]=p->motor_ru-mean;
            c->phase_dr[1]=p->motor_rv-mean;
            c->phase_dr[2]=p->motor_rw-mean;
            c->phase_r_active=true;
        }
    }
    // Encoder sweeps regulate current in the commanded frame. Rotor speed
    // and flux angle are not yet reliable enough for feedforward.
    if (cfg->mode != MOTOR_OPENLOOP && p->current_feedforward != CURRENT_FF_OFF) {
        c->ld = p->motor_ld;
        c->lq = p->motor_lq;
        if (p->current_feedforward == CURRENT_FF_FLUX)
            c->flux = p->motor_psif;
    }
}

// Same bandwidth and damping limits as the scheduled mechanical fit.
static float cruise_ki(const tParameter *p, float dt) {
    const float kt = mc_torque_constant(p);
    if (!(p->motor_j > 0 && p->motor_b >= 0 && kt > 0 && p->motor_rs > 0 &&
          p->dclki > 0 && p->qclki > 0 && dt > 0)) return p->vlki;
    const float inner = fminf(p->dclki, p->qclki) / p->motor_rs;
    const float w = fminf(MATH_2PI*10.f, fminf(.1f*inner, .05f/dt));
    const float sum = (p->motor_b + kt*p->vlkp*p->vsched_ratio)/p->motor_j;
    const float limit = p->motor_j*fminf(.5f*w*w, .25f*sum*sum)/kt;
    return fminf(p->vlki, limit);
}

void ctrl_configure_mode(tCtrl *c, const tParameter *p, const tCmdCfg *cfg) {
    c->mode = cfg->mode;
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
        c->flux_speed.active = cfg->flux_calibration;
        c->cruise_ki_dt = cruise_ki(p, c->medium_dt)*c->medium_dt;
        pi_init(&c->vel, cfg->flux_calibration ? .10f : p->vlkp,
                cfg->flux_calibration ? .08f : p->vlki, c->medium_dt, -c->imax, c->imax);
        c->fw_enable = p->fw_enable && !cfg->flux_calibration;
        if (c->fw_enable) {
            c->fw_duty_threshold = p->fw_duty_threshold;
            float fw_current_max = c->imax * p->fw_current_ratio;
            pi_init(&c->fw, p->fwlkp, p->fwlki, c->medium_dt, -fw_current_max, 0.0f);
        }
        break;
    case MOTOR_MIT_MODE:
        c->inv_kt = 1.0f / mc_torque_constant(p);
        c->mit = (tMIT){
            .kp = MATH_CLAMP(cfg->config.mit.kp, 0.0f, p->mit_kpmax),
            .kd = MATH_CLAMP(cfg->config.mit.kd, 0.0f, p->mit_kdmax),
            .tmax = MATH_MINF(p->mit_tmax, c->imax * mc_torque_constant(p))
        };
        break;
    default:
        break;
    }
}

// Called after speed PI, before the next current tick. Never displace
// torque-producing Iq or override a negative field-weakening request.
void ctrl_boost(tCtrl *c, const tParameter *p, float speed, float temperature) {
    if (c->fw_enable && c->iref.d < 0.f) {
        c->boost_id=0.f;
        return;
    }
    float rate=fabsf(c->vref);
    float fade=MATH_CLAMP((p->boost_exit_speed-rate) /
                          (p->boost_exit_speed-p->boost_full_speed),0.f,1.f);
    float request=rate>0.f ? fminf(.5f,p->boost_ratio*c->imax)*fade : 0.f;
    if (!isfinite(speed) || fabsf(speed)>=p->boost_exit_speed) request=0.f;
    tBoostInput in={c->qref,c->imax,c->voltage.d,c->voltage.q,c->voltage_limit,
                    temperature,p->overtemp_threshold,false,c->saturated};
    c->boost_id=boost_step_dt(c->boost_id,request,in,c->medium_dt);
    c->iref.d=c->boost_id;
}

void ctrl_measure(tCtrl *c, tDq current) {
    c->current_fb = MATH_SQRTF(MATH_NORM2(current.d, current.q));
    if (c->fw_enable)
        c->voltage_use = c->voltage_limit > 0.0f ? MATH_HYPOT(c->voltage.d, c->voltage.q) / c->voltage_limit : 0.0f;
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

// Only the temporary flux calibration PI is adjusted. Detect repeated
// excursions across both sides of the ramped reference, not steady load error.
static void flux_speed_update(tCtrl *c, float speed) {
    const float band = fmaxf(.5f, .08f * fabsf(c->vref));
    const float error = c->vref - speed;
    if (fabsf(error) > band) {
        int8_t side = error > 0.f ? 1 : -1;
        if (c->flux_speed.side && side != c->flux_speed.side && c->flux_speed.crossings < 4)
            ++c->flux_speed.crossings;
        c->flux_speed.side = side;
    }
    c->flux_speed.elapsed += c->medium_dt;
    if (c->flux_speed.elapsed < .2f) return;
    if (c->flux_speed.crossings >= 4) {
        // Preserve the integral current, PI zero and all output limits.
        c->vel.kp *= .7f;
        c->vel.ki_dt *= .7f;
        if (++c->flux_speed.reductions == 2) c->flux_speed.active = false;
    }
    c->flux_speed.elapsed = 0.f;
    c->flux_speed.crossings = 0;
    c->flux_speed.side = 0;
}

void ctrl_schedule_velocity(tCtrl *c, const tParameter *p, float reference) {
    // Scale the calibrated base Kp, never the previous slot's gain.
    float blend = MATH_CLAMP((fabsf(reference) - p->vsched_start) /
                             (p->vsched_end - p->vsched_start), 0.f, 1.f);
    c->vel.kp = p->vlkp * ((1.f - blend) + blend * p->vsched_ratio);
    // Finish the crawl Ki transition before reducing Kp when possible.
    // Only the next integral increment changes, never the stored current.
    float mix = p->vsched_start > 2.f ?
        MATH_CLAMP((fabsf(reference)-2.f)/(p->vsched_start-2.f), 0.f, 1.f) : blend;
    c->vel.ki_dt = (1.f-mix)*p->vlki*c->medium_dt + mix*c->cruise_ki_dt;
}

void ctrl_velocity_step(tCtrl *c, const tRef *ref, const tRotor *rotor) {
    if (c->mode != MOTOR_SPEED_MODE && !(c->mode == MOTOR_POSITION_MODE && c->cascade_position))
        return;

    if (c->mode == MOTOR_SPEED_MODE)
        c->vref = ref->vel;
    if (c->flux_speed.active)
        flux_speed_update(c, rotor->vel);
    if (c->fw_enable) {
        float id = pi_update(&c->fw, c->fw_duty_threshold, c->voltage_use);
        c->iref.d = id;
        c->q_limit = MATH_SQRTF(MATH_MAXF(0.0f, (c->imax - id) * (c->imax + id)));
        c->vel.minimum = -c->q_limit;
        c->vel.maximum = c->q_limit;
        c->vel.integral = MATH_CLAMP(c->vel.integral, -c->q_limit, c->q_limit);
    }
    bool hold = c->saturated && c->voltage.q * (c->vref - rotor->vel) > 0;
    c->qref = pi_with_feedforward(&c->vel, c->vref, rotor->vel, hold, c->ripple_ff);
}

// The integrator is in volts. Feed back only the vector clipping error.
static inline void integrate_axis(tPI *pi, float error, float clipped, float limit) {
    if (pi->ki_dt > 0.0f)
        pi->integral = MATH_CLAMP(pi->integral + pi->ki_dt * error + 0.25f * clipped,
                                  -limit, limit);
}

tDq ctrl_step(tCtrl *c, const tRef *ref, tDq current, float limit, float omega_e) {
    c->voltage_limit = limit;
    float iq = c->mode == MOTOR_CURRENT_MODE ? ref->iq : c->qref;
    c->iref.q = MATH_CLAMP(iq, -c->q_limit, c->q_limit);
    if (!(limit > 0.0f) || !isfinite(limit)) {
        c->id.integral = c->iq.integral = 0;
        c->saturated = false;
        c->voltage = (tDq){0};
        return c->voltage;
    }
    const float ed = c->iref.d - current.d, eq = c->iref.q - current.q;
    tDq u = {
        c->id.kp * ed + c->id.integral + c->voltage_compensation.d + c->hfi_voltage_d,
        c->iq.kp * eq + c->iq.integral + c->voltage_compensation.q
    };
    if (c->phase_r_active) {
        u.d += c->phase_voltage.d;
        u.q += c->phase_voltage.q;
    }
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
    return c->voltage;
}
