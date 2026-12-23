#include "mc_config.h"

#include <stddef.h>
#include <math.h>

tMotorTiming mc_timing_default(float dt) {
    return (tMotorTiming){.dt = dt, .modulation_limit = 1.0f, .medium_div = 10u};
}

bool mc_ripple_valid(const tParameter *p) {
    if (p->ripple_order1 > 64 || p->ripple_order2 > 64 ||
        (p->ripple_order2 && p->ripple_order1 == p->ripple_order2) ||
        (!p->ripple_order1 && (p->ripple_order2 || p->ripple_enable)) ||
        !!p->ripple_order1 != (p->ripple_cos1 || p->ripple_sin1) ||
        !!p->ripple_order2 != (p->ripple_cos2 || p->ripple_sin2)) return false;
    return hypotf(p->ripple_cos1,p->ripple_sin1) + hypotf(p->ripple_cos2,p->ripple_sin2) <= 200.f;
}

bool mc_config_valid(const tParameter *p, const tMotorTiming *t) {
    if (!mc_ripple_valid(p)) return false;
    if (!(p->vsched_start >= 0 && isfinite(p->vsched_end) &&
          p->vsched_end > p->vsched_start && p->vsched_ratio > 0 && p->vsched_ratio <= 1))
        return false;
    if (!(p->boost_ratio >= 0 && p->boost_ratio <= .1f) ||
        !(p->boost_full_speed >= 0 && isfinite(p->boost_exit_speed)) ||
        (p->boost_enable && !(p->boost_exit_speed > p->boost_full_speed && p->boost_ratio > 0)))
        return false;
    if (!(p->dclbw >= 0 && p->qclbw >= 0) || !isfinite(p->dclbw) || !isfinite(p->qclbw))
        return false;
    if (!(t->modulation_limit > 0 && t->modulation_limit <= 1) ||
        p->current_feedforward > CURRENT_FF_FLUX ||
        (p->current_feedforward && (!(p->motor_ld > 0) || !(p->motor_lq > 0) ||
            !isfinite(p->motor_ld) || !isfinite(p->motor_lq))) ||
        (p->current_feedforward == CURRENT_FF_FLUX &&
            (!(p->motor_psif > 0) || !isfinite(p->motor_psif))))
        return false;
    if (!isfinite(t->dt) || t->dt <= 0.0f || t->medium_div < MC_MEDIUM_MIN_DIV)
        return false;
    const float nonnegative[] = {
        p->dclkp, p->dclki, p->qclkp, p->qclki, p->vlkp, p->vlki,
        p->plkp, p->plki, p->plkd, p->fwlkp, p->fwlki,
        mc_torque_constant(p),
        p->mit_kp, p->mit_kd, p->mit_kpmax, p->mit_kdmax, p->mit_tmax,
        p->acceleration_limit, p->deceleration_limit
    };
    for (size_t i = 0; i < sizeof(nonnegative) / sizeof(nonnegative[0]); ++i)
        if (!isfinite(nonnegative[i]) || nonnegative[i] < 0.0f)
            return false;
    if (!p->motor_polepairs || p->motor_type > MOTOR_BLDC ||
        !isfinite(p->motor_rated_current) || p->motor_rated_current <= 0.0f ||
        !isfinite(p->pos_min_limit) || !isfinite(p->pos_max_limit) ||
        !isfinite(p->plalpha) || !isfinite(p->velocity_limit) ||
        p->velocity_limit <= 0.0f ||
        !(p->cfalpha >= 0.0f && p->cfalpha <= 1.0f) ||
        !(p->fw_duty_threshold >= 0.0f && p->fw_duty_threshold <= 1.0f) ||
        !(p->fw_current_ratio >= 0.0f && p->fw_current_ratio <= 1.0f) ||
        p->plalpha < 0.0f || p->plalpha > 1.0f ||
        p->pos_pidmode > POS_PID_PC || p->pos_limit_mode > POS_LIMIT_BOTH ||
        p->rotor_enc > ENC_SINCOS ||
        p->sensorless > SENSORLESS_HFISMO ||
        p->mit_kp > p->mit_kpmax || p->mit_kd > p->mit_kdmax)
        return false;
    if (p->pos_limit_mode == POS_LIMIT_BOTH && p->pos_min_limit > p->pos_max_limit)
        return false;
    return true;
}
