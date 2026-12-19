#include "pid.h"
#include "bsp_math.h"
#include <string.h>

void pi_init(tPI *p, float kp, float ki, float dt, float lo, float hi) {
    *p = (tPI){.kp = kp, .ki_dt = ki * dt, .minimum = lo, .maximum = hi};
}

void pi_reset(tPI *p) {
    p->integral = p->output = 0.0f;
}

float pi_update(tPI *p, float ref, float fb) {
    return pi_limited(p, ref, fb, false);
}

float pi_limited(tPI *p, float ref, float fb, bool hold) {
    return pi_with_feedforward(p, ref, fb, hold, 0);
}

// Keep the usable fraction of the final step. A jump in the other terms
// must not rewind the integral. Opposing error can still unwind it.
static inline float limited_integral(float old, float error, float ki_dt,
                                     float base, float lo, float hi) {
    float next = MATH_CLAMP(old + ki_dt * error, lo, hi);
    if (error > 0.f && base + next > hi)
        return MATH_MAXF(old, hi - base);
    if (error < 0.f && base + next < lo)
        return MATH_MINF(old, lo - base);
    return next;
}

float pi_with_feedforward(tPI *p, float ref, float fb, bool hold, float ff) {
    float error = ref - fb;
    float proportional = p->kp * error + ff;
    if (!hold)
        p->integral = limited_integral(p->integral, error, p->ki_dt, proportional,
                                       p->minimum, p->maximum);
    p->output = MATH_CLAMP(proportional + p->integral,
                           p->minimum, p->maximum);
    return p->output;
}


void pid_init(tPID *p, float kp, float ki, float kd, float alpha,
              float dt, float lo, float hi) {
    memset(p, 0, sizeof(*p));
    p->kp = kp;
    p->ki_dt = ki * dt;
    p->kd_over_dt = kd / dt;
    p->alpha = alpha;
    p->minimum = lo;
    p->maximum = hi;
}

void pid_reset(tPID *p) {
    p->integral = p->derivative = p->output = 0.0f;
    p->seeded = false;
}

float pid_update(tPID *p, float ref, float fb) {
    return pid_limited(p, ref, fb, false, 0.0f);
}

float pid_limited(tPID *p, float ref, float fb, bool hold, float feedforward) {
    float error = ref - fb;
    float derivative = p->seeded ? p->last_fb - fb : 0.0f;
    p->last_fb = fb;
    p->seeded = true;
    p->derivative += p->alpha * (derivative - p->derivative);
    float base = feedforward + p->kp * error + p->kd_over_dt * p->derivative;
    if (!hold)
        p->integral = limited_integral(p->integral, error, p->ki_dt, base,
                                       p->minimum, p->maximum);
    p->output = MATH_CLAMP(base + p->integral, p->minimum, p->maximum);
    return p->output;
}
