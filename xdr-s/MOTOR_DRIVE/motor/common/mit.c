#include "mit.h"

#include "bsp_math.h"

float mit_update(const tMIT *m, float pos_ref, float pos_fb,
                 float vel_ref, float vel_fb, float ff) {
    float torque = m->kp * (pos_ref - pos_fb) + m->kd * (vel_ref - vel_fb) + ff;
    return MATH_CLAMP(torque, -m->tmax, m->tmax);
}
