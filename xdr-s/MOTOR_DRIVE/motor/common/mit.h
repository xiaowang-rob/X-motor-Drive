#ifndef MC_MIT_H
#define MC_MIT_H

typedef struct {
    float kp, kd;
    float tmax;
} tMIT;

float mit_update(const tMIT *mit, float pos_ref, float pos_fb,
                  float vref, float vel_fb, float tau_ff);

#endif
