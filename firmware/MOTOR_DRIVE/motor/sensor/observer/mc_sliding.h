#pragma once
#include "mc_active_flux.h"

// Consumes only the validated raw i and (v - Ri) pair after af_update.
// Neither active flux estimates nor encoder angles enter the PLL.
typedef struct {
    tAb i, v, error, emf;
    float phase, speed;
    unsigned good;
    bool primed, tracking;
} tSlidingObserver;

typedef struct {
    float angle, speed, amplitude;
    bool tracking, lost;
} tSlidingResult;

tSlidingResult sliding_step(tSlidingObserver *s,const tActiveFlux *input);
