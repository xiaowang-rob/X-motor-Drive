#pragma once
#include <math.h>
#include <stdbool.h>

// SI units. Reserve q-axis authority before applying positive Id.
typedef struct {
    float iq, imax, vd, vq, vmax, temperature, trip_temperature;
    bool weakening, saturated;
} tBoostInput;

static inline float boost_step_dt(float previous,float requested,tBoostInput in,float dt) {
    if (!(dt>0 && isfinite(dt))) return 0;
    if(!isfinite(previous) || previous<0 || !isfinite(requested) || requested<0 ||
       !isfinite(in.iq) || !isfinite(in.imax) || in.imax<=fabsf(in.iq) ||
       !isfinite(in.vd) || !isfinite(in.vq) || !isfinite(in.vmax) || in.vmax<=0 ||
       !isfinite(in.temperature) || !isfinite(in.trip_temperature) ||
       in.trip_temperature<=0 || in.temperature>=in.trip_temperature ||
       in.weakening || in.saturated) return 0;
    float room=sqrtf((in.imax-in.iq)*(in.imax+in.iq));
    float limit=fminf(room,.1f*in.imax);
    // Derate over the final 10 C and from 75 to 90 percent voltage use.
    float thermal=(in.trip_temperature-in.temperature)*.1f;
    float voltage=(.90f-hypotf(in.vd,in.vq)/in.vmax)/.15f;
    float target=fminf(limit,requested)*fmaxf(0,fminf(1,fminf(thermal,voltage)));
    // 5 A/s on ordinary transitions. Hard limits override the ramp.
    float step=5.f*dt;
    return fminf(limit,previous+fmaxf(-step,fminf(step,target-previous)));
}

static inline float boost_step(float previous,float requested,tBoostInput in) {
    return boost_step_dt(previous,requested,in,.00005f);
}
