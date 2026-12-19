#include "mc_ripple.h"
#include "bsp_math.h"
#include <math.h>

bool ripple_build(tRippleMap *out, const tRippleTerm *terms, unsigned count) {
    if (!out || !terms || !count || count > 4) return false;
    for (unsigned j=0; j<count; ++j) {
        const tRippleTerm *h = &terms[j];
        if (!h->order || h->order > 64 || !isfinite(h->cosine) || !isfinite(h->sine) ||
            fabsf(h->cosine) > .4f || fabsf(h->sine) > .4f) return false;
        for (unsigned k=0; k<j; ++k)
            if (terms[k].order == h->order) return false;
    }
    for (unsigned i=0; i<RIPPLE_SIZE; ++i) {
        float amps = 0;
        for (unsigned j=0; j<count; ++j) {
            const tRippleTerm *h = &terms[j];
            float phase = ((i*h->order)%RIPPLE_SIZE)*(MATH_2PI/RIPPLE_SIZE);
            float sn, cs;
            MATH_SIN_COS(phase, &sn, &cs);
            amps += h->cosine*cs + h->sine*sn;
        }
        out->ma[i] = (int16_t)roundf(MATH_CLAMP(amps, -.2f, .2f)*1000.f);
    }
    return true;
}

static float lookup(const tRippleMap *map, float theta) {
    float x = theta*(RIPPLE_SIZE/MATH_2PI);
    unsigned i = (unsigned)x;
    float a = map->ma[i%RIPPLE_SIZE], b = map->ma[(i+1)%RIPPLE_SIZE];
    return (a+(b-a)*(x-i))*.001f;
}

static float speed_limit(float speed) {
    return MATH_CLAMP((16.f-speed)*.125f, 0.f, 1.f);
}

float ripple_step(const tRippleMap *map, float theta, float reference, float dt, float *weight) {
    if (!isfinite(reference) || !(theta >= 0 && theta <= MATH_2PI)) {
        *weight = 0;
        return 0;
    }
    // Fade at zero command. Motor release disables PWM immediately.
    float delta = dt * 50.f; // 20 ms from zero to full scale
    float next = *weight + (reference != 0 ? delta : -delta);
    *weight = next < 1e-6f ? 0 : MATH_MINF(next, speed_limit(fabsf(reference)));
    return *weight * lookup(map,theta);
}

float ripple_current(const tRippleMap *map, float theta, float reference) {
    float speed = fabsf(reference);
    if (!(speed > 0 && speed < 16 && theta >= 0 && theta <= MATH_2PI)) return 0;
    return speed_limit(speed)*lookup(map,theta);
}
