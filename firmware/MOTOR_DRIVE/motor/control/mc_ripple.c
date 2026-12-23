#include "mc_ripple.h"
#include "bsp_math.h"
#include <math.h>
#include <stddef.h>

static bool build(tRippleMap *out, const tRippleTerm *terms, unsigned count, bool trial, float limit) {
    float sum=0;
    if (!out || !terms || !count || count > 4) return false;
    for (unsigned j=0; j<count; ++j) {
        const tRippleTerm *h = &terms[j];
        if (!h->order || h->order > (trial ? 192 : 64) || !isfinite(h->cosine) || !isfinite(h->sine) ||
            fabsf(h->cosine) > .4f || fabsf(h->sine) > .4f) return false;
        if (trial) {
            float amp=hypotf(h->cosine,h->sine);
            sum+=amp;
            if (!(amp>0) || sum>limit+1e-6f) return false;
        }
        for (unsigned k=0; k<j; ++k)
            if (terms[k].order == h->order) return false;
    }
    // Avoid blocking the timed USB stream with 2048 trigonometric calls.
    // Rotate the coefficient pairs one grid step per sample.
    float c[4],s[4],dc[4],ds[4];
    for (unsigned j=0; j<count; ++j) {
        c[j]=terms[j].cosine;
        s[j]=terms[j].sine;
        MATH_SIN_COS(terms[j].order*(MATH_2PI/RIPPLE_SIZE), &ds[j], &dc[j]);
    }
    for (unsigned i=0; i<RIPPLE_SIZE; ++i) {
        float amps = 0;
        for (unsigned j=0; j<count; ++j) {
            float prev=c[j];
            amps+=prev;
            c[j]=prev*dc[j]+s[j]*ds[j];
            s[j]=s[j]*dc[j]-prev*ds[j];
        }
        out->ma[i] = (int16_t)roundf(MATH_CLAMP(amps, -limit, limit)*1000.f);
    }
    return true;
}

bool ripple_build(tRippleMap *out, const tRippleTerm *terms, unsigned count) {
    return build(out,terms,count,false,.2f);
}

bool ripple_build_trial(tRippleMap *out, const tRippleTerm terms[4], float limit) {
    if (!(limit>0 && limit<=.6f)) return false;
    return build(out,terms,4,true,floorf(limit*1000.f)*.001f);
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
    return ripple_blend_step(map, NULL, theta, reference, dt, weight);
}

// Circular Lanczos-7 half samples, calculated before subscribing to telemetry.
void ripple_midpoints(tRippleMap *mid, const tRippleMap *map) {
    static const float w[]={.63158099f,-.19662784f,.10228877f,-.05792447f,.03157061f,-.01462521f,.00373717f};
    for (unsigned i=0; i<RIPPLE_SIZE; ++i) {
        float y=0;
        for (unsigned j=0;j<7;++j)
            y+=w[j]*(map->ma[(i+RIPPLE_SIZE-j)%RIPPLE_SIZE]+map->ma[(i+1+j)%RIPPLE_SIZE]);
        mid->ma[i]=(int16_t)roundf(MATH_CLAMP(y,-600.f,600.f));
    }
}

static bool fade(float theta,float reference,float dt,float *weight) {
    if (!isfinite(reference) || !(theta >= 0 && theta <= MATH_2PI)) {
        *weight = 0;
        return 0;
    }
    // Fade at zero command. Motor release disables PWM immediately.
    float delta = dt * 50.f; // 20 ms from zero to full scale
    float next = *weight + (reference != 0 ? delta : -delta);
    *weight = next < 1e-6f ? 0 : MATH_MINF(next, speed_limit(fabsf(reference)));
    return *weight>0;
}

float ripple_dense_step(const tRippleMap *map,const tRippleMap *mid,float theta,float reference,float dt,float *weight) {
    if (!fade(theta,reference,dt,weight)) return 0;
    float x=theta*(RIPPLE_SIZE/MATH_2PI);
    unsigned i=(unsigned)x;
    float t=2*(x-i);
    float b=mid->ma[i%RIPPLE_SIZE];
    float a=map->ma[(i+(t>=1))%RIPPLE_SIZE];
    return *weight*.001f*(b+(a-b)*fabsf(t-1));
}

float ripple_direction_step(const tRippleMap *forward, const tRippleMap *reverse, float theta, float ref, float dt, float *weight) {
    // Signed weight prevents carrying a full map into a step reversal.
    float speed=fabsf(ref);
    if (!(speed>3.f && speed<6.f && theta>=0 && theta<=MATH_2PI)) {
        *weight=0;
        return 0;
    }
    float old=ref<0 ? -*weight : *weight;
    float envelope=fminf(1.f,fminf(speed-3.f,6.f-speed));
    float gain=fminf(envelope,fmaxf(0.f,old)+dt*50.f);
    *weight=ref<0 ? -gain : gain;
    return gain*lookup(ref<0 ? reverse : forward,theta);
}

float ripple_blend_step(const tRippleMap *map, const tRippleMap *high, float theta, float reference, float dt, float *weight) {
    if (!fade(theta,reference,dt,weight)) return 0;
    float current = lookup(map, theta);
    if (high) {
        // Reference avoids modulating feedforward with measured speed ripple.
        float mix = MATH_CLAMP((fabsf(reference)-5.f)*.2f, 0.f, 1.f);
        current += mix * (lookup(high, theta) - current);
    }
    return *weight * current;
}

float ripple_current(const tRippleMap *map, float theta, float reference) {
    float speed = fabsf(reference);
    if (!(speed > 0 && speed < 16 && theta >= 0 && theta <= MATH_2PI)) return 0;
    return speed_limit(speed)*lookup(map,theta);
}
