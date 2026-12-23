#pragma once
#include "xmotor_calib.h"
#include <math.h>
#include <stdbool.h>
#if defined(STM32G474xx)
#include "bsp_math.h"
#endif

// Excite one terminal against two equipotential terminals. The projected
// slope is 2/3 of that input resistance. Invert via delta conductances.
typedef struct { float phase[3],rs,spread; } tStarR;

static inline bool star_resistance(const float slope[3],tStarR *out) {
    *out=(tStarR){0};
    float g[3];
    for(int k=0;k<3;k++) {
        if(!(slope[k]>0) || !isfinite(slope[k])) return false;
        g[k]=1.f/slope[k];
    }
    float total=g[0]+g[1]+g[2];
    for(int k=0;k<3;k++) {
        g[k]=(total-2*g[k])/3.f; // branch opposite phase k
        if(!(g[k]>0)) return false;
    }
    float det=g[0]*g[1]+g[1]*g[2]+g[2]*g[0];
    if(!(det>0) || !isfinite(det)) return false;
    float lo=INFINITY,hi=0;
    for(int k=0;k<3;k++) {
        float r=g[k]/det;
        if(!isfinite(r) || r<=0) return false;
        out->phase[k]=r;
        out->rs+=r/3.f;
        lo=fminf(lo,r);
        hi=fmaxf(hi,r);
    }
    out->spread=(hi-lo)/out->rs;
    return isfinite(out->rs) && out->spread<=.10f;
}

typedef struct { float ld,lq,coupling; } tRotorL;
typedef struct {
    bool active, seeded, split, aligned, quadrature;
    unsigned align_ticks, stable_ticks;
    float field, anchor, voltage_limit, r_current;
    float d_cos, d_sin;
    unsigned axis;
    float command,theta,maximum_motion,slope[3],residual,consistency;
    tStarR resistance;
    tRotorL inductance;
} tPrecisionRl;
// Project a symmetric tensor (already dq for free-shaft RL) onto the
// encoder d axis. No assumption that the smaller eigenvalue is Ld.
static inline bool rotor_inductance(const xmc_t *x,float theta_d,float movement,
                                     bool referenced,tRotorL *out) {
    if(!out) return false;
    *out=(tRotorL){0};
    if(!referenced || !isfinite(theta_d) || !isfinite(movement) ||
       fabsf(movement)>.035f || !x || x->phase!=XMC_FINISHED ||
       !x->have_l750 || !x->have_l1000 || !x->res.l0_valid ||
       !x->res.axis_valid || !x->res.saliency_valid || x->res.status!=XMC_OK) return false;
    float c,s;
#if defined(STM32G474xx)
    MATH_SIN_COS(2.f*theta_d,&s,&c);
#else
    c=cosf(2.f*theta_d);
    s=sinf(2.f*theta_d);
#endif
    float mean=.5f*(x->L11+x->L22),half=.5f*(x->L11-x->L22);
    float diff=half*c+x->L12*s;
    tRotorL l={mean+diff,mean-diff,x->L12*c-half*s};
    if(!isfinite(l.ld) || !isfinite(l.lq) || !isfinite(l.coupling) ||
       l.ld<=0 || l.lq<=0 || !(fabsf(diff)>0) ||
       fabsf(l.coupling)>.176327f*fabsf(diff)) return false;
    *out=l;
    return true;
}
