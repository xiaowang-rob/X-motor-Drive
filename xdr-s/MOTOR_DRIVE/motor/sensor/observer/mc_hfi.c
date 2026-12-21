#include "mc_hfi.h"
#include "bsp_math.h"

// Symmetric headroom for either polarity. Never clip only half of a pair.
bool hfi_candidate(uint32_t seq,tAb fundamental,float limit,float amplitude,tAb *pulse) {
    *pulse=(tAb){0};
    if(!isfinite(limit) || !isfinite(amplitude) || amplitude<=0 ||
       !(hypotf(fundamental.alpha,fundamental.beta)+amplitude<=limit)) return false;
    float u=(seq&1u) ? -amplitude : amplitude;
    if(seq&2u) pulse->beta=u;
    else pulse->alpha=u;
    return true;
}

tHfiAxis hfi_axis(tInjection *h,tInjectionFrame f) {
    tHfiAxis out={.axis=NAN};
    unsigned k=f.seq&3u;
    float u=hypotf(f.pulse.alpha,f.pulse.beta);
    tAb expected;
    if(!f.paired || !isfinite(f.ld) || !isfinite(f.lq) || !(f.ld>0 && f.lq>0) ||
       !isfinite(f.noise_a) || f.noise_a<=0 ||
       !isfinite(f.delta_i.alpha) || !isfinite(f.delta_i.beta) ||
       !hfi_candidate(f.seq,(tAb){0},u,u,&expected) ||
       expected.alpha!=f.pulse.alpha || expected.beta!=f.pulse.beta ||
       (k && (h->count!=k || f.seq!=h->last+1u || h->voltage!=u ||
              h->ld!=f.ld || h->lq!=f.lq))) {
        *h=(tInjection){0};
        return out;
    }
    if(!k) {
        h->noise=0;
        h->voltage=u;
        h->ld=f.ld;
        h->lq=f.lq;
    }
    h->noise=fmaxf(h->noise,f.noise_a);
    h->last=f.seq;
    h->response[k]=f.delta_i;
    h->count=k+1;
    if(k!=3) return out;
    h->count=0;
    const tAb *d=h->response;
    float aa=.5f*(d[0].alpha-d[1].alpha), ba=.5f*(d[0].beta-d[1].beta);
    float ab=.5f*(d[2].alpha-d[3].alpha), bb=.5f*(d[2].beta-d[3].beta);
    float diff=hypotf(aa-bb,ba+ab), trace=aa+bb;
    float predicted=50e-6f*u*(1.f/f.ld+1.f/f.lq);
    float contrast=fabsf(f.ld-f.lq)/(f.ld+f.lq);
    if(!(trace>0) || !isfinite(trace) || !isfinite(diff)) return out;
    out.contrast=diff/trace;
    out.snr=diff/h->noise;
    if(!(contrast>=.05f && out.snr>=8 && out.contrast>=.05f &&
         fabsf(out.contrast-contrast)<.35f*contrast &&
         fabsf(trace-predicted)<.3f*predicted && fabsf(ab-ba)<.15f*diff)) return out;
    float sign=f.ld<f.lq ? 1.f : -1.f;
    out.axis=.5f*MATH_ATAN2(sign*(ba+ab),sign*(aa-bb));
    out.valid=true;
    return out;
}

float hfi_polarity(tHfiAxis a,float pos,float neg,float noise,int sign) {
    if(!a.valid || !isfinite(a.axis) || !isfinite(pos) || !isfinite(neg) ||
       !(pos>0 && neg>0 && noise>0 && fabsf(pos-neg)>6*noise) ||
       (sign!=1 && sign!=-1)) return NAN;
    return MATH_ANGLE_PI(a.axis+((pos-neg)*sign>0 ? 0 : MATH_PI));
}

// 20 kHz shadow selector. NAN means no fresh qualified angle. The caller
// supplies signed electrical speed. No source may coast through a gap.
eAngleSource angle_choice(tAngleChoice *s,uint32_t seq,float low,float high,
                          float speed,bool stalled) {
    float w=fabsf(speed);
    bool l=isfinite(low) && fabsf(low)<=MATH_PI && w<=210;
    bool h=isfinite(high) && fabsf(high)<=MATH_PI && w>=100 && w<=1200;
    bool gap=s->seeded && seq!=s->last+1u;
    s->last=seq;
    s->seeded=true;
    if(gap || stalled || (!l && !h) ||
       (l && h && fabsf(MATH_ANGLE_PI(low-high))>.174533f) ||
       (s->source==SOURCE_HFI && !l) || (s->source==SOURCE_SMO && !h)) {
        *s=(tAngleChoice){.angle=NAN};
        return SOURCE_NONE;
    }
    eAngleSource target=s->source;
    if(target==SOURCE_NONE) target=h && (!l || w>=170) ? SOURCE_SMO : SOURCE_HFI;
    else if(l && h && w>=170) target=SOURCE_SMO;
    else if(l && h && w<=130) target=SOURCE_HFI;
    if(target!=s->pending) {
        s->pending=target;
        s->dwell=0;
    }
    if(target!=s->source && ++s->dwell>=100) {
        float next=target==SOURCE_HFI ? low : high;
        s->offset=s->source==SOURCE_NONE ? 0 : MATH_ANGLE_PI(s->angle-next);
        s->source=target;
        s->dwell=0;
    }
    s->angle=s->source==SOURCE_NONE ? NAN :
        MATH_ANGLE_PI((s->source==SOURCE_HFI ? low : high)+s->offset);
    s->offset-=fmaxf(-.001f,fminf(.001f,s->offset));
    return s->source;
}
