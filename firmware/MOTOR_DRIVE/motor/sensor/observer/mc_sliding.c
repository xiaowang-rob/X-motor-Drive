#include "mc_sliding.h"
#include "bsp_math.h"

// Implicit sliding injection. The predicted current mismatch is expressed
// in volts by L/T + R/2. Saturation limits the correction to +/- gain V.
static float inject(float di,float v,float ldt,float r,float gain,float *error) {
    float residual=v-ldt*di+(ldt-.5f*r)*(*error);
    float z=MATH_CLAMP(.9f*residual,-gain,gain);
    *error=(residual-z)/(ldt+.5f*r);
    return z;
}

tSlidingResult sliding_step(tSlidingObserver *s,const tActiveFlux *a) {
    tSlidingResult y={.angle=NAN,.lost=s->tracking};
    if(!a || !a->configured || !a->primed) {
        *s=(tSlidingObserver){0};
        return y;
    }
    tAb i=a->current,v=a->emf;
    if(!s->primed) {
        s->primed=true;
        s->i=i;
        s->v=v;
        return y;
    }
    float ldt=a->cfg.lq*20000.f, r=a->cfg.rs, gain=1800.f*a->cfg.psif;
    float x=inject(i.alpha-s->i.alpha,.5f*(v.alpha+s->v.alpha),ldt,r,gain,&s->error.alpha);
    float b=inject(i.beta-s->i.beta,.5f*(v.beta+s->v.beta),ldt,r,gain,&s->error.beta);
    s->i=i;
    s->v=v;
    s->emf.alpha+=.05f*(x-s->emf.alpha);
    s->emf.beta+=.05f*(b-s->emf.beta);
    y.amplitude=MATH_HYPOT(s->emf.alpha,s->emf.beta);
    if(!isfinite(y.amplitude) || !isfinite(s->error.alpha) || !isfinite(s->error.beta)) {
        *s=(tSlidingObserver){0};
        return y;
    }
    if(y.amplitude<45.f*a->cfg.psif) {
        s->good=0;
        s->tracking=false;
        s->speed=0;
        return y;
    }
    // Type II PLL on back EMF at 20 kHz. Clamp speed independently of lock.
    float err=MATH_ANGLE_PI(MATH_ATAN2(s->emf.beta,s->emf.alpha)-s->phase);
    s->speed=MATH_CLAMP(s->speed+8.f*err,-2000.f,2000.f);
    float now=MATH_ANGLE_PI(s->phase+.04f*err);
    s->phase=MATH_ANGLE_PI(now+.00005f*s->speed);
    y.speed=s->speed;
    float w=fabsf(s->speed);
    // One-pole phase delay plus half a sample from trapezoidal input.
    float lag=MATH_ATAN2(.000975f*s->speed,1.f);
    float ratio=y.amplitude*MATH_HYPOT(1.f,.000975f*s->speed)/a->cfg.psif;
    if(w>=100.f && w<=1200.f && fabsf(err)<.12f && ratio>.8f*w && ratio<1.25f*w) {
        if(s->good<600) ++s->good;
    } else s->good=0;
    y.tracking=s->tracking=s->good==600;
    if(y.tracking) {
        y.angle=MATH_ANGLE_PI(now+lag-copysignf(.5f*MATH_PI,s->speed));
        y.lost=false;
    }
    return y;
}
