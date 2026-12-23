// Deterministic synthetic PMSM trajectories. No target access.
#include "sensor/observer/mc_active_flux.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

enum { CLEAN, NOISE, DRIFT, LOAD, REVERSAL, DROPOUT, FAST };
static uint32_t rng;
static float noise(void) {
    rng = 1664525u*rng+1013904223u;
    return (float)(rng>>8)*(2.f/16777216.f)-1.f;
}

static void run(const char *name, tAfConfig c, int test) {
    tActiveFlux obs;
    assert(af_init(&obs,&c));
    rng=12345;
    unsigned tracked=0,lost=0,bad=0,reacquired=0;
    float worst=0;
    double angle=.73;
    for (unsigned k=0;k<32000;k++) {
        double t=k/20000.;
        double w=test==FAST ? 2500 : 140;
        if(test==REVERSAL && t>.7) w=fmax(-140.,140.-3500.*(t-.7));
        angle+=w*.00005;
        double sn=sin(angle), cs=cos(angle);
        double q=1, dq=0;
        if(test==LOAD) {
            q+=.8*sin(125.663706*t);
            dq=.8*125.663706*cos(125.663706*t);
        }
        double r=c.rs*(test==DRIFT ? 1.+.1*fmin(t,1.) : 1.);
        double id=-.3;
        double a=id*cs-q*sn, b=id*sn+q*cs;
        double vd=r*id-w*c.lq*q, vq=r*q+c.lq*dq+w*(c.psif+c.lq*id);
        double alpha=cs*vd-sn*vq, beta=sn*vd+cs*vq;
        double phase[3]={alpha,-.5*alpha+.86602540378*beta,-.5*alpha-.86602540378*beta};
        tAfSample s={.sequence=k,.pwm_sequence=k,.period=4249,.bus=24,
            .current_tick=k*8500u,.bus_tick=k*8500u-100u,.valid=true,
            .current={(float)a,(float)b}};
        for(int j=0;j<3;j++) s.compare[j]=(uint16_t)lround(2125.+phase[j]*4249./24.);
        if(test==NOISE) {
            s.current.alpha+=noise()*.02f;
            s.current.beta+=noise()*.02f;
            s.bus+=noise()*.1f;
        }
        if(test==DROPOUT && k==14000) s.valid=false;
        tAfResult y=af_update(&obs,&s);
        if(y.lost) ++lost;
        if(test==DROPOUT && k==14000) assert(y.lost && y.status==AF_BAD_SAMPLE);
        if(y.status!=AF_TRACKING) {
            assert(isnan(y.angle));
            continue;
        }
        assert(!y.lost && y.confidence==1 && isfinite(y.angle));
        if(k<10000) continue;
        if(k>14000 && !reacquired) reacquired=k;
        float err=fabsf(af_encoder_error(&y,(float)atan2(sn,cs)))*57.29578f;
        assert(isfinite(err));
        if(err>worst) worst=err;
        if(err>10) ++bad;
        ++tracked;
    }
    printf("%s,%d,%u,%u,%.4f,%u\n",name,test,tracked,lost,worst,bad);
    if(test==DROPOUT) assert(lost==1 && reacquired==22400);
    if(test==FAST) assert(!tracked);
    else assert(tracked>12000 && !bad);
}

int main(void) {
    puts("motor,case,tracked_of_22000,lost,max_deg,over10");
    for(int t=CLEAN;t<=FAST;t++) {
        run("M2006",(tAfConfig){.19117066f,26.69374e-6f,.0006639895f,340000},t);
        run("M3508",(tAfConfig){.07178787f,32.5409e-6f,.001851824f,340000},t);
    }
}
