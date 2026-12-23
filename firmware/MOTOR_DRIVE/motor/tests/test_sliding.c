#include "sensor/observer/mc_sliding.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void run(tAfConfig cfg,float speed,int scenario) {
    tActiveFlux a;
    tSlidingObserver s={0};
    assert(af_init(&a,&cfg));
    unsigned count=0,both=0,lost=0;
    float worst=0,delta=0,velocity=0;
    double phase=1.; unsigned rng=12345;
    for(unsigned k=0;k<32000;k++) {
        double w=speed;
        if(scenario==1 && k>14000) w=fmax(-speed,speed-.175*(k-14000));
        phase+=w*.00005;
        double sn=sin(phase),cs=cos(phase);
        double vd=-w*cfg.lq,vq=cfg.rs*(scenario==4 ? 1.1 : 1.)+w*cfg.psif;
        double x=vd*cs-vq*sn,b=vd*sn+vq*cs;
        double abc[3]={x,-.5*x+.8660254*b,-.5*x-.8660254*b};
        tAfSample p={.sequence=k,.pwm_sequence=k,.current_tick=k*8500,.bus_tick=k*8500,
            .valid=!(scenario==2 && k==14000),.bus=24,.period=4249,.current={-sn,cs}};
        for(int j=0;j<3;j++) p.compare[j]=(uint16_t)lround(2125+abc[j]*4249/24);
        if(scenario==3) {
            rng=1664525u*rng+1013904223u;
            p.current.alpha+=.02f*((rng>>8)/8388608.f-1.f);
            rng=1664525u*rng+1013904223u;
            p.current.beta+=.02f*((rng>>8)/8388608.f-1.f);
            rng=1664525u*rng+1013904223u;
            p.bus+=.1f*((rng>>8)/8388608.f-1.f);
        }
        tAfResult af=af_update(&a,&p);
        tSlidingResult y=sliding_step(&s,&a);
        lost+=y.lost;
        if(!p.valid) assert(y.lost && !y.tracking);
        if(!y.tracking) {
            assert(isnan(y.angle));
            continue;
        }
        assert(isfinite(y.angle) && fabs(w)>=60);
        float ref=atan2(sn,cs);
        worst=fmaxf(worst,fabsf(remainderf(y.angle-ref,6.2831853f))*57.29578f);
        velocity=fmaxf(velocity,fabs(y.speed-w));
        ++count;
        if(af.status==AF_TRACKING) {
            ++both;
            delta=fmaxf(delta,fabsf(af_encoder_error(&af,y.angle))*57.29578f);
        }
    }
    printf("%.6f,%.0f,%d,%u,%u,%u,%.3f,%.3f,%.3f\n",cfg.psif,speed,scenario,count,both,lost,worst,delta,velocity);
    if(fabsf(speed)<100 || fabsf(speed)>1200) assert(!count);
    else {
        assert(count>24000 && both>13000 && worst<10 && delta<12);
        if(scenario==1 || scenario==2) assert(lost>=1);
    }
}

int main(void) {
    setbuf(stdout,NULL); puts("psi,w,case,smo,both,lost,max_deg,cross_deg,max_speed_error");
    float speeds[]={0,50,-50,140,-140,500,-500,1100,-1100,2500};
    for(int j=0;j<2;j++) {
        tAfConfig c=j ? (tAfConfig){.07178787f,32.5409e-6f,.001851824f,340000}
                      : (tAfConfig){.19117066f,26.69374e-6f,.0006639895f,340000};
        for(unsigned i=0;i<sizeof speeds/sizeof *speeds;i++) run(c,speeds[i],0);
        run(c,140,1);
        run(c,140,2);
        run(c,500,3);
        run(c,500,4);
    }
}
