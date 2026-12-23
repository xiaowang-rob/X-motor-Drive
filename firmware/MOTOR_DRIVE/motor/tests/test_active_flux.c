// Host test: compile with mc_active_flux.c, MATH_BACKEND=3 and math/protocol/motor includes.
#include "sensor/observer/mc_active_flux.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const tAfConfig cfg={.rs=.19117f,.lq=26.69e-6f,.psif=.000664f,.max_bus_age_ticks=17000};
static tAfSample frame(unsigned k) {
    uint32_t seq=UINT32_MAX-203u+k, tick=UINT32_MAX-1000u+8500u*k;
    return (tAfSample){.sequence=seq,.pwm_sequence=seq,.current_tick=tick,.bus_tick=tick-3000u,
        .compare={2125,2125,2125},.period=4249,.bus=24,.valid=true};
}

static void spin(float w) {
    tActiveFlux o;
    assert(af_init(&o,&cfg));
    for(unsigned k=0;k<30000;k++) {
        tAfSample s=frame(k);
        double theta=.73+w*k*.00005;
        float sn=(float)sin(theta), cs=(float)cos(theta);
        s.correction=(tAb){-w*cfg.psif*sn,w*cfg.psif*cs};
        tAfResult r=af_update(&o,&s);
        if (k<AF_WARMUP+AF_ACQUIRE-1 || fabsf(w)<60.f) {
            assert(isnan(r.angle) && r.status!=AF_TRACKING);
        } else {
            assert(r.status==AF_TRACKING && r.confidence==1.f);
            assert(fabsf(af_encoder_error(&r,atan2f(sn,cs)))<.01f);
            assert(fabsf(r.speed-w)<(k<10000 ? 1.5f : .5f));
        }
        assert(!r.lost);
    }
    tAfSample gap=frame(30001);
    tAfResult r=af_update(&o,&gap);
    assert(r.status==AF_GAP && r.lost==(fabsf(w)>=60.f) && isnan(r.angle));
    r=af_update(&o,&gap);
    assert(!r.lost && r.status==AF_WARMING && !r.confidence);
    assert(isnan(af_encoder_error(&r,0)));
    assert(af_update(&o,&gap).status==AF_GAP);
}

// Exercise CCR order, common mode rejection, signed correction and nonzero current.
static void modulated(void) {
    tActiveFlux o;
    assert(af_init(&o,&cfg));
    for(unsigned k=0;k<20000;k++) {
        tAfSample s=frame(k);
        double theta=.32-700.*k*.00005;
        float sn=(float)sin(theta), cs=(float)cos(theta);
        s.current=(tAb){-sn,cs};
        float a=-cfg.rs*sn+700.f*(cfg.psif*sn+cfg.lq*cs);
        float b= cfg.rs*cs-700.f*(cfg.psif*cs-cfg.lq*sn);
        s.correction=(tAb){.03f,-.04f};
        a-=s.correction.alpha;
        b-=s.correction.beta;
        float leg[]={a,-.5f*a+.8660254f*b,-.5f*a-.8660254f*b};
        for(unsigned j=0;j<3;j++)
            s.compare[j]=(uint16_t)lroundf(2000.f+leg[j]*s.period/s.bus);
        tAfResult r=af_update(&o,&s);
        if(k>10000) {
            assert(r.status==AF_TRACKING);
            assert(fabsf(af_encoder_error(&r,atan2f(sn,cs)))<.01f);
        }
    }
}

// Optional streaming mode for the independent Python replay. One text row per sample.
static int stream(void) {
    tActiveFlux o;
    tAfConfig c=cfg;
    if (scanf("%f%f%f",&c.rs,&c.lq,&c.psif)!=3 || !af_init(&o,&c)) return 1;
    for(unsigned k=0;;k++) {
        tAfSample s=frame(k);
        int n=scanf("%hu%hu%hu%f%f%f%f%f",&s.compare[0],&s.compare[1],&s.compare[2],
            &s.bus,&s.current.alpha,&s.current.beta,&s.correction.alpha,&s.correction.beta);
        if(n==EOF) return 0;
        if(n!=8) return 1;
        tAfResult r=af_update(&o,&s);
        printf("%d %.9g %.9g\n",r.status==AF_TRACKING,r.angle,r.speed);
    }
}

int main(int argc,char **argv) {
    if(argc==2 && !strcmp(argv[1],"--stream")) return stream();
    tActiveFlux o;
    assert(!af_init(&o,NULL));
    assert(af_update(&o,NULL).status==AF_BAD_CONFIG);
    assert(af_init(&o,&cfg));
    tAfSample s=frame(0);
    assert(af_update(&o,&s).status==AF_WARMING);
    s=frame(1); s.current_tick+=86;
    assert(af_update(&o,&s).status==AF_GAP);
    s=frame(0); ++s.pwm_sequence;
    assert(af_update(&o,&s).status==AF_BAD_SAMPLE);
    s=frame(0); s.bus_tick=s.current_tick+1u;
    assert(af_update(&o,&s).status==AF_BAD_SAMPLE);
    s=frame(0); s.bus_tick=s.current_tick-17001u;
    assert(af_update(&o,&s).status==AF_BAD_SAMPLE);
    s=frame(0); s.compare[1]=4250;
    assert(af_update(&o,&s).status==AF_BAD_SAMPLE);
    s=frame(0); s.current.beta=NAN;
    assert(af_update(&o,&s).status==AF_BAD_SAMPLE);
    s=frame(0); s.valid=false;
    assert(af_update(&o,&s).status==AF_BAD_SAMPLE);
    modulated();
    spin(700); spin(-700); spin(140); spin(-140); spin(35); spin(0);
    printf("Active flux tests passed, state %zu bytes\n",sizeof(o));
}
