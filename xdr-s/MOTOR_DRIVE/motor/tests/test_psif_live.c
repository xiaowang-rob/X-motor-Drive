#include "mc_psif_live.h"
#include <assert.h>
#include <stdio.h>

static tPsifLiveConfig config(int direction) {
    return (tPsifLiveConfig){
        .measurement={.rs=.077f,.ld=.003f,.lq=.0032f,.max_id=.06f,
                      .max_diq_dt=2.f,.max_vdc_age=850000,.max_angle_age=170000},
        .dwt_hz=170000000,.current_limit=1.2f,.overspeed_e=400,
        .min_vdc=15,.max_vdc=30,.pole_pairs=14,.stage_timeout_ms=7500,
        .direction=direction
    };
}

static tPsifSample frame(uint32_t tick, float speed, float iq) {
    const float uq = speed*.0091f + .077f*iq;
    const int half = (int)lroundf(uq*4000.f*1.7320508076f/48.f);
    return (tPsifSample){
        .current_frame=20*tick+1,.paired_frame=20*tick+1,.peak_to_valley_ticks=4000,
        .current_dwt=UINT32_MAX-1000000U+tick*170000U,
        .vdc_dwt=UINT32_MAX-1000200U+tick*170000U,
        .angle_dwt=UINT32_MAX-1000100U+tick*170000U,
        .ccr={2000,2000+half,2000-half},.pwm_period=4000,
        .vdc=24,.electrical_speed=speed,.iq=iq
    };
}

static void test_speed_sweep(void) {
    for (int stalled=0;stalled<=1;stalled++) {
        tPsifLive c;
        tPsifLiveConfig cfg=config(1);
        cfg.speed_sweep=true;
        psif_live_init(&c,&cfg);
        for (unsigned ms=0;ms<=16000 && c.state==PSIF_LIVE_RUNNING;ms++) {
            float target=75.f*(1+(ms ? (ms-1)/4000 : 0));
            assert(psif_target_e(&c)==target);
            tPsifSample s=frame(ms,stalled ? 0.f : target,0);
            psif_live_update(&c,&s,true,0);
        }
        assert(c.state==(stalled ? PSIF_LIVE_FEEDBACK : PSIF_LIVE_SWEEP_DONE));
        assert(c.replay.count==0 && psif_target_e(&c)==0);
    }
}

// Recorded 500 Hz angle and speed, with synthetic voltage for a known flux.
static void replay_angles(const char *path, int dir) {
    FILE *fp=fopen(path,"r");
    char line[160];
    assert(fp && fgets(line,sizeof line,fp));
    tPsifLive c;
    tPsifLiveConfig cfg=config(1);
    unsigned tick=0;
    cfg.direction=dir;
    psif_live_init(&c,&cfg);
    float ms,raw,speed,prev=0,angle=0;
    while (fscanf(fp,"%f,%f,%f",&ms,&raw,&speed)==3 && c.state==PSIF_LIVE_RUNNING) {
        float delta=remainderf(prev-raw,6.283185307f);
        prev=raw;
        if (dir<0 && c.stage>0) break;
        // Extended first plateau for the full-turn replay, then 4 s per speed.
        if (dir>0 && (ms<=4000.f*c.stage+(c.stage ? 2000.f : 0.f) ||
                      ms>4000.f*(c.stage+1)+2000.f)) continue;
        for (unsigned j=0;j<2 && c.state==PSIF_LIVE_RUNNING;j++) {
            angle+=.5f*delta;
            tPsifSample s=frame(tick++,speed,0);
            s.mechanical_angle=remainderf(angle,6.283185307f);
            psif_live_update(&c,&s,true,.5f);
        }
    }
    fclose(fp);
    printf("angle replay: state %d, windows %u, synthetic flux %.6f Wb\n",
           c.state,c.replay.count,c.replay.psi_wb);
    if (dir<0) assert(c.stage==1 && c.replay.count==3);
    else assert(c.state==PSIF_LIVE_CANDIDATE && fabsf(c.replay.psi_wb-.0091f)<.00015f);
}

int main(int argc, char **argv) {
    if (argc>=2) replay_angles(argv[1],1);
    if (argc>=3) replay_angles(argv[2],-1);
    test_speed_sweep();
#ifdef XDR_PSIF_MID_SPEED
#if XDR_PSIF_BENCH
    tPsifPoint points[12]={0};
    tPsifReplay result={0};
    for (unsigned i=3;i<12;++i) {
        float x=100.f*(i/3);
        points[i]=(tPsifPoint){x, .05f+.001f*x};
    }
    assert(psif_fit_triplet(&result,points+3) && result.fit.n==9);
    assert(fabsf(result.psi_wb-.001f)<1e-7f);
    // A small middle-stage shift gives an 8% slope gap but <1% RMS.
    for (unsigned i=6;i<9;++i) points[i].voltage+=.004f;
    assert(psif_fit_triplet(&result,points+3));
    for (unsigned i=6;i<9;++i) points[i].voltage-=.004f;
    // Equal and opposite errors preserve stage means but exceed 1.5% RMS.
    points[9].voltage+=.008f;
    points[10].voltage-=.008f;
    assert(!psif_fit_triplet(&result,points+3));
    points[9].voltage-=.008f;
    points[10].voltage+=.008f;
    points[9].voltage+=.03f;
    points[10].voltage-=.03f;
    assert(!psif_fit_triplet(&result,points+3));
    points[10].voltage+=.03f;
    assert(!psif_fit_triplet(&result,points+3));
    points[9].voltage=NAN;
    assert(!psif_fit_triplet(&result,points+3));
#endif
    tPsifLive guarded;
    tPsifLiveConfig low_limit=config(1);
    low_limit.overspeed_e=330.f;
    psif_live_init(&guarded,&low_limit);
    assert(guarded.state==PSIF_LIVE_CONFIG);
#endif
    for (int dir=-1;dir<=1;dir+=2) {
        tPsifLive c;
        tPsifLiveConfig cfg=config(dir);
        psif_live_init(&c,&cfg);
        bool retry=false;
        float angle=0;
        for (unsigned i=0;i<20000 && c.state==PSIF_LIVE_RUNNING;i++) {
            float speed=psif_target_e(&c);
#ifdef XDR_PSIF_MID_SPEED
            const float targets[] = {150, 250, 285, 315};
            assert(speed==dir*targets[c.stage]);
#else
            assert(speed==dir*(c.stage+1)*75.f);
#endif
            tPsifSample s=frame(i,speed,0);
#if defined(XDR_PSIF_MID_SPEED)
            // Distort the first reverse plateau to force a fourth stage.
            if (dir<0 && !c.stage) s.inverter_q_correction=-.2f;
#endif
            bool transient=!retry && c.stage==1 && c.windows==2;
            angle=remainderf(angle+speed*.001f/14.f,6.283185307f);
            s.mechanical_angle=angle;
            if (transient) s.id=.1f;
            psif_live_update(&c,&s,true,1.1f);
            if (transient && c.windows==0) {
                assert(c.replay.count==3 && c.windows==0);
                retry=true;
            }
        }
        assert(retry && c.state==PSIF_LIVE_CANDIDATE);
#if defined(XDR_PSIF_MID_SPEED)
        // Fit the three voltages actually representable by frame() at 24 V.
        const float expected=dir<0 ? .00916487f : .00908195f;
        assert(c.stage==(dir<0 ? 3 : 2) && c.replay.count==(dir<0 ? 12 : 9));
        assert(c.replay.fit.n==9);
#else
        assert(c.replay.count==12);
        const float expected=.0091f;
#endif
        assert(psif_target_e(&c)==0 && fabsf(c.replay.psi_wb-expected)<.00003f);
    }
    tPsifLive c;
    tPsifLiveConfig cfg=config(1);
    tPsifSample s=frame(0,0,0);
    psif_live_init(&c,&cfg);
    assert(psif_live_update(&c,&s,true,1.21f)==PSIF_LIVE_PROTECTION && psif_target_e(&c)==0);
    psif_live_init(&c,&cfg);
    assert(psif_live_update(&c,&s,true,0)==PSIF_LIVE_RUNNING);
    assert(psif_live_update(&c,&s,true,0)==PSIF_LIVE_FEEDBACK && psif_target_e(&c)==0);
    psif_live_init(&c,&cfg);
    tPsifSample gap=frame(1,0,0);
    ++gap.current_frame;
    ++gap.paired_frame;
    assert(psif_live_update(&c,&s,true,0)==PSIF_LIVE_RUNNING);
    assert(psif_live_update(&c,&gap,true,0)==PSIF_LIVE_FEEDBACK);
    psif_live_init(&c,&cfg);
    s.peak_to_valley_ticks=12000;
    assert(psif_live_update(&c,&s,true,0)==PSIF_LIVE_FEEDBACK);
    psif_live_init(&c,&cfg);
    psif_live_abort(&c);
    assert(c.state==PSIF_LIVE_ABORTED && psif_target_e(&c)==0);

    psif_live_init(&c,&cfg);
    s=frame(0,0,0);
    psif_live_update(&c,&s,true,0);
    s=frame(1,-21,0);
    assert(psif_live_update(&c,&s,true,0)==PSIF_LIVE_PROTECTION);
    cfg.stage_timeout_ms=1000;
    psif_live_init(&c,&cfg);
    for (uint32_t tick=0;tick<=1000;++tick) {
        tPsifSample stalled=frame(tick,0,0);
        psif_live_update(&c,&stalled,true,0);
    }

    assert(c.state==PSIF_LIVE_TIMEOUT && psif_target_e(&c)==0);
    return 0;
}





