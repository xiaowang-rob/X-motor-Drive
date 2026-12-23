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

static void test_flux_and_torque_constant(void) {
    tParameter active = {.motor_polepairs=14, .motor_psif=.001f, .motor_ke=.03f};
    tParameter settings = active;
    tPsifLive c = {.cfg=config(1), .state=PSIF_LIVE_ABORTED};
    c.replay.psi_wb = .00064f;
    psif_live_apply(&c, &active, &settings);
    assert(active.motor_ke==.03f && settings.motor_psif==.001f);
    c.state = PSIF_LIVE_CANDIDATE;
    c.replay.psi_wb = NAN;
    psif_live_apply(&c, &active, &settings);
    assert(c.state==PSIF_LIVE_FIT && active.motor_psif==.001f && settings.motor_ke==.03f);
    c.state = PSIF_LIVE_CANDIDATE;
    c.replay.psi_wb = .00064f;
    psif_live_apply(&c, &active, &settings);
    assert(c.state==PSIF_LIVE_APPLIED && fabsf(active.motor_ke-.01344f)<1e-7f);
    assert(settings.motor_ke==active.motor_ke && settings.motor_psif==active.motor_psif &&
           active.motor_psif==c.replay.psi_wb);
}

// Quantize each rotating phase separately. A frozen electrical angle locks
// the same PWM rounding error to every sample of a low-voltage plateau.
static void rotating_pwm(tPsifSample *s, float angle, float uq) {
    s->electrical_angle=angle;
    for (unsigned phase=0;phase<3;phase++)
        s->ccr[phase]=lroundf(s->pwm_period*(.5f-uq/s->vdc*sinf(angle-phase*2.0943951f)));
}

static void test_generic_motor(void) {
    const unsigned poles[] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,28};
    for (unsigned i=0;i<sizeof poles/sizeof poles[0];++i) {
        tParameter p={.motor_polepairs=poles[i],.rotor_enc=i%2 ? ENC_SINCOS : ENC_SPI,
            .motor_rated_current=.75f,.velocity_limit=500,.motor_rs=.077f,
            .motor_ld=.003f,.motor_lq=.0032f,.dclkp=1,.dclki=1,.qclkp=1,.qclki=1};
        assert(psif_motor_valid(&p,true));
        tPsifLiveConfig cfg=psif_live_config(&p,170000000,1,12,30,4);
        float scale = fminf(1.f, poles[i]/14.f);
        assert(psif_stage_target_e(true,3,poles[i])==300.f);
#ifdef XDR_PSIF_MID_SPEED
        assert(fabsf(psif_stage_target_e(false,3,poles[i])-fminf(315.f,400.f*scale))<.001f);
#else
        assert(fabsf(psif_stage_target_e(false,3,poles[i])-300.f*scale)<.001f);
#endif
        assert(cfg.iq_cap==.75f && cfg.current_limit==4);
        tPsifLive c;
        psif_live_init(&c,&cfg);
        float angle=0;
        for (unsigned ms=0;ms<30000 && c.state==PSIF_LIVE_RUNNING;++ms) {
            float w=psif_target_e(&c);
            tPsifSample s=frame(ms,w,0);
            angle=remainderf(angle+w*.001f/poles[i],6.283185307f);
            s.mechanical_angle=angle;
            if (poles[i]<7) rotating_pwm(&s,angle*poles[i],w*.0091f);
            psif_live_update(&c,&s,true,.5f);
        }
        assert(c.state==PSIF_LIVE_CANDIDATE);
        tParameter settings=p;
        psif_live_apply(&c,&p,&settings);
        assert(c.state==PSIF_LIVE_APPLIED && fabsf(p.motor_psif-.0091f)<.00005f);
        assert(fabsf(p.motor_ke-1.5f*poles[i]*p.motor_psif)<1e-6f);
        p.velocity_limit=.1f;
        cfg=psif_live_config(&p,170000000,1,12,30,4);
        assert(cfg.overspeed_e==375.f);
        psif_live_init(&c,&cfg);
        assert(psif_target_e(&c)==psif_stage_target_e(false,0,poles[i]));
        p.motor_polepairs=0;
        assert(!psif_motor_valid(&p,true));
    }
}

#ifdef XDR_PSIF_MID_SPEED
static void test_low_flux_ramp(void) {
    tPsifLiveConfig cfg=config(1);
    cfg.pole_pairs=7;
    cfg.overspeed_e=375.f;
    cfg.measurement.rs=.19117f;
    tPsifLive c;
    psif_live_init(&c,&cfg);
    float angle=0, w=0;
    const float psi=.00069f;
    for (unsigned ms=0;ms<24000 && c.state==PSIF_LIVE_RUNNING;ms++) {
        w=fminf(psif_target_e(&c),w+.18f*psif_speed_scale(cfg.pole_pairs));
        tPsifSample s=frame(ms,w,.2f);
        angle=remainderf(angle+w*.001f/7.f,6.283185307f);
        s.mechanical_angle=angle;
        s.vdc=24.47f;
        s.pwm_period=s.peak_to_valley_ticks=4249;
        float uq=w*psi+cfg.measurement.rs*s.iq;
        rotating_pwm(&s,angle*7.f,uq);
        psif_live_update(&c,&s,true,.2f);
    }
    assert(c.state==PSIF_LIVE_CANDIDATE && c.stage==2);
    assert(fabsf(c.replay.psi_wb-psi)<.01f*psi);
    printf("7 pairs: %.6f mWb, %u windows\n",1000.f*c.replay.psi_wb,c.replay.count);
    psif_live_init(&c,&cfg);
    tPsifSample spike=frame(0,389.716f,0);
    assert(psif_live_update(&c,&spike,true,.2f)==PSIF_LIVE_PROTECTION);
}
#endif

int main(int argc, char **argv) {
#ifdef XDR_PSIF_MID_SPEED
    test_low_flux_ramp();
#endif
    test_generic_motor();
    test_flux_and_torque_constant();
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





