#include "mc_psif_live.h"
#include <assert.h>
#include <stdio.h>

static tPsifLiveConfig config(int direction) {
    return (tPsifLiveConfig){
        .measurement={.rs=.077f,.ld=.003f,.lq=.0032f,.max_id=.06f,
                      .max_diq_dt=2.f,.max_vdc_age=850000,.max_angle_age=170000},
        .dwt_hz=170000000,.current_limit=1.2f,.iq_max=.9f,.overspeed_e=400,
        .min_vdc=15,.max_vdc=30,.max_acceleration=35,.stage_timeout_ms=7500,
        .direction=direction
    };
}

static tPsifSample frame(uint32_t tick, float speed, float iq) {
    const float uq = speed*.0091f + .077f*iq;
    const int half = (int)lroundf(uq*4000.f*1.7320508076f/48.f);
    return (tPsifSample){
        .current_frame=tick+1,.paired_frame=tick+1,.current_pwm_epoch=tick+1,
        .voltage_pwm_epoch=tick+1,.current_dwt=UINT32_MAX-1000000U+tick*170000U,
        .vdc_dwt=UINT32_MAX-1000200U+tick*170000U,
        .angle_dwt=UINT32_MAX-1000100U+tick*170000U,
        .ccr={2000,2000+half,2000-half},.pwm_period=4000,
        .vdc=24,.electrical_speed=speed,.iq=iq
    };
}

int main(void) {
    for (int direction=-1;direction<=1;direction+=2) {
        tPsifLive c;
        tPsifLiveConfig cfg=config(direction);
        psif_live_init(&c,&cfg);
        float speed=0;
        for (uint32_t tick=0;tick<30000 && c.state==PSIF_LIVE_RUNNING;++tick) {
            float iq=c.iq_request;
            /* 4219 nominal inertia and viscous friction, ideal current tracking. */
            speed += .001f*(7.f*.09555f*iq - .00001f*speed)/.00004f;
            tPsifSample s=frame(tick,speed,iq);
            psif_live_update(&c,&s,true,fabsf(iq));
        }
        printf("direction=%d state=%d stage=%u accepted=%u psi=%.9f time_ms=%lu\n",
               direction,c.state,c.stage,c.replay.count,c.replay.psi_wb,
               (unsigned long)c.elapsed_us/1000);
        assert(c.state==PSIF_LIVE_CANDIDATE && c.replay.count==12);
        assert(c.iq_request==0 && fabsf(c.replay.psi_wb-.0091f)<.00003f);
    }

    for (int high=0; high<=2; ++high) {
        tPsifLive breakaway;
        tPsifLiveConfig cfg=config(1);
        cfg.current_limit=high==2 ? 22.f : high ? 1.9f : cfg.current_limit;
        cfg.iq_max=high==2 ? 20.f : high ? 1.5f : cfg.iq_max;
        psif_live_init(&breakaway,&cfg);
        float speed=0, max_speed=0;
        bool moving=false, released=false;
        for (uint32_t tick=0;tick<16000 && breakaway.state==PSIF_LIVE_RUNNING;++tick) {
            float iq=breakaway.iq_request;
            moving = moving || iq>=(high==2 ? 2.4f : high ? 1.24f : .84f);
            if (moving)
                speed += .001f*(7.f*(.09555f*iq-.005f)-.00001f*speed)/.00004f;
            if (breakaway.stage==0)
                max_speed=fmaxf(speed,max_speed);
            tPsifSample s=frame(tick,speed,iq);
            psif_live_update(&breakaway,&s,true,fabsf(iq));
            released=released || breakaway.release_us>0;
        }
        printf("ASSUMED stiction: released=%u first_stage_peak=%.3f state=%d windows=%u\n",
               (unsigned)released,max_speed,breakaway.state,breakaway.replay.count);
        printf("final speed %.3f accel %.3f stable %lu\n",speed,breakaway.acceleration,(unsigned long)breakaway.stable_us);
        assert(released && max_speed<150.f && breakaway.replay.count==12);
    }
    tPsifLive c;
    tPsifLiveConfig cfg=config(1);
    tPsifSample s=frame(0,0,0);
    psif_live_init(&c,&cfg);
    assert(psif_live_update(&c,&s,true,1.21f)==PSIF_LIVE_PROTECTION && c.iq_request==0);
    psif_live_init(&c,&cfg);
    assert(psif_live_update(&c,&s,true,0)==PSIF_LIVE_RUNNING);
    assert(psif_live_update(&c,&s,true,0)==PSIF_LIVE_FEEDBACK && c.iq_request==0);
    psif_live_init(&c,&cfg);
    s.voltage_pwm_epoch++;
    assert(psif_live_update(&c,&s,true,0)==PSIF_LIVE_FEEDBACK);
    psif_live_init(&c,&cfg);
    psif_live_abort(&c);
    assert(c.state==PSIF_LIVE_ABORTED && c.iq_request==0);

    cfg.stage_timeout_ms=1000;
    psif_live_init(&c,&cfg);
    for (uint32_t tick=0;tick<=1000;++tick) {
        tPsifSample stalled=frame(tick,0,0);
        psif_live_update(&c,&stalled,true,0);
    }

    assert(c.state==PSIF_LIVE_TIMEOUT && c.iq_request==0);
    return 0;
}





