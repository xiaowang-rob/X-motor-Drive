#include "mc_psif_live.h"
#include "mc_psif.h"
#include <assert.h>
#include <stdio.h>

enum scenario { IDEAL, RS, BUS, DELAY, DEADTIME, OFFSET, COMBINED, CORRECTED };
static const float flux = .0091f;

// Synthetic steady-state q axis, sampled at theta=0. Reconstruct via actual CCR code.
// Dead-time term is an assumed effective q drop, not a measured inverter curve.
static float sweep(int dir, enum scenario mode) {
    tParameter p = {.motor_rs=.07519174f, .motor_ld=8.9025e-6f, .motor_lq=8.9025e-6f,
                    .motor_rated_current=5.f};
    tPsifLiveConfig cfg = psif_live_config(&p,170000000,dir,12,30,6);
    assert(cfg.min_vdc==12 && cfg.max_vdc==30 && cfg.direction==dir);
    const int all = mode == COMBINED;
    if (all || mode == RS) cfg.measurement.rs = .09014171f;
    tPsifReplay r;
    psif_replay_reset(&r,dir);
    for (int k=1;k<=4;k++) {
        float x=(k-1)/3.f, w=dir*75.f*k, iq=dir*(.1f+.5f*x);
        float drop=(mode==DEADTIME || mode>=COMBINED) ? dir*16.f*20000.f*(100e-9f+75e-9f*x) : 0;
        float offset=(mode==OFFSET || mode>=COMBINED) ? .030f*x : 0;
        float uq=w*flux+p.motor_rs*iq+drop+offset;
        float ud=-w*p.motor_lq*iq;
        tPsifSample s={.current_frame=1,.paired_frame=1,.peak_to_valley_ticks=4249,
            .pwm_period=4249,.vdc=(all || mode==BUS)?16.16f:16.f,.iq=iq,.electrical_speed=w,
            .electrical_angle=(all || mode==DELAY)?-w*.0005f:0,
            .inverter_q_correction=mode==CORRECTED ? -drop:0};
        float phase[]={ud,-.5f*ud+.8660254f*uq,-.5f*ud-.8660254f*uq};
        for(int j=0;j<3;j++) s.ccr[j]=lroundf((.5f+phase[j]/16.f)*s.pwm_period);
        float q;
        assert(psif_sample_evaluate(&cfg.measurement,&s,&q)==PSIF_SAMPLE_VALID);
        for(int n=1;n<=3;n++)
            psif_replay_window(&r,k,n,k,((k-1)*5+n)*200000U,true,w,q);
    }
    assert(r.status==PSIF_REPLAY_CANDIDATE);
    return (r.psi_wb/flux-1)*100;
}

int main(void) {
    tTune_psif_ctx c;
    tune_psif_init(&c,(tTune_psif_cfg){.rs_known=.075f,.vel_low=5,.vel_high=20,
        .num_points=4,.steady_ticks=1,.sample_ticks=3,.timeout_ticks=10,
        .vel_band=.1f,.fit_max_mse=.0025f,.pole_pairs=14});
    for(int k=1;k<=4;k++)
        for(int i=0;i<4;i++) tune_psif_update(&c,flux*14*5*k,0,5*k);
    assert(c.state==TO_DONE && fabsf(c.out.ke-.1274f)<1e-5f && fabsf(c.out.kt-.1911f)<1e-5f);
    for(int i=IDEAL;i<=CORRECTED;i++) {
        float a=sweep(1,i), b=sweep(-1,i), mean=(a+b)*.5f;
        printf("case %d forward %+.3f reverse %+.3f mean %+.3f percent\n",i,a,b,mean);
        if(i==IDEAL || i==CORRECTED || i==OFFSET) assert(fabsf(mean)<.25f);
        if(i==RS || i==DELAY) assert(mean<-.2f);
        if(i==DEADTIME || i==BUS) assert(mean>.7f);
        if(i==OFFSET) assert(a>1 && b< -1);
    }
}
