#include "mc_psif_sample.h"
#include "mc_psif_replay.h"
#include <assert.h>

int main(void) {
    tPsifSampleConfig cfg = {.rs=.077f,.ld=.003f,.lq=.0032f,.max_id=.1f,
        .max_diq_dt=1.f,.max_vdc_age=100,.max_angle_age=100};
    for (int dir=-1; dir<=1; dir+=2) {
        tPsifReplay replay;
        psif_replay_reset(&replay, dir);
        for (uint8_t stage=1; stage<=4; ++stage) {
            float speed=dir*75.0f*stage;
            unsigned span=(unsigned)lroundf(fabsf(speed)*.0091f*4000.0f*1.7320508076f/24.0f);
            tPsifSample sample={.current_frame=1,.paired_frame=1,.current_pwm_epoch=8,
                .voltage_pwm_epoch=8,.current_dwt=21,.vdc_dwt=UINT32_MAX-19,.angle_dwt=18,
                .ccr={2000,2000+dir*(int)span/2,2000-dir*(int)span/2},.pwm_period=4000,
                .vdc=24,.electrical_speed=speed};
            for (uint8_t ordinal=1;ordinal<=3;++ordinal) {
                float q;
                assert(psif_sample_evaluate(&cfg,&sample,&q)==PSIF_SAMPLE_VALID);
                psif_replay_window(&replay,stage,ordinal,stage,
                    ((stage-1)*5U+ordinal)*200000U,true,speed,q);
            }
            float q;
            sample.voltage_pwm_epoch=7;
            assert(psif_sample_evaluate(&cfg,&sample,&q)==PSIF_SAMPLE_IDENTITY && isnan(q));
            sample.voltage_pwm_epoch=8;
            sample.vdc_dwt=22;
            assert(psif_sample_evaluate(&cfg,&sample,&q)==PSIF_SAMPLE_STALE);
            sample.vdc_dwt=10;
            sample.diq_dt=2;
            assert(psif_sample_evaluate(&cfg,&sample,&q)==PSIF_SAMPLE_UNSTEADY);
            sample.diq_dt=0;
            sample.vdc=0;
            assert(psif_sample_evaluate(&cfg,&sample,&q)==PSIF_SAMPLE_INVALID);
        }
        assert(replay.status==PSIF_REPLAY_CANDIDATE);
        assert(fabsf(replay.psi_wb-.0091f)<.00003f);
    }
    return 0;
}
