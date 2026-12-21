#include "af_monitor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void submit(unsigned k,float rs) {
    float theta=.007f*k;
    float v=140.f*.000664f;
    tAfPacket p={
        .boost={1,5,1,2,12,30,70,false,false},.margin=534,
        .ld=19e-6f,.config={rs,26.69e-6f,.000664f,17000},
        .sample={.sequence=k,.pwm_sequence=k,.current_tick=k*8500,.bus_tick=k*8500,
            .compare={2125,2125,2125},.period=4249,.bus=24,.valid=true,
            .correction={-v*sinf(theta),v*cosf(theta)}},
        .encoder_angle=atan2f(sinf(theta),cosf(theta))
    };
    af_monitor_submit(&p);
}

int main(void) {
    for(unsigned k=0;k<10000;k++) {
        submit(k,.19f);
        if(k%4==3) af_monitor_poll();
    }
    assert(af_telemetry.result.status==AF_TRACKING && fabsf(af_telemetry.encoder_error)<.01f);
    assert(af_telemetry.injection_room && af_telemetry.candidate_pulse.beta==-.25f);
    assert(af_telemetry.source==SOURCE_SMO && isfinite(af_telemetry.selected_angle));
    assert(af_telemetry.paired && fabsf(af_telemetry.flux_minus_sliding)<.01f);
    assert(af_telemetry.candidate_id==.5f && af_telemetry.modes[DP_BASE]==10000);
    assert(af_telemetry.version==20000 && !af_telemetry.losses);
    for(unsigned k=10000;k<10017;k++) submit(k,.19f);
    af_monitor_poll();
    assert(!af_telemetry.injection_room && af_telemetry.source==SOURCE_NONE);
    assert(isnan(af_telemetry.selected_angle));
    assert(af_telemetry.sliding_losses==1 && isnan(af_telemetry.sliding_error));
    assert(!af_telemetry.candidate_id && isnan(af_telemetry.flux_minus_sliding));
    assert(af_telemetry.dropped==1 && af_telemetry.losses==1);
    assert(af_telemetry.result.status==AF_GAP && isnan(af_telemetry.encoder_error));
    for(unsigned k=10017;k<20017;k++) {
        submit(k,.19f);
        af_monitor_poll();
    }
    assert(af_telemetry.result.status==AF_TRACKING);
    for(unsigned k=20017;k<20025;k++) submit(k,.21f);
    af_monitor_poll();
    assert(af_telemetry.sequence==20020 && af_telemetry.losses==2);
    assert(af_telemetry.result.status==AF_WARMING && isnan(af_telemetry.result.angle));
    af_monitor_poll();
    assert(af_telemetry.sequence==20024 && af_telemetry.processed==20009);
    assert(af_telemetry.version==2*af_telemetry.processed);
    puts("AF monitor PASS");
}
