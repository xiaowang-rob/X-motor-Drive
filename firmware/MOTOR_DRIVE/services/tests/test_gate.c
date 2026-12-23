// Native fault injection. Real gate, PWM and current sampling logic, mock peripherals.
#include "gate_drv.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static bool output, fresh;
static float bus;
static uint8_t temperature;
static unsigned callbacks, depth;

uint32_t bsp_critical_enter(void) { return depth++; }
void bsp_critical_exit(uint32_t token) { assert(depth == token + 1); depth = token; }
void PM_error_Callback(eFault fault) {
    assert(depth && !output && fault != FAULT_NONE);
    ++callbacks;
}

static void enable(void *dev, bool on) { (void)dev; output = on; }
static bool read_vt(void *dev, float *v, uint8_t *t) {
    (void)dev;
    *v = bus;
    *t = temperature;
    return fresh;
}
static const tSampleOps adc = {.get_vt=read_vt};
static const tSampleDevHandle sensor = {.ops=&adc};
static const tPwmOps pwm = {.enable=enable};
static const tPwmDevHandle bridge = {.ops=&pwm};
const tSampleDevHandle *Get_MCU_ADCHandle(void) { return &sensor; }
const tPwmDevHandle *Get_MCU_PWMHandle(void) { return &bridge; }

static const tParameter limits = {
    .motor_rated_current=5, .motor_max_current=8,
    .undervoltage_threshold=12, .overvoltage_threshold=30, .overtemp_threshold=80
};

static bool capture(tGateDrv *g, uint32_t word) {
    return gd_capture_current(g,(tCurrentFrame){FRAME_VALID,g->sp.scheduled,word});
}

static void start(tGateDrv *g) {
    *g = (tGateDrv){.ready=true, .pd.handle=&bridge, .sp={
        .handle=&sensor,.zero={2048,2048,2048,2048},.zero_ready=true,
        .zero_mask=15,.amps_per_count=.125f}};
    fresh=true;
    temperature=25;
    bus=16;
    gd_configure(g,&limits);
    gd_loop_task(g,0);
    assert(!gd_can_enable(g));
    assert(capture(g,0x08000800));
    gd_pwmenable(g,true);
    assert(output && g->enable && !gd_clear_fault(g));
}

static void recover(tGateDrv *g, eFault fault) {
    assert(!output && !g->enable && g->fault==fault && !depth);
    unsigned n=callbacks;
    gd_trip(g,FAULT_OVERTEMP);
    assert(n==callbacks && g->fault==fault && !gd_clear_fault(g));
    gd_pwmenable(g,true);
    assert(!output);
    bus=16; temperature=25; fresh=true;
    gd_loop_task(g,0);
    assert(!gd_clear_fault(g));
    assert(capture(g,0x08000800));
    assert(gd_clear_fault(g) && gd_can_enable(g) && !output);
}

int main(void) {
    tGateDrv g;
    start(&g);
    assert(gd_startup_hold(&g));
    // In-flight frame, two post-enable transients, then fresh feedback.
    assert(capture(&g,0x08000800) && gd_startup_hold(&g));
    assert(capture(&g,0x08140814) && gd_startup_hold(&g));
    assert(g.sp.cur[1]==5.f && output);
    assert(capture(&g,0x08000800) && gd_startup_hold(&g));
    assert(capture(&g,0x08000800) && !gd_startup_hold(&g));
    gd_pwmenable(&g,false);
    assert(!output && !g.startup_pending);
    gd_pwmenable(&g,true);
    assert(gd_startup_hold(&g) && capture(&g,0x08000800));
    assert(!capture(&g,0x08210821) && !g.startup_pending);
    recover(&g,FAULT_OVERCURRENT);
    assert(gd_limits_valid(&limits));
    tParameter invalid[] = {limits,limits,limits,limits,limits,limits,limits,limits};
    invalid[0].motor_rated_current=0;
    invalid[1].motor_max_current=4.99f;
    invalid[2].motor_max_current=INFINITY;
    invalid[3].undervoltage_threshold=11.99f;
    invalid[4].overvoltage_threshold=30.01f;
    invalid[5].undervoltage_threshold=30;
    invalid[6].overtemp_threshold=81;
    invalid[7].overvoltage_threshold=NAN;
    for(unsigned i=0;i<sizeof invalid/sizeof *invalid;i++)
        assert(!gd_limits_valid(&invalid[i]));
    start(&g);
    gd_pwmenable(&g,false);
    fresh=false;
    gd_loop_task(&g,0);
    assert(!gd_can_enable(&g) && !g.fault && g.Temp==255);
    fresh=true;
    gd_loop_task(&g,0);
    assert(gd_can_enable(&g) && !output && g.Temp==25);
    const struct {float v, current; uint8_t temp; bool valid; eFault fault;} tests[] = {
        {12,8,80,true,FAULT_NONE},{30,-8,80,true,FAULT_NONE},
        {11.99f,0,25,true,FAULT_UNDERVOLTAGE},{30.01f,0,25,true,FAULT_OVERVOLTAGE},
        {16,0,81,true,FAULT_OVERTEMP},{16,8.01f,25,true,FAULT_OVERCURRENT},
        {16,-8.01f,25,true,FAULT_OVERCURRENT},{16,NAN,25,true,FAULT_OVERCURRENT},
        {16,0,25,false,FAULT_VT_SAMPLE},{NAN,0,25,true,FAULT_VT_SAMPLE},
        {INFINITY,0,25,true,FAULT_VT_SAMPLE}
    };
    for(unsigned i=0;i<sizeof tests/sizeof *tests;i++){
        start(&g);
        bus=tests[i].v; temperature=tests[i].temp; fresh=tests[i].valid;
        gd_loop_task(&g,tests[i].current);
        if(tests[i].fault) recover(&g,tests[i].fault);
        else { assert(output && !g.fault); gd_pwmenable(&g,false); }
    }
    for(unsigned pair=0;pair<3;pair++){
        const uint32_t bad[]={0x08000000,0x00000800,0x08000fff,0x0fff0800,
                              0x080007bf,0x08410800,0x08210821};
        for(unsigned i=0;i<sizeof bad/sizeof *bad;i++){
            start(&g);
            g.sp.scheduled=pair;
            assert(!capture(&g,bad[i]));
            recover(&g,i<4 ? FAULT_CURRENT_SAMPLE : FAULT_OVERCURRENT);
        }
    }
    start(&g);
    tCurrentFrame missing={.status=FRAME_MISSING};
    assert(!gd_capture_current(&g,missing) && output);
    assert(g.startup_pending==4);
    assert(capture(&g,0x08000800) && !g.sp.misses);
    assert(!gd_capture_current(&g,missing) && output);
    assert(!gd_capture_current(&g,missing));
    recover(&g,FAULT_CURRENT_SAMPLE);
    start(&g);
    assert(!gd_capture_current(&g,(tCurrentFrame){FRAME_VALID,PAIR_UV,0x08000800}));
    recover(&g,FAULT_CURRENT_SAMPLE);
    start(&g);
    tPwmFrame bad_pwm=gd_prepare_voltage(&g,&(tPwm){.vbus=16,.voltage.alpha=NAN},NULL);
    gd_commit_pwm(&g,&bad_pwm);
    recover(&g,FAULT_OBS_RUN);
    assert(callbacks==34);
    printf("%u fault latches and recoveries passed\n",callbacks);
}
