// Included by app_main.c only for the opt-in diagnostic build.
#pragma once
#include "af_monitor.h"
#include <math.h>
_Static_assert(PWM_FREQ==20000,"Active flux requires 20 kHz");
static tAfPacket af_pending;
static bool af_armed;

static bool af_running(void) {
    return gate_drv.enable && gate_drv.fault==FAULT_NONE && motor.pwm.enabled &&
        motor.mode>=MOTOR_CURRENT_MODE && motor.mode<=MOTOR_MIT_MODE;
}

static void af_peak(void) {
    if(!af_running()) return;
    af_armed=true;
    tAfSample *s=&af_pending.sample;
    s->pwm_sequence=gate_drv.sp.sequence+1u;
    s->current_tick=pwm_timing.control_start-pwm_timing.peak_delay;
    s->period=gate_drv.pwm_arr;
    memcpy(s->compare,gate_drv.applied.compare,sizeof s->compare);
    s->valid=SystemCoreClock==170000000u && bsp_adc_psif_vdc(&s->bus,&s->bus_tick);
    // No calibrated voltage-loss model yet. Retain raw applied duty.
    s->correction=(tAb){0};
    af_pending.config=(tAfConfig){motor.param.motor_rs,motor.param.motor_lq,
        motor.param.motor_psif,340000u};
    af_pending.ld=motor.param.motor_ld;
    const tCtrl *c=&motor.ctrl;
    af_pending.boost=(tBoostInput){c->iref.q,c->imax,c->voltage.d,c->voltage.q,
        c->voltage_limit,gate_drv.Temp,gate_drv.max_temp,c->fw_enable || c->iref.d<0,c->saturated};
    af_pending.margin=CUR_HALF_TICKS+(unsigned)((GATE_T_DIED+GATE_T_NOISE)*170000000.f+1.f);
    uint32_t age=s->current_tick-enc_manager.raw_sample.ts_us*170u;
    af_pending.encoder_angle=enc_manager.raw_sample.referenced && age<=170000u ?
        sensor_electrical_angle(&motor.sensor,enc_manager.theta_r,(float)age/170000000.f) : NAN;
}

static void af_valley(bool valid) {
    static bool streaming;
    if(!af_armed && !streaming) return;
    tAfSample *s=&af_pending.sample;
    s->sequence=gate_drv.sp.sequence;
    uint32_t half=DWT->CYCCNT-TIM1->CNT-s->current_tick;
    s->valid=af_armed && s->valid && valid && af_running() &&
        half>=s->period-s->period/4u && half<=s->period+s->period/4u &&
        !memcmp(s->compare,gate_drv.sampled.compare,sizeof s->compare);
    s->current=(tAb){gate_drv.sp.cur[0],
        (gate_drv.sp.cur[1]-gate_drv.sp.cur[2])*MATH_INSQRT3};
    af_monitor_submit(&af_pending);
    streaming=af_armed;
    af_armed=false;
}
