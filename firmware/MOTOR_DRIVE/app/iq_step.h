#pragma once
#include "mc_motor.h"
#include <math.h>
#include "bsp_math.h"

// Requests 10..17 select +/- 0.25, 0.5, 1, 2 A in pairs. Legacy 1 = +1 A, 2 = cancel.
// Never enable PWM here. Only the TIM1 callbacks own the capture state.
enum { STEP_IDLE, STEP_RUNNING, STEP_DONE, STEP_REJECTED, STEP_ABORTED, STEP_MISSED };
enum { STEP_ROWS=200, STEP_ON=30, STEP_OFF=110 };
// 20/21: fixed +d/-d voltage scan, 1 ms zero on either side of nine 2 ms levels.
enum { SCAN_LEAD=20, SCAN_HOLD=40, SCAN_ROWS=2*SCAN_LEAD+9*SCAN_HOLD };
typedef struct {
    float id_ref, iq_ref, id, iq, ud, uq, theta_e, velocity, vbus;
    float iu, iv, iw;
    uint16_t sampled[3], period, preload[3], sector;
} tStepRow;

static volatile struct {
    uint32_t request, state, count;
    tStepRow rows[SCAN_ROWS];
    uint32_t raw[SCAN_ROWS]; // ADC1 low, ADC2 high, same valley as sampled[]
    uint8_t pair[SCAN_ROWS];
} iq_step __attribute__((used));

static void step_stop(tMotorCtrl *m, unsigned reason) {
    iq_step.request=0;
    if (iq_step.state==STEP_RUNNING) {
        motor_stop(m);
        iq_step.state=reason;
    }
}

static float step_target, scan_angle, scan_voltage;
static bool scanning;
static unsigned fixed_request;
#if XDR_STEP_FF
static unsigned step_variant;
#endif

static bool step_scan_request(unsigned request) {
    return request==20 || request==21 || request==22 || request==23;
}

// 22/23 replay the modal F2/F3 -0.5 A preloads, including their common mode.
// Only the original 20 kHz board and sector 3 are supported.
static bool step_fixed_frame(tPwmFrame *frame) {
    if (!fixed_request || !scanning || iq_step.state!=STEP_RUNNING)
        return false;
    unsigned n=iq_step.count;
    if (n<STEP_ON || n>=STEP_OFF)
        return false;
    *frame = fixed_request==22 ? (tPwmFrame){{2088,2169,2126},3}
                               : (tPwmFrame){{2080,2177,2110},3};
    return true;
}
#if XDR_COMP_TRIAL
// 100..131: four adjacent requests per level, A/B/C/D. Latch once per pulse.
// 200..231: same eight levels, four reference-current profiles D1..D4.
// 300..331: V3.7 reference-current profiles E1..E4.
#include "comp_trial.h"
enum { STEP_RAW_BASE, STEP_RAW_TRIAL, STEP_FILTERED, STEP_REFERENCE,
       STEP_D1, STEP_D2, STEP_D3, STEP_D4, STEP_E1, STEP_E2, STEP_E3, STEP_E4,
       STEP_F1, STEP_F2, STEP_F3, STEP_F4 };
// 400..431: fixed E3. Only the live q controller changes; ctrl_configure
// reconstructs both axes from the unchanged parameters on every restart.
static float step_feed_v;
static unsigned step_source;
static unsigned step_profile(void) {
    if (step_source>=STEP_F1) return COMP_E3;
    if (step_source>=STEP_D1) return COMP_D1+step_source-STEP_D1;
    return step_source==STEP_RAW_BASE ? COMP_BASE : COMP_D2;
}
static const float *step_phases(const tMotorCtrl *m, float out[3]) {
    if (step_source<=STEP_RAW_TRIAL) return m->sensor.is;
    const tDq i=step_source==STEP_FILTERED ? m->sensor.i_dq : m->ctrl.iref;
    float alpha=i.d*m->sensor.cos-i.q*m->sensor.sin;
    float beta=i.d*m->sensor.sin+i.q*m->sensor.cos;
    out[0]=alpha;
    out[1]=-0.5f*alpha+MATH_SQRT3_2*beta;
    out[2]=-0.5f*alpha-MATH_SQRT3_2*beta;
    return out;
}
#endif

static bool scan_ready(const tMotorCtrl *m) {
    const float bound = fixed_request ? 1.2f : 2.5f;
    return m->mode==MOTOR_OPENLOOP && m->pwm.enabled && !m->value_pending &&
           !m->motion.cfg.config.openloop_speed_control && m->rl.state!=MOTOR_RL_RUNNING &&
           m->enc_current.target==0 && m->param.motor_rated_current>=2.5f &&
           m->sensor.encoder_enabled && m->sensor.seeded && m->vbus>15 && m->vbus<17 &&
           fabsf(m->sensor.rotor.vel)<2 && isfinite(m->sensor.rotor.theta_e) &&
           fabsf(m->sensor.is[0])<bound && fabsf(m->sensor.is[1])<bound && fabsf(m->sensor.is[2])<bound;
}

static void scan_before(tMotorCtrl *m, unsigned request, bool valid) {
    if (iq_step.state!=STEP_RUNNING) {
        iq_step.count=0;
        fixed_request=request>=22 ? request : 0;
        if (!valid || !scan_ready(m) || m->motion.ref.openloop_duty!=0 ||
            !(fabsf(m->sensor.i_dq.d)<0.3f && fabsf(m->sensor.i_dq.q)<0.3f)) {
            iq_step.state=STEP_REJECTED;
            return;
        }
        scanning=true;
        scan_angle=m->sensor.rotor.theta_e;
        step_target=request==20 ? 1.0f : -1.0f;
        iq_step.state=STEP_RUNNING;
    }
    if (!valid || request==2 || !scan_ready(m)) {
        step_stop(m,valid ? STEP_ABORTED : STEP_MISSED);
        return;
    }
    unsigned n=iq_step.count;
    if (fixed_request) {
        // Keep the reference neutral outside the bounded replay. Park at initial rotor angle.
        scan_voltage=0;
        m->motion.phase=scan_angle;
        m->motion.ref.openloop_duty=0;
        return;
    }
    unsigned level=(n>=SCAN_LEAD && n<SCAN_ROWS-SCAN_LEAD) ? 1+(n-SCAN_LEAD)/SCAN_HOLD : 0;
    scan_voltage=step_target*0.04f*level;
    m->motion.phase=MATH_ANGLE_2PI(scan_angle+(step_target<0 ? MATH_PI : 0));
    m->motion.ref.openloop_duty=fabsf(scan_voltage)*MATH_SQRT3/m->vbus;
}

static bool step_ready(const tMotorCtrl *m) {
    return fabsf(m->sensor.is[0])<2.5f && fabsf(m->sensor.is[1])<2.5f &&
           fabsf(m->sensor.is[2])<2.5f &&
           m->mode==MOTOR_CURRENT_MODE && m->pwm.enabled && !m->value_pending &&
           !m->motion.cfg.config.torque_control && m->ctrl.q_limit>=fabsf(step_target) &&
           m->timing.medium_div==10 && fabsf(m->sensor.rotor.vel)<2.0f &&
           fabsf(m->sensor.i_dq.d)<1.0f && fabsf(m->sensor.i_dq.q)<fabsf(step_target)+1.0f;
}

static void step_before(tMotorCtrl *m, bool valid) {
    unsigned request=iq_step.request;
    if (request) iq_step.request=0;
    if (iq_step.state==STEP_RUNNING ? scanning : step_scan_request(request)) {
        scan_before(m,request,valid);
        return;
    }
    if (iq_step.state!=STEP_RUNNING) {
#if !XDR_STEP_FF
        static const float levels[]={0.25f,-0.25f,0.5f,-0.5f,1,-1,2,-2};
#endif
#if XDR_COMP_TRIAL
        unsigned source=STEP_RAW_TRIAL;
        if (request>=400 && request<432) {
            source=STEP_F1+(request-400)%4;
            request=10+(request-400)/4;
        } else if (request>=300 && request<332) {
            source=STEP_E1+(request-300)%4;
            request=10+(request-300)/4;
        } else if (request>=200 && request<232) {
            source=STEP_D1+(request-200)%4;
            request=10+(request-200)/4;
        } else if (request>=100 && request<132) {
            source=(request-100)%4;
            request=10+(request-100)/4;
        }
#endif
#if XDR_STEP_FF
        // 500..523: +/-0.25, 0.5, 0.75, 1 A, three variants per target.
        if (request<500 || request>=524) return;
        step_variant=(request-500)%3;
        unsigned index=(request-500)/3;
        step_target=(index&1U ? -.25f : .25f)*(1U+index/2U);
#else
        if (request==1) request=14;
        if (request<10 || request>17) return;
#if XDR_COMP_TRIAL
        step_source=source;
#endif
        step_target=levels[request-10];
#endif
        scanning=false;
        fixed_request=0;
        iq_step.count=0;
        if (!valid || !step_ready(m) || m->motion.ref.iq!=0 || m->ctrl.iref.q!=0 ||
            !(fabsf(m->sensor.i_dq.q)<0.3f && fabsf(m->sensor.i_dq.d)<0.3f)) {
            iq_step.state=STEP_REJECTED;
            return;
        }
#if XDR_COMP_TRIAL
        if (source>=STEP_F2) {
            m->ctrl.iq.kp *= 1.25f;
            m->ctrl.iq.ki_dt *= 1.10f;
        }
        if (source>=STEP_F3) {
            float gain = source==STEP_F3 ? 1.5f : 2.0f;
            float v = gain*m->param.motor_rs*(fabsf(step_target)-0.25f);
            step_feed_v = copysignf(MATH_CLAMP(v,0.0f,0.10f),step_target);
        }
#endif
        iq_step.state=STEP_RUNNING;
    }
    if (!valid || request==2 || !step_ready(m)) {
        step_stop(m,valid ? STEP_ABORTED : STEP_MISSED);
        return;
    }
#if XDR_COMP_TRIAL
    // Use the consumed reference, not the mailbox, on both edges.
    if (step_source>=STEP_F3)
        m->ctrl.voltage_compensation.q = m->motion.ref.iq==step_target ? step_feed_v : 0.0f;
#endif
    // Post once per edge in the motion slot. ctrl_step sees it next tick.
    unsigned n=iq_step.count;
    if (m->medium_slot==MC_SLOT_MOTION &&
        ((n>=STEP_ON && n<STEP_ON+10) || (n>=STEP_OFF && n<STEP_OFF+10))) {
        tCmdValue cmd={.mode=MOTOR_CURRENT_MODE,.value.current=n<STEP_OFF ? step_target : 0.0f};
        if (!motor_cmd_set(m,&cmd)) step_stop(m,STEP_ABORTED);
    }
}

static void step_after(tMotorCtrl *m, const uint16_t sampled[3], uint16_t period,
                       uint16_t u, uint16_t v, uint16_t w, uint16_t sector) {
    if (iq_step.state!=STEP_RUNNING) return;
    if (scanning ? !scan_ready(m) : (!step_ready(m) || m->ctrl.saturated)) {
        step_stop(m,STEP_ABORTED);
        return;
    }
    unsigned n=iq_step.count;
    iq_step.rows[n]=(tStepRow){
        m->ctrl.iref.d,m->ctrl.iref.q,m->sensor.i_dq.d,m->sensor.i_dq.q,
        // Scan rows repurpose ud/uq for signed requested volts and initial electrical angle.
        scanning ? scan_voltage : m->ctrl.voltage.d,scanning ? scan_angle : m->ctrl.voltage.q,
        m->sensor.rotor.theta_e,m->sensor.rotor.vel,m->vbus,
        m->sensor.is[0],m->sensor.is[1],m->sensor.is[2],
        {sampled[0],sampled[1],sampled[2]},period,{u,v,w},sector};
    iq_step.count=n+1;
    if (n+1==(scanning && !fixed_request ? SCAN_ROWS : STEP_ROWS)) step_stop(m,STEP_DONE);
}
