#include "app_main.h"
#include "app_cmd.h"

#include "bsp_adc.h"
#include "bsp_enc_adc.h"
#include "spi.h"
#include "bsp_pwm.h"
#include "bsp_config.h"
#include "bsp_critical.h"
#include "bsp_math.h"
#include "bsp_mcu.h"
#include "gate_drv.h"
#include "gd_modulation.h"
#include "fault_log.h"
#include <string.h>
#if XDR_PSIF_LIVE
#include "psif_service.h"
#endif

#if XDR_IQ_STEP
#include "iq_step.h"
_Static_assert(PWM_FREQ==20000, "IQ step assumes 50 us ticks");
#endif

static tMotorCtrl motor;
static tParamService param;
static tGateDrv gate_drv;
static tEncManager enc_manager;
static const char *feedback_error;
static tComm comm;
static tObsDataService obs_service;
#if XDR_AF_MONITOR
#include "af_capture.h"
#endif

static bool motor_diagnostic_running(void) {
    return motor.rl.state == MOTOR_RL_RUNNING && motor.rl.diagnostic;
}

static const tAppCmdServices cmd_services = {
    .comm = &comm,
    .enc = &enc_manager,
    .obs = &obs_service,
    .param = &param,
    .gate = &gate_drv,
    .motor = &motor,
};


static void motor_read_sample(tMcSample *sample) {
    sample->driver_temp = gate_drv.Temp;
#if XDR_PSIF_LIVE
    if (psif_read_input(sample)) {
        sample->startup_hold = gd_startup_hold(&gate_drv);
        sample->voltage_base = gd_voltage_base(sample->vbus);
        return;
    }
#endif
    const bool calibrating = motor.rl.state == MOTOR_RL_RUNNING;
    sample->startup_hold = gd_startup_hold(&gate_drv);
#if XDR_RS_BENCH
    const bool trace = calibrating && motor.rl.staircase;
    uint32_t token = trace ? bsp_critical_enter() : 0;
#endif
    if (motor_diagnostic_running())
        gd_read_completed_sample(&gate_drv, sample->current, &sample->vbus);
    else
        gd_read_sample(&gate_drv, sample->current, &sample->vbus);
    sample->voltage_base = gd_voltage_base(sample->vbus);
    if (calibrating) {
        memcpy(sample->pwm_compare, gate_drv.sampled.compare, sizeof(gate_drv.sampled.compare));
        sample->pwm_period = gate_drv.pwm_arr;
    }
#if XDR_RS_BENCH
    if (trace) {
        sample->adc_word = gate_drv.sp.raw;
        sample->adc_sequence = gate_drv.sp.sequence;
        sample->adc_pair = gate_drv.sp.pair;
        sample->sampled_sector = gate_drv.sampled.sector;
        bsp_critical_exit(token);
    }
#endif
    em_read_sample(&enc_manager, sample);
}

#ifdef XDR_START_TRACE
static void bridge_begin(unsigned direction);
#endif
#ifdef XDR_MIT_ACCEPTANCE
// Single-shot RAM trace. CNT bounds the enable call, not the physical gate edge.
static volatile struct {
    uint32_t before, after, dir, ccer, trigger, trip_sequence, count;
    float zero[4], scale;
    struct {
        uint32_t sequence, raw, pair, status, u, v, w;
        float current[3];
    } frame[8];
    uint32_t pending[8];
} mit_start;

static void mit_record(void) {
    unsigned n = mit_start.count;
    if (n >= 8) return;
    mit_start.frame[n].sequence = gate_drv.sp.sequence;
    mit_start.frame[n].raw = gate_drv.sp.raw;
    mit_start.frame[n].pair = gate_drv.sp.pair;
    mit_start.frame[n].status = gate_drv.sp.reason;
    mit_start.pending[n] = gate_drv.startup_pending;
    mit_start.frame[n].u = TIM1->CCR1;
    mit_start.frame[n].v = TIM1->CCR2;
    mit_start.frame[n].w = TIM1->CCR3;
    for (unsigned j = 0; j < 3; ++j)
        mit_start.frame[n].current[j] = gate_drv.sp.cur[j];
    mit_start.count = n + 1;
}
#endif
static void motor_enable(bool enable) {
#ifdef XDR_START_TRACE
    if (enable && !gate_drv.enable) bridge_begin(0);
#endif
    if (!enable && pwm_timing.in_control)
        pwm_timing.phase = PWM_RELEASE;
#ifdef XDR_MIT_ACCEPTANCE
    bool opening = enable && !gate_drv.enable && !mit_start.count;
    if (opening) mit_start.before = TIM1->CNT;
#endif
    gd_pwmenable(&gate_drv, enable);
#ifdef XDR_MIT_ACCEPTANCE
    if (opening && gate_drv.enable) {
        mit_start.after = TIM1->CNT;
        mit_start.dir = TIM1->CR1 & TIM_CR1_DIR;
        mit_start.ccer = TIM1->CCER;
        mit_start.trigger = TIM1->CCR4;
        mit_start.scale = gate_drv.sp.amps_per_count;
        for (unsigned j = 0; j < 4; ++j) mit_start.zero[j] = gate_drv.sp.zero[j];
        mit_record(); // Last published frame before output enable.
    }
#endif
}

#if defined(XDR_LOSS_TRIAL)
// Bench only. The fitted constants describe this inverter at 16 V.
static inline void loss_prepare(float *equivalent, const float *phase_current) {
    (void)phase_current;
    tAb ab = mc_inv_park(motor.ctrl.iref, motor.sensor.sin, motor.sensor.cos);
    inv_clarke(ab, &equivalent[0], &equivalent[1], &equivalent[2]);
    for (unsigned k = 0; k < 3; ++k) {
        float x = MATH_CLAMP(equivalent[k], -.24f, .24f);
        // 75% of fitted voltage at 16 V, scaled to the 100 ns / 0.4 A blend.
        equivalent[k] = 9.375f * x * (.01840f + .77097f * fabsf(x) - .39320f * x);
    }
    float hi = fmaxf(equivalent[0], fmaxf(equivalent[1], equivalent[2]));
    float lo = fminf(equivalent[0], fminf(equivalent[1], equivalent[2]));
    for (unsigned k = 0; k < 3; ++k)
        equivalent[k] -= .5f * (hi + lo);
#if XDR_LOCKED_SWEEP == 1 || XDR_LOSS_TRIAL == 2
    // Q-only sweep. Smoothly return to the original bounded correction.
    float t = MATH_CLAMP((fabsf(motor.ctrl.iref.q) - .24f) * 6.25f, 0.f, 1.f);
    float mix = t * t * (3.f - 2.f * t);
    for (unsigned k = 0; k < 3; ++k) {
        float base = MATH_CLAMP(phase_current[k], -.4f, .4f);
        float candidate = MATH_CLAMP(equivalent[k], -.4f, .4f);
        equivalent[k] = candidate + mix * (base - candidate);
    }
#endif
}
#if XDR_LOSS_TRIAL == 2
static struct { float phase[3], q; bool valid; } loss_cache;
static inline bool loss_mode(void) {
#if XDR_LOCKED_SWEEP == 1
    return motor.mode == MOTOR_CURRENT_MODE;
#elif XDR_POSITION_ACCEPTANCE
    return motor.mode == MOTOR_POSITION_MODE && !motor.ctrl.cascade_position;
#else
#error Select a bounded bench test
#endif
}
#endif
#endif

#if XDR_LOCKED_SWEEP == 6 && XDR_FIXED_PAIR >= 3 && XDR_FIXED_PAIR <= 5
#define LOCKED_FIXED_PWM
#endif
#ifdef XDR_START_TRACE
#if XDR_LOCKED_SWEEP != 6 || XDR_FIXED_PAIR != 5 || XDR_CURRENT_OSR != 16 || defined(XDR_TRIGGER_TRIAL)
#error Startup capture requires fixed VW routing and nominal timing
#endif
#endif
#ifdef XDR_TRIGGER_TRIAL
#if XDR_LOCKED_SWEEP != 6 || XDR_FIXED_PAIR != 5 || XDR_CURRENT_OSR != 16
#error Trigger trial requires the fixed VW bench and 16x oversampling
#endif
// Peak writes the preload for the next valley. End at nominal timing.
static inline void bench_trigger(unsigned index) {
    static const int16_t offsets[10] = {0,-340,340,0,340,-340,0,-340,340,0};
    TIM1->CCR4 = (int)TIM1->ARR - (int)CUR_HALF_TICKS + offsets[index / 200u];
}
#endif
#ifdef LOCKED_FIXED_PWM
// V5.2–5.4 locked test only. Zero differential voltage until a valid test code.
static unsigned fixed_code;
#endif

static tPwmFrame motor_prepare_pwm(const tPwm *pwm) {
    if (gd_startup_hold(&gate_drv))
        return gd_prepare_voltage(&gate_drv, &(tPwm){.vbus = pwm->vbus}, NULL);
#ifdef LOCKED_FIXED_PWM
    if (motor.mode == MOTOR_CURRENT_MODE) {
        if (!fixed_code)
            return (tPwmFrame){{2125, 2125, 2125}, 0};
#if XDR_FIXED_PAIR == 5
        return (tPwmFrame){{2095, 2155, 2095}, 3};
#elif XDR_FIXED_PAIR == 4
        // V5.3: permute the high compare, keeping common mode and span fixed.
        tPwmFrame f = {{2095, 2095, 2095}, 2u * fixed_code - 1u};
        f.compare[fixed_code - 1u] = 2155;
        return f;
#else
        unsigned half = fixed_code == 1 ? 30 : fixed_code == 2 ? 45 : 50;
        return (tPwmFrame){{2125u + half, 2125u - half, 2125u - half}, 1};
#endif
    }
#endif
    const float *phase_current = pwm->enabled && motor.rl.state != MOTOR_RL_RUNNING && !enc_manager.cal.active ?
        motor.sensor.is : NULL;
#if XDR_IQ_STEP
    if (scanning && iq_step.state==STEP_RUNNING) {
        phase_current=NULL;
        tPwmFrame frame;
        if (motor.mode==MOTOR_OPENLOOP && step_fixed_frame(&frame))
            return frame;
    }
#if XDR_COMP_TRIAL
    float phases[3];
    gate_drv.trial_compensation=COMP_BASE;
    if (phase_current && iq_step.state==STEP_RUNNING && motor.mode==MOTOR_CURRENT_MODE) {
        gate_drv.trial_compensation=step_profile();
        phase_current=step_phases(&motor,phases);
    }
#endif
#endif
#if XDR_STEP_FF
    gate_drv.step_active = iq_step.state==STEP_RUNNING && motor.mode==MOTOR_CURRENT_MODE &&
                           motor.ctrl.iref.q==step_target && step_target!=0.f;
#endif
#if defined(XDR_LOCKED_SWEEP) && XDR_LOCKED_SWEEP == 3
    if (motor.mode == MOTOR_CURRENT_MODE)
        phase_current = NULL; // Disable only software compensation, retain hardware dead time.
#elif XDR_LOSS_TRIAL == 2
    if (phase_current && loss_cache.valid && loss_mode() &&
        fabsf(motor.ctrl.iref.q) < .4f && fabsf(motor.ctrl.iref.q - loss_cache.q) < .08f)
        phase_current = loss_cache.phase;
#elif defined(XDR_LOSS_TRIAL) && (XDR_LOCKED_SWEEP == 5 || XDR_LOCKED_SWEEP == 1)
    // L9.10 locked bench only. Feed the existing bounded correction in gate_drv.
    float equivalent[3];
    if (phase_current && motor.mode == MOTOR_CURRENT_MODE) {
        loss_prepare(equivalent, phase_current);
        phase_current = equivalent;
    }
#elif defined(XDR_LOCKED_SWEEP) && XDR_LOCKED_SWEEP == 4
    float reference[3];
    if (phase_current && motor.mode == MOTOR_CURRENT_MODE) {
        float a = -motor.ctrl.iref.q * motor.sensor.sin;
        float b = motor.ctrl.iref.q * motor.sensor.cos * MATH_SQRT3_2;
        reference[0] = a;
        reference[1] = -.5f * a + b;
        reference[2] = -.5f * a - b;
        phase_current = reference;
    }
#endif
    return gd_prepare_voltage(&gate_drv, pwm, phase_current);
}

static void motor_set_pwm(const tPwmFrame *frame) {
    gd_commit_pwm(&gate_drv, frame);
    if (frame && pwm_maxima.running && gate_drv.fault == FAULT_NONE) {
        // A valley crossed after the driver's check leaves no measurable margin.
        uint32_t left = TIM1->CNT;
        if (LL_TIM_IsActiveFlag_UPDATE(TIM1) || LL_TIM_GetDirection(TIM1) != LL_TIM_COUNTERDIRECTION_DOWN)
            left = 0;
        if (left < pwm_maxima.commit_min)
            pwm_maxima.commit_min = left;
    }
}

static inline void tick_motor_checked(void) {
    bool tuning = motor.rl.state == MOTOR_RL_RUNNING;
    motor_tick(&motor);
    if (tuning && motor.rl.state == MOTOR_RL_FAILED) {
        switch (motor.rl.result) {
        case CAL_UNDERVOLTAGE: gd_trip(&gate_drv, FAULT_UNDERVOLTAGE); break;
        case CAL_OVERVOLTAGE: gd_trip(&gate_drv, FAULT_OVERVOLTAGE); break;
        case CAL_OVERCURRENT: gd_trip(&gate_drv, FAULT_OVERCURRENT); break;
        default: break;
        }
    }
}

// Both callbacks run in TIM1 update order. Never reuse a consumed sample.
static bool sample_armed;
static enum { WAIT_VALLEY, SKIP_PEAK, RUN_PEAK } control_slot;

static void missed_pwm_update(void) {
    gate_drv.sp.reason = FRAME_PWM_LATE;
    gd_trip(&gate_drv, FAULT_CURRENT_SAMPLE);
}

static void calibration_missed_frame(void) {
    if (motor.rl.state == MOTOR_RL_RUNNING) {
        if (motor_diagnostic_running()) {
            xmc_debug_t *debug = &motor.rl.spectral.debug;
            ++debug->missed_frames;
            if (!motor.rl.solve_pending)
                debug->last_stage = motor.rl.spectral.phase;
        }
        motor_rl_abort(&motor, CAL_SAMPLE_SYNC);
    }
#if XDR_PSIF_LIVE
    if (psif_busy()) psif_stop();
#endif
}

#ifdef XDR_IDLE_TRACE
// Record all first samples after mux changes, including zero-calibration settling frames.
static volatile struct {
    uint32_t count, ccer, invalid;
    struct { uint32_t raw, sequence, pair; } frames[3960];
} idle_trace;
#if XDR_IDLE_TRACE == 2
// Output-inhibited bench only. Observe DMA completion without consuming TC.
static volatile struct {
    uint32_t count, ccer, trigger, arr;
    struct { uint32_t entry, last_busy, seen, flags, raw, pair, valley_raw, valley_pair; } row[300];
} adc_timing;

static void adc_timing_peak(void) {
    unsigned n = adc_timing.count;
    if (n >= 300 || gate_drv.sp.sequence < 20000U || !gate_drv.sp.zero_ready) return;
    uint32_t entry = TIM1->CNT, busy = entry, start = DWT->CYCCNT;
    unsigned budget = 128;
    while (!(DMA1->ISR & DMA_ISR_TCIF1) && --budget && DWT->CYCCNT - start < 1600U)
        busy = TIM1->CNT;
    adc_timing.row[n].seen = TIM1->CNT;
    adc_timing.row[n].flags = (DMA1->ISR & 15U) | (TIM1->CR1 & TIM_CR1_DIR);
    adc_timing.row[n].entry = entry;
    adc_timing.row[n].last_busy = busy;
    adc_timing.row[n].raw = *(volatile uint32_t *)(uintptr_t)DMA1_Channel1->CMAR;
    adc_timing.row[n].pair = gate_drv.sp.scheduled;
    adc_timing.ccer |= TIM1->CCER;
    adc_timing.trigger = TIM1->CCR4;
    adc_timing.arr = TIM1->ARR;
    adc_timing.count = n + 1;
}
#endif
#endif

#ifndef XDR_SINCOS_CAPTURE
// Alternate conversion and feedback on successive valleys. This keeps the
// ADC2 burst and the angle calculation off the peak control path.
_Static_assert(PWM_FREQ == 20000, "SinCos tracking assumes 50 us PWM periods");
static void sincos_valley(void) {
    static unsigned tick;
    tick = (tick + 1U) % 20U;
    if (!enc_manager.sc_fast) {
        if (!tick) bsp_adc_trigger_sincos();
    } else if (!(tick & 1U)) {
        bsp_adc_trigger_sincos();
    } else {
        uint16_t a, b;
        uint32_t ts;
        if (bsp_enc_adc_read_timed(&a, &b, &ts))
            em_sincos_sample(&enc_manager, a, b, ts);
    }
}
#endif

static void arm_current_frame(void) {
    if (control_slot != WAIT_VALLEY && gate_drv.enable)
        missed_pwm_update();
    bool sample_ready = false;
    if (sample_armed) {
        tCurrentFrame frame = bsp_adc_take_current();
        sample_ready = gd_capture_current(&gate_drv, frame);
#if defined(XDR_IDLE_TRACE) && XDR_IDLE_TRACE == 2
        unsigned ix = adc_timing.count;
        if (ix && ix <= 300 && !adc_timing.row[ix - 1].valley_pair) {
            adc_timing.row[ix - 1].valley_raw = frame.word;
            adc_timing.row[ix - 1].valley_pair = 1U + frame.pair + 16U * frame.status;
        }
#endif
        if (frame.status != FRAME_VALID)
            calibration_missed_frame();
#if XDR_PSIF_LIVE
        if (sample_ready && psif_busy())
            psif_capture();
#endif
    }
    sample_armed = gd_arm_current(&gate_drv);
#ifndef XDR_SINCOS_CAPTURE
    if (sample_armed && bsp_adc_sincos_active())
        sincos_valley();
#endif
#ifdef XDR_MIT_ACCEPTANCE
    if (mit_start.count && gate_drv.enable) mit_record();
#endif
#ifdef XDR_IDLE_TRACE
    uint32_t n = idle_trace.count;
    if (n < 3960 && gate_drv.sp.zero_ready && gate_drv.sp.sequence >= 20000U) {
        idle_trace.ccer |= TIM1->CCER;
        if (!sample_ready || !sample_armed || gate_drv.enable) ++idle_trace.invalid;
        idle_trace.frames[n].raw = gate_drv.sp.raw;
        idle_trace.frames[n].sequence = gate_drv.sp.sequence;
        idle_trace.frames[n].pair = gate_drv.sp.pair;
        idle_trace.count = n + 1;
    }
#endif
    control_slot = sample_ready && sample_armed ? RUN_PEAK : SKIP_PEAK;
#if XDR_AF_MONITOR
    af_valley(sample_ready && sample_armed);
#endif
#if XDR_LOSS_TRIAL == 2
    loss_cache.q = motor.ctrl.iref.q;
    loss_cache.valid = control_slot == RUN_PEAK && gate_drv.enable && loss_mode() &&
                       fabsf(loss_cache.q) < .4f;
    if (loss_cache.valid)
        loss_prepare(loss_cache.phase, gate_drv.sp.cur);
#endif
#if XDR_STEP_FF
    if (iq_step.state==STEP_RUNNING && !scanning)
        gd_step_prepare(&gate_drv, step_variant, step_target, motor.sensor.sin, motor.sensor.cos);
#endif
#if XDR_PSIF_LIVE
    // Arm ADC first. Keep the 1 kHz estimator outside the peak-to-PWM deadline.
    if (control_slot == RUN_PEAK && psif_busy()) psif_process_frame();
#endif
}

#if defined(XDR_LOCKED_SWEEP) && XDR_LOCKED_SWEEP == 6
// Bench only. The completed ADC frame and the newly written preload belong
// to different PWM periods. Keep both; replay uses the recorded ADC pair.
typedef struct {
    uint32_t raw;
    float alpha, beta, bus, theta;
    uint16_t sampled[3], preload[3], sequence;
    uint8_t pair, sector;
} tBridgeRow;
_Static_assert(sizeof(tBridgeRow) == 36, "bridge trace layout");
static volatile struct {
    uint32_t count, period;
    float zero[4], scale;
    uint32_t direction;
    tBridgeRow rows[2000];
} bridge_trace;

static void bridge_begin(unsigned direction) {
    bridge_trace.count = 0;
    bridge_trace.period = gate_drv.pwm_arr;
    bridge_trace.scale = gate_drv.sp.amps_per_count;
    bridge_trace.direction = direction;
    for (unsigned j = 0; j < 4; ++j) bridge_trace.zero[j] = gate_drv.sp.zero[j];
}

static void bridge_record(void) {
    const tSample *s = &gate_drv.sp;
    uint32_t n = bridge_trace.count;
    const tPwmFrame *f = &gate_drv.sampled;
    bridge_trace.rows[n % 2000] = (tBridgeRow){
#ifdef XDR_TRIGGER_TRIAL
        s->raw, (float)TIM1->CCR4, motor.pwm.voltage.beta, // preload readback, not measured edge
#else
        s->raw, motor.pwm.voltage.alpha, motor.pwm.voltage.beta,
#endif
        motor.pwm.vbus, motor.sensor.rotor.theta_e,
        {f->compare[0], f->compare[1], f->compare[2]},
        {gate_drv.ticU, gate_drv.ticV, gate_drv.ticW},
        (uint16_t)s->sequence, (uint8_t)s->pair, f->sector
    };
    bridge_trace.count = n + 1;
}
#endif

#ifdef XDR_LOCKED_SWEEP
// Locked bench only. One nonzero current request arms three 100 ms periods.
_Static_assert(PWM_FREQ == 20000, "sweep timing");
static float sweep_wave[2000];
#if XDR_LOCKED_SWEEP >= 5
static tDq sweep_direction[12];
#endif
static void sweep_init(void) {
#if XDR_LOCKED_SWEEP >= 5
    for (unsigned j = 0; j < 12; ++j) {
        float angle = MATH_2PI * j / 12.f;
        sweep_direction[j] = (tDq){cosf(angle), sinf(angle)};
    }
#endif
#if XDR_LOCKED_SWEEP >= 2
    for (unsigned j = 0; j < 2000; ++j)
        sweep_wave[j] = .04f * sinf(MATH_2PI * (7 * j / 2000.f));
#else
    const unsigned bins[] = {3, 7, 17, 31, 61};
    for (unsigned j = 0; j < 2000; ++j)
        for (unsigned k = 0; k < 5; ++k)
            sweep_wave[j] += .02f * sinf(MATH_2PI * (bins[k] * j / 2000.f + k * (k + 1) / 10.f));
#endif
}

static void sweep_tick(bool ready) {
    static unsigned ticks, index;
    static float origin, bias;
    if (motor.mode != MOTOR_CURRENT_MODE) {
#ifdef LOCKED_FIXED_PWM
#ifdef XDR_TRIGGER_TRIAL
        bench_trigger(0);
#endif
        fixed_code = 0;
#endif
        ticks = index = 0;
        return;
    }
    if (!ticks) origin = motor.sensor.rotor.pos;
    const float *i = gate_drv.sp.cur;
    if (!(fabsf(i[0]) < 1.f && fabsf(i[1]) < 1.f && fabsf(i[2]) < 1.f)) {
        gd_trip(&gate_drv, FAULT_OVERCURRENT);
        return;
    }
    if (!ready || ++ticks >= PWM_FREQ || index >= 6000 ||
        !(fabsf(motor.sensor.rotor.pos - origin) < .01f && fabsf(motor.sensor.rotor.vel_e) < 40.f)) {
        motor_stop(&motor);
        return;
    }
#ifdef LOCKED_FIXED_PWM
#ifdef XDR_START_TRACE
    // Never arm a differential vector, even if a host sends a direction code.
    fixed_code = 0;
    if (ticks >= 100 || gate_drv.pwm_arr != 4249 ||
        !(gate_drv.Vbus > 15.f && gate_drv.Vbus < 17.f) || motor.motion.ref.iq != 0.f)
        motor_stop(&motor);
    return;
#endif
    if (index >= 2000 || gate_drv.pwm_arr != 4249 ||
        !(gate_drv.Vbus > 15.f && gate_drv.Vbus < 17.f)) {
#ifdef XDR_TRIGGER_TRIAL
        bench_trigger(0);
#endif
        fixed_code = 0;
        motor_stop(&motor);
        return;
    }
#endif
    if (!index) {
        bias = motor.motion.ref.iq;
        if (bias == 0.f) return;
        if (!(fabsf(bias) <= .41f)) {
            motor_stop(&motor);
            return;
        }
    }
#if XDR_LOSS_TRIAL == 2 && XDR_LOCKED_SWEEP == 1
    if (fabsf(fabsf(bias) - .30f) < .001f) {
        static const float steps[12] = {0,0,0,0,0,.15f,.45f,.15f,0,-.15f,-.45f,0};
        motor.ctrl.q_limit = .30f;
        motor.motion.ref.iq = copysignf(1.f, bias) * steps[index++ / 500];
        return;
    }
#endif
#if XDR_LOCKED_SWEEP >= 5
    // Bench command 0.01 ... 0.12 selects the direction, never the amplitude.
    if (!(bias > 0.f && bias <= .121f) || motor.value_pending) {
        motor_stop(&motor);
        return;
    }
    unsigned code = (unsigned)(bias * 100.f + .5f);
    if (!code || code > 12 || fabsf(bias - code * .01f) > .0001f) {
        motor_stop(&motor);
        return;
    }
#if XDR_LOCKED_SWEEP == 6
    if (!index) bridge_begin(code);
#endif
#ifdef LOCKED_FIXED_PWM
    if (code > 3 || (XDR_FIXED_PAIR == 5 && code != 2)) {
        motor_stop(&motor);
        return;
    }
#ifdef XDR_TRIGGER_TRIAL
    bench_trigger(index);
#endif
    fixed_code = code;
    motor.motion.ref.iq = 0.f;
    ++index;
    return;
#endif
    float amplitude = .20f + sweep_wave[index++ % 2000];
    motor.ctrl.iref.d = amplitude * sweep_direction[code - 1].d;
    motor.motion.ref.iq = amplitude * sweep_direction[code - 1].q;
#else
    motor.motion.ref.iq = bias + sweep_wave[index++ % 2000];
#endif
}
#endif

static void motors_main_tick(void) {
#if XDR_AF_MONITOR
    af_peak();
#endif
#if defined(XDR_IDLE_TRACE) && XDR_IDLE_TRACE == 2
    adc_timing_peak();
#endif
#ifdef XDR_MIT_ACCEPTANCE
    // Bench only. Independent of USB delivery and host clock granularity.
    static unsigned elapsed, quiet;
    static float origin;
    if (motor.mode == MOTOR_MIT_MODE ||
        (motor.mode == MOTOR_STARTING && motor.pending_config.mode == MOTOR_MIT_MODE)) {
        if (!elapsed) origin = motor.sensor.rotor.pos;
        if (motor.value_pending) quiet = 0;
        const float *i = gate_drv.sp.cur;
        if (!(fabsf(i[0]) < 1.6f && fabsf(i[1]) < 1.6f && fabsf(i[2]) < 1.6f)) {
            gd_trip(&gate_drv, FAULT_OVERCURRENT);
            mit_start.trip_sequence = gate_drv.sp.sequence;
        } else if (!(fabsf(motor.sensor.rotor.vel) < 2.f))
            gd_trip(&gate_drv, FAULT_OVERSPEED);
        else if (++elapsed >= 9U * PWM_FREQ / 2U || ++quiet >= PWM_FREQ / 10U ||
                 !(fabsf(motor.sensor.rotor.pos - origin) < .08f))
            motor_stop(&motor);
    } else elapsed = quiet = 0;
#endif
#if defined(XDR_SPEED_ACCEPTANCE) || defined(XDR_POSITION_ACCEPTANCE)
    static unsigned ticks;
#ifdef XDR_POSITION_ACCEPTANCE
    static float origin;
#ifdef XDR_SCAN_POINTS
    static float last_target;
    static unsigned dwell;
    const unsigned timeout_ticks = (2U * XDR_SCAN_POINTS + 3U) * PWM_FREQ;
#else
    const unsigned timeout_ticks = 4U * PWM_FREQ;
#endif
    const eMotorState bench_mode = MOTOR_POSITION_MODE;
#else
    const eMotorState bench_mode = MOTOR_SPEED_MODE;
#ifdef XDR_RIPPLE_CAPTURE
    const unsigned timeout_ticks = 16U * PWM_FREQ;
#else
    const unsigned timeout_ticks = 56000U;
#endif
#endif
    if (motor.mode == bench_mode ||
        (motor.mode == MOTOR_STARTING && motor.pending_config.mode == bench_mode)) {
#ifdef XDR_POSITION_ACCEPTANCE
        if (!ticks) origin = motor.sensor.rotor.pos;
#ifdef XDR_SCAN_POINTS
        if (!ticks || last_target != motor.motion.target_pos) {
            last_target = motor.motion.target_pos;
            dwell = 0;
        }
#endif
#endif
        const float *i = gate_drv.sp.cur;
        if (!(fabsf(i[0]) < 2.5f && fabsf(i[1]) < 2.5f && fabsf(i[2]) < 2.5f))
            gd_trip(&gate_drv, FAULT_OVERCURRENT);
        else if (!(fabsf(motor.sensor.rotor.vel_e) < 150.f))
            gd_trip(&gate_drv, FAULT_OVERSPEED);
#ifdef XDR_POSITION_ACCEPTANCE
#ifdef XDR_SCAN_POINTS
        else if (++dwell >= PWM_FREQ ||
                 !(fabsf(motor.sensor.rotor.pos - origin) < (XDR_SCAN_POINTS+1)*(.012272f)+.06f) ||
                 (motor.mode == MOTOR_POSITION_MODE &&
                  !(fabsf(motor.motion.target_pos - motor.sensor.rotor.pos) < .06f)))
#else
        else if (!(fabsf(motor.sensor.rotor.pos - origin) < .16f))
#endif
            motor_stop(&motor);
#endif
        else if (++ticks >= timeout_ticks)
            motor_stop(&motor);
    } else ticks = 0;
#endif
    pwm_timing_run(motor.mode != MOTOR_IDLE);
    if (pwm_maxima.running)
        pwm_timing.phase = motor.pwm.enabled ? PWM_STEADY : PWM_STARTUP;
    if (control_slot == WAIT_VALLEY && gate_drv.enable)
        missed_pwm_update();
    const bool run = control_slot == RUN_PEAK;
#ifdef XDR_LOCKED_SWEEP
    sweep_tick(run);
#endif
    control_slot = WAIT_VALLEY;
#if XDR_IQ_STEP
    bool scan_request=step_scan_request(iq_step.request);
    bool scan_active=scanning && iq_step.state==STEP_RUNNING;
    step_before(&motor,run && (!(scan_request || scan_active) ||
                (!enc_manager.cal.active && gate_drv.pwm_arr==4249 && em_feedback_ready(&enc_manager))));
#endif
    if (!run)
        return;
    eMotorState requested = motor.mode == MOTOR_STARTING ? motor.pending_config.mode : motor.mode;
    if (requested >= MOTOR_CURRENT_MODE && (feedback_error = em_feedback_error(&enc_manager))) {
        bool can_failover = motor.param.sensorless == SENSORLESS_HFISMO &&
            motor.param.rotor_enc != ENC_NONE &&
            motor.sl.stage == 3u && motor.sl.fault_code == 0u &&
            (requested == MOTOR_SPEED_MODE || requested == MOTOR_CURRENT_MODE);
        if (can_failover) {
            feedback_error = NULL;
        } else {
            gd_trip(&gate_drv, FAULT_OBS_RUN);
            feedback_error = NULL;
            return;
        }
    }
#if XDR_PSIF_LIVE
    if (psif_busy()) {
        psif_tick();
        return;
    }
#endif
    _Static_assert(MC_SLOT_FAST + 1 == sizeof(pwm_maxima.slot) / sizeof(pwm_maxima.slot[0]),
                   "PWM timing slot count");
    pwm_timing.slot = motor.medium_slot < MC_SLOT_FAST ? motor.medium_slot : MC_SLOT_FAST;
    const bool paired = motor_diagnostic_running();
    bool sl_primary_before = requested >= MOTOR_CURRENT_MODE &&
        motor.param.sensorless == SENSORLESS_HFISMO &&
        (motor.param.rotor_enc == ENC_NONE || motor.sl.failover != 0u || motor.sl.cal_force != 0u);
    tick_motor_checked();
    if (sl_primary_before && motor.mode == MOTOR_IDLE &&
        motor.sl.fault_code != 0u && motor.sl.fault_code != 6u &&
        !enc_manager.cal.active && gate_drv.fault == FAULT_NONE) {
        gd_trip(&gate_drv, FAULT_OBS_RUN);
    }
#if defined(XDR_LOCKED_SWEEP) && XDR_LOCKED_SWEEP == 6
    if (motor.mode == MOTOR_CURRENT_MODE && motor.pwm.enabled)
        bridge_record();
#endif
#if XDR_IQ_STEP
#if !XDR_STEP_FF
    if (iq_step.state==STEP_RUNNING) {
        unsigned n=iq_step.count;
        iq_step.raw[n]=gate_drv.sp.raw;
        iq_step.pair[n]=(uint8_t)gate_drv.sp.pair;
    }
#endif
    step_after(&motor,gate_drv.sampled.compare,gate_drv.pwm_arr,
               gate_drv.ticU,gate_drv.ticV,gate_drv.ticW,gate_drv.sampled.sector);
#endif
    if (paired) {
        xmc_debug_t *debug = &motor.rl.spectral.debug;
        ++debug->paired_frames;
        debug->last_sample_sector = gate_drv.sampled.sector;
        for (unsigned i = 0; i < 3; ++i)
            debug->last_sample_compare[i] = gate_drv.sampled.compare[i];
    }
    if (enc_manager.cal.active)
        em_cal_tick(&enc_manager);
}

static bool motor_permitted(void) {
    return gd_can_enable(&gate_drv);
}

const static tMotorOps motor_ops = {
    .can_enable = motor_permitted,
    .read_sample = motor_read_sample,
    .set_enable = motor_enable,
    .prepare_pwm = motor_prepare_pwm,
    .write_pwm = motor_set_pwm,
};

static tScObservation sc_snapshot;
const static tObsData obs_data = {
    .sin_raw = &sc_snapshot.sin_raw,
    .cos_raw = &sc_snapshot.cos_raw,
    .sin_norm = &sc_snapshot.sin_norm,
    .cos_norm = &sc_snapshot.cos_norm,
    .sincos_angle = &sc_snapshot.angle,
    .sl_theta_hfi = &motor.sl.theta_hfi,
    .sl_theta_smo = &motor.sl.theta_smo,
    .sl_omega = &motor.sl.obs_omega_mech,
    .sl_alpha = &motor.sl.blend_alpha,
    .sl_stage = &motor.sl.obs_stage,
    .sl_fault = &motor.sl.obs_fault,
    .sl_pol_delta = &motor.sl.pol_delta,
    .zero_w1 = &gate_drv.sp.zero[0],
    .zero_v1 = &gate_drv.sp.zero[1],
    .zero_u2 = &gate_drv.sp.zero[2],
    .zero_v2 = &gate_drv.sp.zero[3],
    .voltage_d = &motor.ctrl.voltage.d,
    .voltage_q = &motor.ctrl.voltage.q,
    .current_u = &motor.sensor.is[0],
    .current_v = &motor.sensor.is[1],
    .current_w = &motor.sensor.is[2],
    .current_d = &motor.sensor.i_dq.d,
    .current_q = &motor.sensor.i_dq.q,
    .current_d_ref = &motor.ctrl.iref.d,
    .current_q_ref = &motor.ctrl.iref.q,
    .current_fb = &motor.ctrl.current_fb,
    .velocity = &motor.sensor.rotor.vel,
    .velocity_ref = &motor.ctrl.vref,
    .theta_elec = &motor.sensor.rotor.theta_e,
    .theta_elec_ref = &motor.motion.ref.theta_e,
    .theta_mech = &motor.sensor.rotor.theta,
    .position = &motor.sensor.rotor.pos,
    .position_ref = &motor.motion.ref.pos,
    .vbus = &gate_drv.Vbus,
    .driver_temp = &gate_drv.Temp,
};

void PM_error_Callback(eFault fault) {
#if XDR_IQ_STEP
    iq_step.request=0;
    if (iq_step.state==STEP_RUNNING) iq_step.state=STEP_ABORTED;
#endif
    // gd_trip has already inhibited the outputs. Capture before motor_stop clears PI state.
#ifdef XDR_START_TRACE
    if (fault == FAULT_OVERCURRENT && motor.mode == MOTOR_CURRENT_MODE)
        bridge_record();
#endif
    float feedback = motor.ctrl.current_fb;
    if (fault == FAULT_OVERCURRENT) {
        for (unsigned i = 0; i < 3U; ++i)
            feedback = fmaxf(feedback, fabsf(gate_drv.sp.cur[i]));
    }
    const bool at_peak = pwm_timing.in_control;
    const uint32_t elapsed = at_peak ? DWT->CYCCNT - pwm_timing.control_start : 0U;
    const uint16_t cnt = (uint16_t)TIM1->CNT;
    fault_log_capture((tFaultEvent){
        .obs_cause = feedback_error,
        .age_us = fault == FAULT_OBS_RUN ? bsp_elapsed_us(bsp_time_us(), enc_manager.raw_sample.ts_us) : 0U,
        .sin_raw = enc_manager.sc_a, .cos_raw = enc_manager.sc_b,
        .sc_delta = enc_manager.sc_delta, .sc_dt_us = enc_manager.sc_dt_us,
        .control_cycles = elapsed, .peak_delay = at_peak ? pwm_timing.peak_delay : 0U,
        .valley_delay = pwm_timing.valley_delay, .check_count = at_peak ? cnt : pwm_timing.check_count,
        .switching = pwm_timing.switching, .at_peak = at_peak,
        .down = at_peak ? LL_TIM_GetDirection(TIM1) == LL_TIM_COUNTERDIRECTION_DOWN : pwm_timing.down,
        .reason = gate_drv.sp.reason, .raw = gate_drv.sp.raw, .pair = gate_drv.sp.pair,
        .code = fault, .tick = bsp_time_ms(), .mode = motor.mode,
        .bus = gate_drv.Vbus, .current = feedback,
        .temperature = gate_drv.Temp, .limit = gate_drv.max_current
    });
    eCalibrationResult reason = CAL_PROTECTION;
    if (fault == FAULT_OVERCURRENT) {
        reason = CAL_OVERCURRENT;
        // gate_drv can trip before mc_rl_tick sees the offending sample.
        tMotorRl *rl = &motor.rl;
        if (rl->state == MOTOR_RL_RUNNING && rl->diagnostic) {
            rl->diagnostic_peak = fmaxf(rl->diagnostic_peak, feedback);
            rl->diagnostic_overcurrent_phase = rl->solve_pending ? rl->spectral.debug.last_stage :
                rl->spectral.tick ? rl->spectral.phase : XMC_IDLE;
        }
    }
    if (fault == FAULT_OVERVOLTAGE) reason = CAL_OVERVOLTAGE;
    if (fault == FAULT_UNDERVOLTAGE) reason = CAL_UNDERVOLTAGE;
    if (fault == FAULT_OVERTEMP) reason = CAL_OVERTEMP;
    if (enc_manager.cal.active || enc_manager.cal.fit_pending)
        em_cal_abort(&enc_manager, reason);
    else if (motor.rl.state == MOTOR_RL_RUNNING)
        motor_rl_abort(&motor, reason);
    else
        motor_stop(&motor);
#if XDR_PSIF_LIVE
    if (psif_busy())
        psif_stop();
#endif
}

bool app_main_init(void) {
    bsp_time_init();

    // 如果是需要初始化的存储器 需要提前初始化

    // 初始化参数服务+读参数
    if (!param_init(&param))
        return false;
    if (!bsp_adc_select_sincos(param.value.rotor_enc == ENC_SINCOS))
        return false;
#ifndef XDR_SC_USB_SETUP
    if (!param.recovery_required &&
        (em_enc_is_spi(param.value.rotor_enc) || param.value.rotor_enc == ENC_INT))
        encoder_spi_start();
#endif
    // Clamp old records to the immutable board limits before validating.
    param.value.undervoltage_threshold = fmaxf(MIN_VOLTAGE, param.value.undervoltage_threshold);
    param.value.overvoltage_threshold = fminf(MAX_VOLTAGE, param.value.overvoltage_threshold);
    param.value.overtemp_threshold = fminf(MAX_TEMPERATURE, param.value.overtemp_threshold);
    if (param.legacy_current_pi) {
        tParameter migrated = param.value;
        if (motor_current_tune(&migrated, PWM_FREQ))
            param.value = migrated;
    }
    // 故障指示与事件日志
    if (!fault_log_init())
        return false;
    // 初始化观测服务 挂钩观测变量地址
    dm_data_init(&obs_service, &obs_data);
    // 驱动通讯初始化
    if (!comm_init(&comm))
        return false;
    // 栅极驱动模块初始化
    return gd_init(&gate_drv);
}

static eApplyResult app_config_check(const tParameter *p) {
    if (!(p->mit_kp >= 0 && p->mit_kp <= p->mit_kpmax)) return APPLY_MIT_KP;
    if (!(p->mit_kd >= 0 && p->mit_kd <= p->mit_kdmax)) return APPLY_MIT_KD;
    if (!comm_can_valid(p)) return APPLY_CAN;
    if (!gd_limits_valid(p)) return APPLY_LIMITS;
    if (!em_config_valid(p)) return APPLY_ENCODER;
    return mc_config_valid(p, &motor.timing) ? APPLY_OK : APPLY_MOTOR;
}

// Main-loop only. Block new enables before releasing the interrupt mask.
static bool pause_idle_control(void) {
    uint32_t token = bsp_critical_enter();
    if (motor.mode != MOTOR_IDLE || motor.pwm.enabled || gate_drv.enable) {
        bsp_critical_exit(token);
        return false;
    }
    // Stop only control dispatch. ADC circular DMA and the HAL timebase stay live.
    pwm_suspend_updates();
    sample_armed = false;
    control_slot = WAIT_VALLEY;
    gate_drv.sp.valid = false;
    gate_drv.sample_ready = false;
    bsp_critical_exit(token);

    return true;
}

static void resume_idle_control(void) {
    // Drop stale updates. First valley arms a new conversion, second consumes it.
    uint32_t token = bsp_critical_enter();
    pwm_register_callback(motors_main_tick, arm_current_frame);
    bsp_critical_exit(token);
}

bool app_store_parameters(bool restore_defaults) {
    // Defaults select SPI and would drive PA7 on the next boot.
    if (restore_defaults && bsp_adc_sincos_active()) return false;
    if (!restore_defaults && (param.pending || app_config_check(&param.value) != APPLY_OK))
        return false;
    if (!pause_idle_control())
        return false;
    bool ok = restore_defaults ? param_reset(&param) : param_save(&param);
    if (!ok)
        resume_idle_control();
    return ok; // On success keep dispatch suspended until system reset.
}

eApplyResult app_main_config(uint8_t port) {
    if (!param.pending) return APPLY_EMPTY;
    tParameter candidate;
    if (!param_take_candidate(&param, port, &candidate)) return APPLY_BUSY;
    const tParameter *old = &motor.param;
    bool bandwidth = candidate.clbw_coef != old->clbw_coef ||
        candidate.dclbw != old->dclbw || candidate.qclbw != old->qclbw;
    bool plant = candidate.motor_rs != old->motor_rs ||
        candidate.motor_ld != old->motor_ld || candidate.motor_lq != old->motor_lq;
    bool coordinates = candidate.rotor_enc != old->rotor_enc ||
        candidate.motor_polepairs != old->motor_polepairs || candidate.theta_offset != old->theta_offset ||
        candidate.positive_dir != old->positive_dir || candidate.sensorless != old->sensorless ||
        candidate.sincos_ratio != old->sincos_ratio;
    if (!mc_ripple_valid(&candidate) || (candidate.ripple_order1 && (plant || coordinates)))
        return APPLY_RIPPLE;
    bool missing = candidate.dclkp == 0 && candidate.dclki == 0 &&
                   candidate.qclkp == 0 && candidate.qclki == 0;
    bool automatic = candidate.dclbw > 0 && candidate.qclbw > 0;
    if (automatic && (bandwidth || plant || missing) &&
        !motor_current_tune(&candidate, 1.0f / motor.timing.dt))
        return APPLY_CURRENT_PI;
    eApplyResult result = app_config_check(&candidate);
    if (result != APPLY_OK) return result;
    if (!pause_idle_control()) return APPLY_BUSY;
    motor_apply_idle_config(&motor, &candidate);
    if ((candidate.rotor_enc == ENC_SINCOS) != bsp_adc_sincos_active())
        gate_drv.ready = false; // Hardware ownership changes only on reboot.
    em_apply_calibration(&enc_manager, &candidate);
    param.value = candidate;
    gd_configure(&gate_drv, &param.value);
    resume_idle_control();
    return APPLY_OK;
}

static void app_param_apply(void) {
    pwm_register_callback(NULL,NULL);
    // 配置保护服务
    gd_configure(&gate_drv, &param.value);
    // 配置电机控制总线
    // Never claim a default CAN address when the stored identity is unknown.
    bool bus_ready = !param.recovery_required && comm_motor_start(&comm, &param.value);
    // 编码器初始化
#ifdef XDR_SC_USB_SETUP
    // USB migration with analog signals connected and old SPI settings still in Flash.
    enc_manager = (tEncManager){.settings = &param.value, .motor = &motor, .gate = &gate_drv};
    bool encoder_ready = false;
#else
    bool encoder_ready = !param.recovery_required &&
                         em_init(&enc_manager, &param.value, &motor, &gate_drv);
#endif
    gate_drv.ready = bus_ready && encoder_ready;
    // 电机算法初始化
    tMotorTiming motor_timing = {
        .dt = T_PWM,
        .modulation_limit = gd_modulation_limit(&gate_drv),
        .medium_div = 10,
    };
    // Keep USB recovery available for a CRC-valid but unusable record.
    const tParameter *startup = &param.value;
    if (!mc_config_valid(startup, &motor_timing)) {
        gate_drv.ready = false;
        startup = param_defaults();
    }
    motor_init(&motor, startup, &motor_timing, &motor_ops);
#if XDR_PSIF_LIVE
    psif_bind(&enc_manager);
#endif
    if (param.recovery_required)
        gd_trip(&gate_drv, FAULT_PARAM_STORAGE);
    pwm_register_callback(motors_main_tick, arm_current_frame);
}

void app_main_start(void) {
#ifdef XDR_LOCKED_SWEEP
    sweep_init();
#endif
    app_param_apply();
    while (1) {
        gd_loop_task(&gate_drv, motor.ctrl.current_fb);
        motor_rl_poll(&motor);
        if (bsp_adc_sincos_active()) {
            // Raw pair, calibrated vector and angle in one USB frame must match.
            uint32_t key = bsp_critical_enter();
            sc_snapshot = sc_observation;
            bsp_critical_exit(key);
        }
        app_cmd_loop_task(&cmd_services);
        em_loop_task(&enc_manager);
        while (motor.sl.q_tail != motor.sl.q_head) {
            uint8_t t = motor.sl.q_tail;
            float ia = motor.sl.q[t].ia, ib = motor.sl.q[t].ib;
            float enc_th = motor.sl.q[t].enc_th;
            motor.sl.last_vfund.alpha = motor.sl.q[t].va;
            motor.sl.last_vfund.beta = motor.sl.q[t].vb;
            motor.sl.q_tail = (uint8_t)((t + 1u) & 15u);
            /* Silent dual-mode shadow: keep HFI angle seeded to encoder while SMO tracks back-EMF. */
            if (!motor.sl.failover) {
                motor.sl.hfi_on = 0u;
                motor.sl.theta_hfi = enc_th;
                motor.sl.omega_hfi = motor.sensor.rotor.vel_e;
                motor.sl.hfi_int = motor.sensor.rotor.vel_e;
            }
            (void)sl_post(&motor.sl, &motor.param, ia, ib);
            if (!motor.sl.failover) {
                /* HFI injection is intentionally silenced in healthy dual mode: suppress HFI-only faults. */
                motor.sl.hfi_bad = 0u;
                motor.sl.div_bad = 0u;
                motor.sl.fault_code = 0u;
                motor.sl.obs_fault = 0.0f;
                if (motor.sl.stage < 3u) {
                    motor.sl.stage = 3u;
                    motor.sl.obs_stage = 3.0f;
                }
            }
        }
#if XDR_AF_MONITOR
        af_monitor_poll();
#endif
#ifndef XDR_SINCOS_CAPTURE
        // Only foreground can hand ADC2 back to the ISR after a sweep/abort.
        if (bsp_adc_sincos_active() && !enc_manager.sc_fast) {
            if (em_sc_tracking(&enc_manager)) {
                enc_manager.sc_fast = true;
                continue;
            }
            static uint32_t last_sc_ms;
            uint16_t a, b;
            uint32_t ts;
            if (bsp_enc_adc_read_timed(&a, &b, &ts)) {
                last_sc_ms = bsp_time_ms();
                em_sincos_sample(&enc_manager, a, b, ts);
            } else if (bsp_time_ms() - last_sc_ms > 10U) {
                enc_manager.raw_sample.referenced = false;
                sc_observation = (tScObservation){0};
            }
        }
#endif
        fault_log_led(gate_drv.fault, gate_drv.enable);
    }
}
