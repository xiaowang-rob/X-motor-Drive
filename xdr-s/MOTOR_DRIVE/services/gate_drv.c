#include "gate_drv.h"
#include "gd_modulation.h"

#include "bsp_adc.h"
#include "bsp_config.h"
#include "bsp_critical.h"
#include "bsp_math.h"
#include "bsp_pwm.h"


static inline uint8_t pwm_sector(uint16_t u, uint16_t v, uint16_t w) {
    if (v > w) {
        if (u > v)
            return 1;
        return u > w ? 2 : 3;
    }
    if (v < w) {
        if (u < v)
            return 4;
        return u < w ? 5 : 6;
    }
    if (u == v)
        return 0;
    return u > v ? 1 : 4;
}


bool gd_init(tGateDrv *gd) {
    if (!sample_init(&gd->sp, Get_MCU_ADCHandle()))
        return false;

    gd->sp.amps_per_count = 3.3f * SENSE_CUR_GAIN / 4095.0f;
    if (!pwm_init(&gd->pd, Get_MCU_PWMHandle()))
        return false;

    gd->Vbus = gd->sp.vbus;
    gd->Temp = gd->sp.temperature;
    gd->pwm_arr = gd->pd.cfg.pwm_arr;
#ifdef XDR_SC_USB_SETUP
    pwm_power_on(&gd->pd, false);
#else
    pwm_power_on(&gd->pd, true);
#endif
    return true;
}

bool gd_limits_valid(const tParameter *p) {
    return isfinite(p->motor_max_current) &&
           p->motor_rated_current > 0 && p->motor_rated_current <= MAX_CURRENT &&
           p->motor_max_current >= p->motor_rated_current &&
           p->undervoltage_threshold >= MIN_VOLTAGE &&
           p->undervoltage_threshold < p->overvoltage_threshold &&
           p->overvoltage_threshold <= MAX_VOLTAGE &&
           p->overtemp_threshold > 0 && p->overtemp_threshold <= MAX_TEMPERATURE;
}

void gd_configure(tGateDrv *gd, const tParameter *p) {
    gd->limits_valid = gd_limits_valid(p);
    gd->max_current = fminf(MAX_CURRENT, p->motor_max_current);
    gd->min_voltage = fmaxf(MIN_VOLTAGE, p->undervoltage_threshold);
    gd->max_voltage = fminf(MAX_VOLTAGE, p->overvoltage_threshold);
    gd->max_temp = fminf(MAX_TEMPERATURE, p->overtemp_threshold);
}

static eFault gd_check(const tGateDrv *gd, float current) {
    if (!gd->sample_ready || !isfinite(gd->Vbus))
        return FAULT_VT_SAMPLE;
    if (!(gd->Temp <= gd->max_temp))
        return FAULT_OVERTEMP;
    if (!(gd->Vbus >= gd->min_voltage))
        return FAULT_UNDERVOLTAGE;
    if (!(gd->Vbus <= gd->max_voltage))
        return FAULT_OVERVOLTAGE;
    if (!(fabsf(current) <= gd->max_current))
        return FAULT_OVERCURRENT;
    return FAULT_NONE;
}

static bool gd_idle_ok(const tGateDrv *gd) {
    if (!gd->ready || !gd->limits_valid || !gd->sp.zero_ready || !gd->sp.valid || gd->sp.misses || gd_check(gd, 0.0f) != FAULT_NONE)
        return false;
    // The controller magnitude is stale after stop. Check the live shunts instead.
    for (unsigned i = 0; i < 3; ++i)
        if (!(fabsf(gd->sp.cur[i]) <= gd->max_current))
            return false;
    return true;
}

bool gd_can_enable(const tGateDrv *gd) {
#if defined(XDR_IDLE_TRACE) || defined(XDR_SC_USB_SETUP)
    (void)gd;
    return false;
#else
    return gd->fault == FAULT_NONE && (gd->enable || gd_idle_ok(gd));
#endif
}

void gd_trip(tGateDrv *gd, eFault fault) {
    if (fault == FAULT_NONE)
        return;
    uint32_t token = bsp_critical_enter();
    if (gd->fault == FAULT_NONE) {
        if (fault == FAULT_CURRENT_SAMPLE &&
            (gd->sp.reason == FRAME_WINDOW || gd->sp.reason == FRAME_PWM_LATE))
            ++gd->sp.errors;
        gd->fault = fault;
        pwm_enable(&gd->pd, false);
        gd->enable = false;
        gd->startup_pending = 0;
        gd->sp.valid = false;
        gd->sample_ready = false; // require another sample before acknowledgement
        PM_error_Callback(fault);
    }
    bsp_critical_exit(token);
}

bool gd_clear_fault(tGateDrv *gd) {
    uint32_t token = bsp_critical_enter();
    bool ok = !gd->enable && gd_idle_ok(gd);
    if (ok)
        gd->fault = FAULT_NONE;
    bsp_critical_exit(token);
    return ok;
}

void gd_loop_task(tGateDrv *gd, float current) {
    sample_update(&gd->sp);
    gd->Vbus = gd->sp.vbus;
    gd->sample_ready = gd->sp.dstate == DEV_RUNNING;
    // 0xff is outside the temperature table. Never report a stale temperature.
    gd->Temp = gd->sample_ready ? gd->sp.temperature : UINT8_MAX;
    eFault fault = gd_check(gd, gd->enable ? current : 0.0f);
    // A board powered only by USB must still allow telemetry and configuration.
    if (gd->enable || fault == FAULT_OVERVOLTAGE || fault == FAULT_OVERTEMP)
        gd_trip(gd, fault);
}

void gd_pwmenable(tGateDrv *gd, bool en) {
    uint32_t token = bsp_critical_enter();
    bool was_enabled = gd->enable;
    gd->enable = en && gd_can_enable(gd);
    // First valley consumes the conversion triggered before CCER opened.
    // Keep two subsequent PWM samples for protection only. Use the third.
    if (!gd->enable) gd->startup_pending = 0;
    else if (!was_enabled) gd->startup_pending = 1U + 2U + 1U;
    pwm_enable(&gd->pd, gd->enable);
    bsp_critical_exit(token);
}

#define GD_DEADTIME_COMP_S 100e-9f
#define GD_DEADTIME_BLEND_A 0.4f
// Reserve the largest correction for the whole test, including transitions.
#if XDR_IQ_STEP && XDR_COMP_TRIAL
#include "comp_trial.h"
#define GD_MAX_COMP_S COMP_TRIAL_MAX_S
#elif XDR_STEP_FF
#define GD_MAX_COMP_S (GD_DEADTIME_COMP_S + 200e-9f)
#else
#define GD_MAX_COMP_S GD_DEADTIME_COMP_S
#endif

static inline float gd_deadtime_ticks(float current, float deadtime_ticks, float gain) {
    if (!isfinite(current))
        return 0.0f;
    return deadtime_ticks *
           MATH_CLAMP(current * gain, -1.0f, 1.0f);
}

#if XDR_STEP_FF
// Locked rotor only: use the last transform at the valley, before the next PI update.
void gd_step_prepare(tGateDrv *gd, unsigned variant, float iq, float sn, float cs) {
    float scale = MATH_CLAMP(2.f*(1.f-fabsf(iq)), 0.f, 1.f);
    float seconds = variant==1 ? 150e-9f : (variant==2 ? 200e-9f : 0.f);
    float ticks = seconds * PWM_FREQ * gd->pwm_arr * scale;
    float a = -iq*sn, b = iq*cs*MATH_SQRT3_2;
    gd->step_ticks[0] = gd_deadtime_ticks(a, ticks, 1.f/GD_DEADTIME_BLEND_A);
    gd->step_ticks[1] = gd_deadtime_ticks(-.5f*a+b, ticks, 1.f/GD_DEADTIME_BLEND_A);
    gd->step_ticks[2] = gd_deadtime_ticks(-.5f*a-b, ticks, 1.f/GD_DEADTIME_BLEND_A);
}
#endif

tPwmFrame gd_prepare_voltage(const tGateDrv *gd, const tPwm *out, const float phase_current[3]) {
    float duty[3];
    if (!gd_modulate(out->voltage, out->vbus, duty))
        return (tPwmFrame){.sector = UINT8_MAX}; // trip only if this frame is still current
    const float Du = duty[0], Dv = duty[1], Dw = duty[2];
    const float period = (float)gd->pwm_arr;
    float ticks_u = Du * period;
    float ticks_v = Dv * period;
    float ticks_w = Dw * period;
    const bool zero_command = Du == Dv && Dv == Dw;
    // 零指令保持三相比较值相同，避免余流经补偿产生新的线电压。
    // Skip compensation until the first active sector.
    if (!zero_command && phase_current && gd->enable && gd->sector != 0U) {
        float seconds=GD_DEADTIME_COMP_S, gain=1.0f/GD_DEADTIME_BLEND_A;
#if XDR_IQ_STEP && XDR_COMP_TRIAL
        const unsigned profile=gd->trial_compensation;
        if (profile>COMP_BASE && profile<=COMP_E4) {
            seconds=comp_trial[profile-1].seconds;
            gain=comp_trial[profile-1].gain;
        }
#endif
        const float deadtime = seconds * PWM_FREQ * period;
        // 相电流从桥臂流向电机为正，此时补回高侧丢失的导通时间。
        ticks_u += gd_deadtime_ticks(phase_current[0], deadtime, gain);
        ticks_v += gd_deadtime_ticks(phase_current[1], deadtime, gain);
        ticks_w += gd_deadtime_ticks(phase_current[2], deadtime, gain);
#if XDR_STEP_FF
        if (gd->step_active) {
            ticks_u += gd->step_ticks[0];
            ticks_v += gd->step_ticks[1];
            ticks_w += gd->step_ticks[2];
        }
#endif
    }
    uint16_t u = (uint16_t)(MATH_CLAMP(ticks_u, 0.0f, period) + 0.5f);
    uint16_t v = (uint16_t)(MATH_CLAMP(ticks_v, 0.0f, period) + 0.5f);
    uint16_t w = (uint16_t)(MATH_CLAMP(ticks_w, 0.0f, period) + 0.5f);
    return (tPwmFrame){{u, v, w}, pwm_sector(u, v, w)};
}

void gd_commit_pwm(tGateDrv *gd, const tPwmFrame *frame) {
    const bool active = frame != NULL;
    if (active && frame->sector > 6U) {
        gd_trip(gd, FAULT_OBS_RUN);
        return;
    }
    const uint16_t neutral = (gd->pwm_arr + 1U) / 2U;
    gd->ticU = active ? frame->compare[0] : neutral;
    gd->ticV = active ? frame->compare[1] : neutral;
    gd->ticW = active ? frame->compare[2] : neutral;
    // All three preloads must be written on the descending half-cycle.
    // A release still writes neutral compares after the outputs are disabled.
    if (active && (LL_TIM_GetDirection(TIM1) != LL_TIM_COUNTERDIRECTION_DOWN ||
                   LL_TIM_IsActiveFlag_UPDATE(TIM1) || TIM1->CNT <= 128U)) {
        gd->sp.reason = FRAME_PWM_LATE;
        gd_trip(gd, FAULT_CURRENT_SAMPLE);
        return;
    }
    pwm_set_compare(&gd->pd, gd->ticU, gd->ticV, gd->ticW);
    if (active && (LL_TIM_IsActiveFlag_UPDATE(TIM1) ||
                   LL_TIM_GetDirection(TIM1) != LL_TIM_COUNTERDIRECTION_DOWN)) {
        gd->sp.reason = FRAME_PWM_LATE;
        gd_trip(gd, FAULT_CURRENT_SAMPLE);
        return;
    }
    gd->sector = active ? frame->sector : 0;
}

static inline uint32_t sampling_margin(void) {
    return CUR_HALF_TICKS + (uint32_t)((GATE_T_DIED + GATE_T_NOISE) * 170000000.0f + 1.0f);
}

float gd_modulation_limit(const tGateDrv *gd) {
    // Centered SVPWM: maximum middle compare = ARR*(0.5 + sqrt(3)*M/4).
    // Reserve compensation and rounding before the strict window check.
    float guard = sampling_margin() + GD_MAX_COMP_S * PWM_FREQ * gd->pwm_arr + 2.0f;
    return MATH_CLAMP((0.5f - guard / gd->pwm_arr) * (4.0f * MATH_INSQRT3), 0.0f, 1.0f);
}

// Called at TIM1 valley after the new PWM compares have latched.
bool gd_arm_current(tGateDrv *gd) {
    gd->applied = (tPwmFrame){{gd->ticU, gd->ticV, gd->ticW}, gd->sector};
    bool idle = !gd->enable;
    tCurrentPair next = sample_pair(gd->sector);
    if (idle) {
        // One settling frame plus 32 zero samples per physical path.
        next = (tCurrentPair)((gd->sp.sequence / 33U) % 3U);
    }
#if defined(XDR_MIT_ACCEPTANCE) && XDR_MIT_ACCEPTANCE == 2
    // C6 scope trial only. Calibrate all four paths before holding ADC1=V, ADC2=U.
    if (gd->sp.zero_ready) next = PAIR_UV;
#endif
    if (!idle) {
#if defined(XDR_FIXED_PAIR) && defined(XDR_LOCKED_SWEEP) && XDR_LOCKED_SWEEP == 6
        // Locked bench only. Do not change idle offset calibration or window checks.
#if XDR_FIXED_PAIR == 5
        next = PAIR_VW; // V5.4 fixed V-high, no mux changes during drive
#elif XDR_FIXED_PAIR == 3 || XDR_FIXED_PAIR == 4
        // V5.2. Change only the ADC routing every 256 PWM periods.
        next = (tCurrentPair)((gd->sp.sequence / 256u) % 3u);
#else
        _Static_assert(XDR_FIXED_PAIR >= PAIR_UW && XDR_FIXED_PAIR <= PAIR_UV, "invalid test pair");
        next = (tCurrentPair)XDR_FIXED_PAIR;
#endif
#endif
        // PWM1 low side must conduct for the entire burst on both selected shunts.
        uint32_t a = next == PAIR_UV ? gd->ticV : gd->ticW;
        uint32_t b = next == PAIR_VW ? gd->ticV : gd->ticU;
        const uint32_t margin = sampling_margin();
        if (a + margin >= gd->pwm_arr || b + margin >= gd->pwm_arr) {
            gd->sp.reason = FRAME_WINDOW;
            gd_trip(gd, FAULT_CURRENT_SAMPLE);
            return false;
        }
    }
    tFrameStatus status = sample_arm(&gd->sp, next);
    if (status == FRAME_VALID)
        return true;
    gd_capture_current(gd, (tCurrentFrame){.status = status});
    return false;
}

bool gd_capture_current(tGateDrv *gd, tCurrentFrame frame) {
    bool idle = !gd->enable;
    tFrameStatus status = sample_capture(&gd->sp, frame,
        idle && (gd->fault == FAULT_NONE || !gd->sp.zero_ready));
#if XDR_IQ_STEP
    if (status != FRAME_VALID) {
        pwm_maxima.error_peak = pwm_maxima.last_peak;
        pwm_maxima.error_reason = gd->sp.reason;
        pwm_maxima.error_phase = pwm_timing.phase;
        pwm_maxima.error_enabled = gd->enable;
    }
#endif
    if (status == FRAME_ERROR) {
        gd_trip(gd, FAULT_CURRENT_SAMPLE);
        return false;
    }
    if (status != FRAME_VALID)
        return false;
    gd->sampled = gd->applied;
    if (!idle) {
        for (unsigned i = 0; i < 3U; ++i) {
            if (!(fabsf(gd->sp.cur[i]) <= gd->max_current)) {
                gd_trip(gd, FAULT_OVERCURRENT);
                return false;
            }
        }
        if (gd->startup_pending) --gd->startup_pending;
    }
    return true;
}

void gd_read_sample(const tGateDrv *gd, float is[3], float *vbus) {
    for (unsigned i = 0; i < 3U; ++i)
        is[i] = gd->sp.cur[i];
    *vbus = gd->Vbus;
}

void gd_read_completed_sample(const tGateDrv *gd, float is[3], float *vbus) {
    gd_read_sample(gd, is, vbus);
    (void)gd->sp.handle->ops->get_vt(gd->sp.handle->dev, vbus, NULL);
}
