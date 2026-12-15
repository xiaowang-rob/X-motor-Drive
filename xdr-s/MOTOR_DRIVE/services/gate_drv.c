#include "gate_drv.h"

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
    pwm_power_on(&gd->pd, true);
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
    if (!gd->sample_ready)
        return FAULT_OBS_RUN;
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
    return gd->fault == FAULT_NONE && (gd->enable || gd_idle_ok(gd));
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
    gd->Temp = gd->sp.temperature;
    gd->sample_ready = gd->sp.dstate == DEV_RUNNING;
    eFault fault = gd_check(gd, gd->enable ? current : 0.0f);
    // A board powered only by USB must still allow telemetry and configuration.
    if (gd->enable || fault == FAULT_OVERVOLTAGE || fault == FAULT_OVERTEMP)
        gd_trip(gd, fault);
}

void gd_pwmenable(tGateDrv *gd, bool en) {
    uint32_t token = bsp_critical_enter();
    gd->enable = en && gd_can_enable(gd);
    pwm_enable(&gd->pd, gd->enable);
    bsp_critical_exit(token);
}

#define GD_DEADTIME_COMP_S 100e-9f // 软件补偿试调值，独立于采样时序
// 电流在 ±0.4 A 内线性过渡，避免相电流过零时补偿方向跳变。
#define GD_DEADTIME_BLEND_A 0.4f

static inline float gd_deadtime_ticks(float current, float deadtime_ticks) {
    if (!isfinite(current))
        return 0.0f;
    return deadtime_ticks *
           MATH_CLAMP(current * (1.0f / GD_DEADTIME_BLEND_A), -1.0f, 1.0f);
}

void gd_output(tGateDrv *gd, bool active, float Du, float Dv, float Dw,
               const float phase_current[3]) {
    const float period = (float)gd->pwm_arr;
    float ticks_u = Du * period;
    float ticks_v = Dv * period;
    float ticks_w = Dw * period;
    const bool zero_command = Du == Dv && Dv == Dw;
    // 零指令保持三相比较值相同，避免余流经补偿产生新的线电压。
    // Skip compensation until the first active sector.
    if (!zero_command && phase_current && gd->enable && gd->sector != 0U) {
        const float deadtime = GD_DEADTIME_COMP_S * PWM_FREQ * period;
        // 相电流从桥臂流向电机为正，此时补回高侧丢失的导通时间。
        ticks_u += gd_deadtime_ticks(phase_current[0], deadtime);
        ticks_v += gd_deadtime_ticks(phase_current[1], deadtime);
        ticks_w += gd_deadtime_ticks(phase_current[2], deadtime);
    }
    gd->ticU = (uint16_t)(MATH_CLAMP(ticks_u, 0.0f, period) + 0.5f);
    gd->ticV = (uint16_t)(MATH_CLAMP(ticks_v, 0.0f, period) + 0.5f);
    gd->ticW = (uint16_t)(MATH_CLAMP(ticks_w, 0.0f, period) + 0.5f);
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
    gd->sector = pwm_sector(gd->ticU, gd->ticV, gd->ticW);
}

static inline uint32_t sampling_margin(void) {
    return CUR_HALF_TICKS + (uint32_t)((GATE_T_DIED + GATE_T_NOISE) * 170000000.0f + 1.0f);
}

float gd_modulation_limit(const tGateDrv *gd) {
    // Centered SVPWM: maximum middle compare = ARR*(0.5 + sqrt(3)*M/4).
    // Reserve compensation and rounding before the strict window check.
    float guard = sampling_margin() + GD_DEADTIME_COMP_S * PWM_FREQ * gd->pwm_arr + 2.0f;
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
    } else {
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
