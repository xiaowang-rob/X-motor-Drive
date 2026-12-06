#include "mc_motor.h"
#include "bsp_critical.h"

#define RL_DUTY_MAX 0.5f             // 留出同幅值 HFI 叠加所需调制余量
#define RS_WINDOW_MS 16.0f            // 12 个窗口构成单程线性扫幅
#define RS_TRANSITION_MS 600.0f      // 以低点励磁拖动 120° 电角
#define RS_SEARCH_RANGE_TIME_S 4.0f  // 搜索时从零扫到占空比上限的时间
#define RS_ALIGN_MS 250.0f           // 高点励磁建立后等待转子稳定
#define RS_RANGE_MIN 0.02f           // 电阻合理下限 (Ω)
#define RS_RANGE_MAX 10.0f           // 电阻合理上限 (Ω)
#define RS_PHASE_DIFF_THR_COEF 0.1f  // 三相电阻差异阈值 = 0.1

#define LS_INJECT_FREQ_HZ 1000U // 注入频率 (Hz)
#define LS_ALIGN_MS 100.0f      // 对齐持续时间
#define LS_RANGE_MIN 20e-6f     // 电感合理下限(H)
#define LS_RANGE_MAX 300e-6f    // 电感合理上限 (H)
#define LS_AVG_CYCLES 5         // 平均滤波次数

bool motor_rl_start(tMotorCtrl *motor, float current, tMotorRlLimits limits) {
    tMotorRl *tune = &motor->rl;
    if (motor->mode != MOTOR_IDLE || !isfinite(current) ||
        current <= 0.0f || current > motor->param.motor_rated_current ||
        !(current <= limits.max_current && limits.min_voltage > 0.0f &&
          limits.max_voltage > limits.min_voltage))
        return false;

    float ts = motor->timing.dt;
    float samples = 1.0f / (LS_INJECT_FREQ_HZ * ts);
    uint16_t n = (uint16_t) fminf(65535.0f, fmaxf(8.0f, samples + 0.5f));
    tTune_rl_cfg cfg = {
        .current_limit = current,
        .duty_max = RL_DUTY_MAX,
        .dt = ts,
        .search_duty_step = RL_DUTY_MAX * ts / RS_SEARCH_RANGE_TIME_S,
        .window_ticks = (uint32_t)(RS_WINDOW_MS / 1000.0f / ts),
        .transition_ticks = (uint32_t)(RS_TRANSITION_MS / 1000.0f / ts),
        .rs_align_ticks = (uint32_t)(RS_ALIGN_MS / 1000.0f / ts),
        .ls_align_ticks = (uint32_t)(LS_ALIGN_MS / 1000.0f / ts),
        .timeout_ticks = (uint32_t) (10.0f / ts),
        .rs_min = RS_RANGE_MIN,
        .rs_max = RS_RANGE_MAX,
        .rs_phase_diff_thr_coef = RS_PHASE_DIFF_THR_COEF,
        .omega_h = MATH_2PI / (n * ts),
        .omega_dt = MATH_2PI / n,
        .n_per_cycle = n,
        .avg_cycles = LS_AVG_CYCLES,
        .ls_min = LS_RANGE_MIN,
        .ls_max = LS_RANGE_MAX,
    };
    tune_rl_init(&tune->rl_ctx, cfg);
    if (tune->rl_ctx.state != TO_RUNNING)
        return false;

    const tCmdCfg config = {.mode = MOTOR_OPENLOOP};
    uint32_t token = bsp_critical_enter();
    bool accepted = motor_cmd_cfg(motor, &config);
    if (accepted) {
        motor->sensor.current_alpha = 1.0f;
        tune->result = CAL_OK;
        tune->limits = limits;
        tune->state = MOTOR_RL_RUNNING;
    }
    bsp_critical_exit(token);
    return accepted;
}

void motor_rl_abort(tMotorCtrl *motor, eCalibrationResult result) {
    uint32_t token = bsp_critical_enter();
    if (motor->rl.state == MOTOR_RL_RUNNING) {
        motor_stop(motor);
        motor->rl.result = result;
    }
    bsp_critical_exit(token);
}

bool mc_rl_tick(tMotorCtrl *motor, const tMcSample *sample) {
    tMotorRl *tune = &motor->rl;
    if (!(motor->vbus >= tune->limits.min_voltage)) {
        motor_rl_abort(motor, CAL_UNDERVOLTAGE);
        return false;
    }
    if (motor->vbus > tune->limits.max_voltage) {
        motor_rl_abort(motor, CAL_OVERVOLTAGE);
        return false;
    }
    for (unsigned i = 0; i < 3; ++i) {
        if (!(fabsf(motor->sensor.is[i]) <= tune->limits.max_current)) {
            motor_rl_abort(motor, CAL_OVERCURRENT);
            return false;
        }
    }
    if (!motor->pwm.enabled)
        return true;

    // 去掉共模后，用与当前采样同一拍的相占空比重构 αβ 电压。
    float uv, uw, vw, voltage_step = 0.0f;
    if (sample->pwm_period != 0U) {
        const uint16_t *compare = sample->pwm_compare;
        voltage_step = motor->vbus / sample->pwm_period;
        uv = ((int)compare[0] - (int)compare[1]) * voltage_step;
        uw = ((int)compare[0] - (int)compare[2]) * voltage_step;
        vw = ((int)compare[1] - (int)compare[2]) * voltage_step;
    } else {
        const float *duty = motor->pwm.duty;
        uv = (duty[0] - duty[1]) * motor->vbus;
        uw = (duty[0] - duty[2]) * motor->vbus;
        vw = (duty[1] - duty[2]) * motor->vbus;
    }
    float ua = (uv + uw) / 3.0f;
    float ub = vw * MATH_INSQRT3;
    float sin = motor->sensor.sin, cos = motor->sensor.cos;
    eTuneOneState state = tune_rl_update(&tune->rl_ctx,
                                       motor->sensor.i_dq.d,
                                       motor->sensor.i_dq.q,
                                       ua * cos + ub * sin,
                                       ub * cos - ua * sin, voltage_step);
    if (state != TO_RUNNING) {
        eCalibrationResult result;
        switch (state) {
            case TO_DONE: result = CAL_OK; break;
            case TO_DATA_IMBALANCE: result = CAL_IMBALANCE; break;
            case TO_DATA_NOISE: result = CAL_NOISE; break;
            case TO_RS_CROSS_CURRENT: result = CAL_RS_CROSS_CURRENT; break;
            case TO_RS_FIT_RESIDUAL: result = CAL_RS_FIT_RESIDUAL; break;
            case TO_LS_WEAK_SIGNAL: result = CAL_LS_WEAK_SIGNAL; break;
            case TO_TIMEOUT: result = CAL_TIMEOUT; break;
            default: result = CAL_INVALID_DATA; break;
        }
        tune->rl_vbus = motor->vbus;
        motor_stop(motor);
        tune->result = result;
        tune->state = state == TO_DONE ? MOTOR_RL_DONE : MOTOR_RL_FAILED;
        return false;
    }

    tCmdValue next = {.mode = MOTOR_OPENLOOP};
    next.value.openloop.value = tune->rl_ctx.cmd.theta_e;
    next.value.openloop.duty = tune->rl_ctx.cmd.duty;
    // This command belongs to the next PWM period, not the motion slot.
    motion_accept(&motor->motion, &next, &motor->param);
    return true;
}

bool motor_rl_apply(tMotorCtrl *motor, tParameter *param) {
    const tMotorRl *tune = &motor->rl;
    if (tune->state != MOTOR_RL_DONE)
        return false;

    tParameter candidate = *param;
    tParameter *p = &candidate;
    float Vbus = tune->rl_vbus;
    float pwm_hz = 1.0f / motor->timing.dt;
    p->motor_rs = tune->rl_ctx.out.rs;
    p->motor_ld = tune->rl_ctx.out.ldq[0];
    p->motor_lq = tune->rl_ctx.out.ldq[1];

    // 内环参数经验公式  电流环带宽系数重新整定之后默认为0.5
    // 服务后面的校准过程
    p->clbw_coef = 0.5f;
    float fn_d = 1 / (MATH_2PI * p->motor_ld / p->motor_rs);
    p->dclbw = MATH_2PI * (2 * fn_d < pwm_hz / 10 ? 2 * fn_d : pwm_hz / 10);
    p->dclkp = p->clbw_coef * p->dclbw * p->motor_ld * MATH_SQRT3 / Vbus;
    p->dclki = p->clbw_coef * p->dclbw * p->motor_rs * MATH_SQRT3 / Vbus;

    float fn_q = 1 / (MATH_2PI * p->motor_lq / p->motor_rs);
    p->qclbw = MATH_2PI * (2 * fn_q < pwm_hz / 10 ? 2 * fn_q : pwm_hz / 10);
    p->qclkp = p->clbw_coef * p->qclbw * p->motor_lq * MATH_SQRT3 / Vbus;
    p->qclki = p->clbw_coef * p->qclbw * p->motor_rs * MATH_SQRT3 / Vbus;

    // 取电流环开环截止频率 (Hz)
    float f_c_open = fminf(p->dclbw, p->qclbw) / MATH_2PI;

    // 设计滤波截止频率：取开环截止频率的 4倍
    float f_filter = 4.0f * f_c_open;

    // 上下限约束
    float f_sw = pwm_hz; // 这里和电流环同频
    float f_max = f_sw / 8.0f; // 最大允许滤波截止频率（保证滤除开关纹波）
    float f_min = 2.0f * f_c_open; // 最小允许值（避免影响环路）

    if (f_filter > f_max)
        f_filter = f_max;
    if (f_filter < f_min)
        f_filter = fminf(f_min, f_max);

    // 计算一阶低通滤波系数 alpha
    p->cfalpha = 1.0f - expf(-MATH_2PI * f_filter / f_sw);

    if (!motor_config(motor, &candidate))
        return false;
    *param = candidate;
    return true;
}
