#include "app_main.h"
#include "app_cmd.h"

#include "bsp_adc.h"
#include "bsp_config.h"
#include "bsp_critical.h"
#include "bsp_math.h"
#include "bsp_mcu.h"
#include "gate_drv.h"

static tMotorCtrl motor;
static bool motor_ready;
static tProtectionManager pro_manager;
static tParamService param;
static tGateDrv gate_drv;
static tEncManager enc_manager;
static tComm comm;
static tObsDataService obs_service;

#define ENC_CAL_DIV 20U
#define ENC_CAL_MAX_SAMPLE_AGE_US 5000U

static struct {
    volatile bool active;
    eCalibrationResult result;
    float limit, raw_prev, position;
    uint32_t last_sample_us, last_command_us;
    unsigned tick_div;
} spi_cal;

// PWM 顶点记录采样时正在生效的比较值；谷点读取已完成的 ADC 序列。
static struct {
    uint16_t compare[3];
    uint8_t sector;
    bool armed, ready;
    tMcSample sample;
} diagnostic_frame;

static bool motor_diagnostic_running(void) {
    return motor.rl.state == MOTOR_RL_RUNNING && motor.rl.diagnostic;
}

static const tAppCmdServices cmd_services = {
    .comm = &comm,
    .enc = &enc_manager,
    .obs = &obs_service,
    .param = &param,
    .protection = &pro_manager,
    .motor = &motor,
    .current_zero_ready = &gate_drv.sp.zero_ready,
    .motor_ready = &motor_ready,
};

static eCalibrationResult start_spi_calibration(float current, float velocity) {
    if (!isfinite(current) || current <= 0.0f ||
        current > motor.param.motor_rated_current || current > pro_manager.max_current ||
        !isfinite(velocity) || velocity < 0.1f)
        return CAL_INVALID_REQUEST;
    if (motor.mode != MOTOR_IDLE || spi_cal.active)
        return CAL_BUSY;
    if (!enc_manager.enc_active || !gate_drv.sp.zero_ready ||
        pro_manager.fault != FAULT_NONE || motor.param.enc_chip != enc_manager.active_spi_chip ||
        param.value.motor_polepairs != motor.param.motor_polepairs)
        return CAL_NOT_READY;

    const tEncSample sample = enc_manager.raw_sample;
    if (!sample.referenced || bsp_elapsed_us(bsp_time_us(), sample.ts_us) > ENC_CAL_MAX_SAMPLE_AGE_US)
        return CAL_ENCODER_SIGNAL;

    const bool regulate_current = motor.param.enc_chip == ENC_MT6816;
    const float rs = motor.param.motor_rs;
    const float ld = motor.param.motor_ld, lq = motor.param.motor_lq;
    if (regulate_current && (!tune_positive(rs) || !tune_positive(ld) || !tune_positive(lq)))
        return CAL_NOT_READY;

    const float dt = T_PWM * ENC_CAL_DIV;
    const uint8_t pole_pairs = motor.param.motor_polepairs;
    const float speed = fminf(velocity, fminf(2.0f, 20.0f / pole_pairs));
    const float travel = MATH_2PI + 0.02f;
    const float fit_max_rms_e = 0.18f; // 电角度 rad，供正反扫各自判定
    tEncCal_cfg cfg = {
        .adapt = {.i_target_max = 0.55f * current, .duty_max = 0.20f,
                  .settle_ticks = (uint32_t)(0.010f / dt)},
        .align_ticks = (uint32_t)(0.30f / dt),
        .timeout_ticks = (uint32_t)((travel / speed + 10.0f) / dt),
        .delta_e = speed * pole_pairs * dt,
        .sample_step_e = MATH_PI / 18.0f,
        .travel_pos = travel,
        .pole_pairs_expected = pole_pairs,
        .fit_max_mse = fit_max_rms_e * fit_max_rms_e,
    };
    enc_cal_init(&enc_manager.calibration, cfg);
    if (enc_manager.calibration.state != TO_RUNNING)
        return CAL_INVALID_REQUEST;

    const tCmdCfg openloop = {.mode = MOTOR_OPENLOOP};
    uint32_t token = bsp_critical_enter();
    bool started = motor_cmd_cfg(&motor, &openloop);
    if (started) {
        if (regulate_current) {
            // Voltage-form PI: Kp = L*wc, Ki = Rs*wc, with a 100 Hz initial target.
            const float bandwidth = MATH_2PI * 100.0f;
            const float pwm_dt = motor.timing.dt;
            // Match the observed fixed-duty sweep excitation while retaining the hard limit.
            const float target = 0.7080f * current;
            pi_init(&motor.enc_current.d, ld * bandwidth, rs * bandwidth, pwm_dt, 0.0f, 0.0f);
            pi_init(&motor.enc_current.q, lq * bandwidth, rs * bandwidth, pwm_dt, 0.0f, 0.0f);
            motor.enc_current.reference = 0.0f;
            motor.enc_current.ramp_step = target * pwm_dt / 0.10f;
            motor.enc_current.target = target;
            enc_manager.calibration.duty_locked = true;
        }
        spi_cal.limit = current;
        spi_cal.raw_prev = spi_cal.position = sample.angle_rad;
        spi_cal.last_sample_us = sample.ts_us;
        spi_cal.last_command_us = sample.ts_us;
        spi_cal.tick_div = 0U;
        spi_cal.result = CAL_ABORTED;
        motor.sensor.current_alpha = 1.0f;
        spi_cal.active = true;
    }
    bsp_critical_exit(token);
    return started ? CAL_OK : CAL_BUSY;
}

eCalibrationResult app_observer_cal_start(float current, float velocity) {
    const tParameter *configured = &param.value;
    const tParameter *active = &motor.param;
    if (configured->sensorless != SENSORLESS_NONE || configured->rotor_enc != ENC_SPI ||
        configured->enc_chip > ENC_AS5047)
        return CAL_UNSUPPORTED;
    if (active->sensorless != configured->sensorless ||
        active->rotor_enc != configured->rotor_enc || active->enc_chip != configured->enc_chip)
        return CAL_NOT_READY;
    return start_spi_calibration(current, velocity);
}

void app_enc_cal_abort(eCalibrationResult result) {
    uint32_t token = bsp_critical_enter();
    if (spi_cal.active) {
        motor_stop(&motor);
        motor.sensor.current_alpha = motor.param.cfalpha;
        spi_cal.result = result;
        spi_cal.active = false;
    }
    bsp_critical_exit(token);
}

bool app_enc_cal_finished(eCalibrationResult *result) {
    if (spi_cal.active)
        return false;
    *result = spi_cal.result;
    return true;
}

bool app_enc_cal_apply(void) {
    const tEncCal_ctx *cal = &enc_manager.calibration;
    if (spi_cal.active || spi_cal.result != CAL_OK || cal->state != TO_DONE)
        return false;

    tParameter candidate = motor.param;
    candidate.theta_offset = cal->out.theta_offset;
    candidate.positive_dir = cal->out.direction;
    uint32_t token = bsp_critical_enter();
    bool applied = motor_config(&motor, &candidate);
    if (applied)
        em_apply_calibration(&enc_manager, &candidate);
    bsp_critical_exit(token);
    if (applied) {
        param.value.theta_offset = candidate.theta_offset;
        param.value.positive_dir = candidate.positive_dir;
    }
    return applied;
}

static void tick_spi_calibration(void) {
    if (!(motor.vbus >= pro_manager.min_voltage)) {
        app_enc_cal_abort(CAL_UNDERVOLTAGE);
        return;
    }
    if (motor.vbus > pro_manager.max_voltage) {
        app_enc_cal_abort(CAL_OVERVOLTAGE);
        return;
    }
    if (gate_drv.Temp > pro_manager.max_temp) {
        app_enc_cal_abort(CAL_OVERTEMP);
        return;
    }
    for (unsigned phase = 0; phase < 3; ++phase) {
        if (!(fabsf(motor.sensor.is[phase]) <= spi_cal.limit)) {
            app_enc_cal_abort(CAL_OVERCURRENT);
            return;
        }
    }

    const tEncSample sample = enc_manager.raw_sample;
    const uint32_t now = bsp_time_us();
    const uint32_t sample_age = bsp_elapsed_us(now, sample.ts_us);
    if (!sample.referenced || sample_age > ENC_CAL_MAX_SAMPLE_AGE_US) {
        app_enc_cal_abort(CAL_ENCODER_SIGNAL);
        return;
    }
    if (++spi_cal.tick_div < ENC_CAL_DIV || !motor.pwm.enabled)
        return;
    const uint32_t pwm_apply_us =
        (uint32_t)(motor.timing.dt * (motor.timing.medium_div + 1U) * 1e6f);
    if (sample.ts_us == spi_cal.last_sample_us ||
        bsp_elapsed_us(now, spi_cal.last_command_us) < sample_age + pwm_apply_us)
        return;
    spi_cal.tick_div = 0U;
    spi_cal.last_sample_us = sample.ts_us;
    spi_cal.position += MATH_ANGLE_PI(sample.angle_rad - spi_cal.raw_prev);
    spi_cal.raw_prev = sample.angle_rad;

    tEncCal_ctx *cal = &enc_manager.calibration;
    const uint8_t previous_step = cal->step;
    eTuneOneState state = enc_cal_update(cal, spi_cal.position, motor.sensor.i_dq.d);
    if (motor.enc_current.target > 0.0f && previous_step == 0U && cal->step == 1U &&
        (!(fabsf(motor.sensor.i_dq.d - motor.enc_current.target) <=
             0.20f * motor.enc_current.target) ||
         !(fabsf(motor.sensor.i_dq.q) <= 0.20f * motor.enc_current.target))) {
        app_enc_cal_abort(CAL_INVALID_DATA);
        return;
    }
    if (state != TO_RUNNING) {
        eCalibrationResult result = CAL_ENCODER_FIT;
        if (state == TO_DONE)
            result = CAL_OK;
        else if (state == TO_TIMEOUT)
            result = CAL_TIMEOUT;
        else if (state == TO_DATA_IMBALANCE)
            result = CAL_ENCODER_POLE_PAIRS;
        app_enc_cal_abort(result);
        return;
    }

    // 开环命令由中频槽接收；只用在下一次命令生效后采到的角度。
    tCmdValue command = {.mode = MOTOR_OPENLOOP};
    command.value.openloop.value = cal->cmd.theta_e;
    command.value.openloop.duty = cal->cmd.duty;
    if (motor_cmd_set(&motor, &command))
        spi_cal.last_command_us = bsp_time_us();
    else
        app_enc_cal_abort(CAL_ABORTED);
}

static void motor_read_sample(tMcSample *sample) {
    if (motor_diagnostic_running()) {
        *sample = diagnostic_frame.sample;
        sample->angle = enc_manager.theta_r;
        return;
    }

    const bool calibrating = motor.rl.state == MOTOR_RL_RUNNING;
    gd_read_sample(&gate_drv, sample->current, &sample->vbus, calibrating || spi_cal.active);
    if (calibrating) {
        sample->pwm_compare[0] = gate_drv.ticU;
        sample->pwm_compare[1] = gate_drv.ticV;
        sample->pwm_compare[2] = gate_drv.ticW;
        sample->pwm_period = gate_drv.pwm_arr;
    }
    sample->angle = enc_manager.theta_r;
}

static void motor_enable(bool enable) {
    if (!enable)
        diagnostic_frame.armed = diagnostic_frame.ready = false;
    gd_pwmenable(&gate_drv, enable);
}

static void motor_set_pwm(const tPwm *pwm) {
    const float *phase_current = pwm->enabled && motor.rl.state != MOTOR_RL_RUNNING && !spi_cal.active ?
        motor.sensor.is : NULL;
    gd_output(&gate_drv, pwm->duty[0], pwm->duty[1], pwm->duty[2], phase_current);
}

static void motors_main_tick(void) {
    if (!motor_diagnostic_running()) {
        motor_tick(&motor);
        if (spi_cal.active)
            tick_spi_calibration();
        return;
    }

    xmc_debug_t *debug = &motor.rl.spectral.debug;
    const bool have_sample = diagnostic_frame.ready;
    if (diagnostic_frame.armed && !have_sample) {
        ++debug->missed_frames;
        debug->last_stage = motor.rl.spectral.phase;
        motor_rl_abort(&motor, CAL_SAMPLE_SYNC);
        return;
    }

    // CCR 预装载在上一个谷点生效，这里必须在本拍更新占空比之前留档。
    diagnostic_frame.compare[0] = gate_drv.ticU;
    diagnostic_frame.compare[1] = gate_drv.ticV;
    diagnostic_frame.compare[2] = gate_drv.ticW;
    diagnostic_frame.sector = gate_drv.sector;
    diagnostic_frame.armed = true;
    diagnostic_frame.ready = false;
    (void)bsp_adc_take_current_frame();

    if (have_sample) {
        ++debug->paired_frames;
        motor_tick(&motor);
    }
}

static void capture_diagnostic_frame(void) {
    if (!motor_diagnostic_running() || !diagnostic_frame.armed ||
        !bsp_adc_take_current_frame())
        return;

    tMcSample *sample = &diagnostic_frame.sample;
    gd_read_completed_sample(&gate_drv, sample->current, &sample->vbus, diagnostic_frame.sector);
    sample->pwm_period = gate_drv.pwm_arr;
    xmc_debug_t *debug = &motor.rl.spectral.debug;
    debug->last_sample_sector = diagnostic_frame.sector;
    for (unsigned phase = 0; phase < 3; ++phase) {
        sample->pwm_compare[phase] = diagnostic_frame.compare[phase];
        debug->last_sample_compare[phase] = sample->pwm_compare[phase];
    }
    diagnostic_frame.ready = true;
}

const static tMotorOps motor_ops = {
    .read_sample = motor_read_sample,
    .set_enable = motor_enable,
    .write_pwm = motor_set_pwm,
};

const static tObsData obs_data = {
    .current_u = &motor.sensor.is[0],
    .current_v = &motor.sensor.is[1],
    .current_w = &motor.sensor.is[2],
    .current_d = &motor.sensor.i_dq.d,
    .current_q = &motor.sensor.i_dq.q,
    .current_d_ref = &motor.ctrl.iref.d,
    .current_q_ref = &motor.ctrl.iref.q,
    .current_fb = &motor.ctrl.current_fb,
    .current_ref = &motor.ctrl.current_ref,
    .duty = &motor.ctrl.duty_output,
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

void PM_error_Callback(tProtectionManager *pm) {
    //   B错误处理--日志模块还得优化

    // log_data_save(&pro_manager);
    //  TODO: 添加错误处理
    //   log_data_write();
    //  TODO: 添加警告处理
    //   log_data_write();
}

bool app_main_init(void) {
    bsp_time_init();

    // 如果是需要初始化的存储器 需要提前初始化

    // 初始化参数服务+读参数
    if (!param_init(&param))
        return false;
    // 初始化保护服务
    if (!protection_init(&pro_manager))
        return false;
    // 初始化观测服务 挂钩观测变量地址
    dm_data_init(&obs_service, &obs_data);
    // 驱动通讯初始化
    if (!comm_init(&comm))
        return false;
    // 栅极驱动模块初始化
    return gd_init(&gate_drv);
}

bool app_main_config(void) {
    if (!motor_config(&motor, &param.value))
        return false;

    protection_config(&pro_manager, &param.value);
    return true;
}

static void app_param_apply(void) {
    pwm_register_callback(NULL,NULL);
    // 配置保护服务
    protection_config(&pro_manager, &param.value);
    // 配置电机控制总线
    bool bus_ready = comm_motor_start(&comm, &param.value);
    // 编码器初始化
    bool encoder_ready = em_init(&enc_manager, &param.value);
    motor_ready = bus_ready && encoder_ready;
    // 电机算法初始化
    tMotorTiming motor_timing = {
        .dt = T_PWM,
        .medium_div = 10,
    };
    motor_init(&motor, &param.value, &motor_timing, &motor_ops);
    pwm_register_callback(motors_main_tick, capture_diagnostic_frame);
}

void app_main_start(void) {
    app_param_apply();
    while (1) {
        // 通讯
        app_cmd_loop_task(&cmd_services);
        // 编码器任务
        em_loop_task(&enc_manager);
        //  栅极驱动任务
        gd_loop_task(&gate_drv);
        // 保护
        protection_loop_task(&pro_manager, &motor, &obs_data);
        if (pro_manager.fault != FAULT_NONE) {
            if (motor.rl.state == MOTOR_RL_RUNNING)
                motor_rl_abort(&motor, CAL_PROTECTION);
            app_enc_cal_abort(CAL_PROTECTION);
        }
    }
}
