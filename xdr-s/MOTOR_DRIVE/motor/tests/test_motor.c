#include "mc_motor.h"
#include "bsp_math.h"
#include "bsp_critical.h"

#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define NEAR(a, b, eps) assert(fabs((double)(a) - (double)(b)) <= (eps))

typedef struct {
    tMotorCtrl *motor;
    tMcSample sample;
    tPwm written;
    unsigned writes, enables, lock_calls, depth, interrupt_at_lock;
    bool enabled, interrupt_restart, blocked, trip_on_write;
} tMock;

static tMock *active_mock;

static void read_sample(tMcSample *sample) {
    tMock *h = active_mock;
    *sample = h->sample;
}

static void write_pwm(const tPwm *pwm) {
    tMock *h = active_mock;
    h->written = *pwm;
    ++h->writes;
    if (h->trip_on_write && pwm->enabled) {
        h->trip_on_write = false;
        motor_stop(h->motor);
        return;
    }
    for (unsigned i = 0; i < 3; ++i)
        assert(isfinite(pwm->duty[i]) && pwm->duty[i] >= 0 && pwm->duty[i] <= 1);
}

static bool can_enable(void) { return !active_mock->blocked; }

static void set_enable(bool enable) {
    tMock *h = active_mock;
    if (enable) {
        assert(h->writes > 0); /* PWM 必须在使能之前写入。 */
        ++h->enables;
    }
    h->enabled = enable;
}

uint32_t bsp_critical_enter(void) {
    tMock *h = active_mock;
    ++h->lock_calls;
    /* 模拟在进入临界区之前被高优先级停机中断抢占。 */
    if (h->interrupt_at_lock == h->lock_calls) {
        h->interrupt_at_lock = 0;
        motor_stop(h->motor);
        if (h->interrupt_restart) {
            tCmdCfg cfg = {.mode = MOTOR_CURRENT_MODE};
            motor_cmd_cfg(h->motor, &cfg);
        }
    }
    return h->depth++;
}

void bsp_critical_exit(uint32_t token) {
    tMock *h = active_mock;
    assert(h->depth == token + 1u);
    h->depth = (unsigned)token;
}

static tParameter parameters(void) {
    tParameter p = {
#define DEFAULT(id, field, type, value) .field = value,
        PARAM_FIELDS(DEFAULT)
#undef DEFAULT
    };
    p.rotor_enc = ENC_SPI;
    p.positive_dir = true;
    p.motor_ke = 0.2f;
    p.qclkp = p.dclkp = 0.1f;
    p.qclki = p.dclki = 1.0f;
    p.vlkp = 0.2f;
    p.vlki = 1.0f;
    p.plkp = 1.0f;
    p.plkd = 0.01f;
    p.mit_kpmax = 100.0f;
    p.mit_kdmax = 10.0f;
    p.mit_tmax = 1.0f;
    p.cfalpha = 1.0f;
    p.acceleration_limit = 2.0f;
    p.deceleration_limit = 4.0f;
    return p;
}

static void fixture(tMotorCtrl *m, tMock *h, tParameter p) {
    memset(h, 0, sizeof(*h));
    h->motor = m;
    h->sample.vbus = 24.0f;
    active_mock = h;
    tMotorOps port = {
        .read_sample = read_sample,
        .write_pwm = write_pwm,
        .can_enable = can_enable,
        .set_enable = set_enable
    };
    tMotorTiming timing = mc_timing_default(0.00005f);
    motor_init(m, &p, &timing, &port);
    assert(!h->enabled);
}

static void run_config(tMotorCtrl *m, tCmdCfg cfg, tCmdValue cmd) {
    assert(motor_cmd_cfg(m, &cfg));
    assert(m->mode == MOTOR_STARTING);
    assert(motor_cmd_set(m, &cmd));
    for (unsigned slot = 0; slot < 3; ++slot) {
        motor_tick(m);
        assert(m->mode == (slot < 2 ? MOTOR_STARTING : cfg.mode));
        assert(!m->pwm.enabled);
    }
    motor_tick(m);
    assert(m->mode == cfg.mode && m->pwm.enabled);
}

static void run(tMotorCtrl *m, tCmdValue cmd) {
    run_config(m, cmd_default(cmd.mode, &m->param), cmd);
}

/* 用三相线电压重建 alpha/beta，独立验证最终 PWM 的物理输出。 */
static tAb pwm_voltage(const tPwm *pwm, float bus) {
    float mean = (pwm->duty[0] + pwm->duty[1] + pwm->duty[2]) / 3.0f;
    return (tAb){(pwm->duty[0] - mean) * bus,
                 (pwm->duty[1] - pwm->duty[2]) * bus / sqrtf(3.0f)};
}

static void test_rotating_filter(void) {
    tParameter p = parameters();
    p.cfalpha = 0.3f;
    tMcSensor s;
    sensor_init(&s, &p, 0.00005f);
    for (int i=0; i<400; ++i) {
        float angle = (i%40)*MATH_2PI/40;
        float a = -sinf(angle), b = cosf(angle)*MATH_SQRT3_2;
        sensor_set_electrical_angle(&s,angle);
        sensor_current(&s,(float[3]){a,-a*0.5f+b,-a*0.5f-b});
        NEAR(s.is[0],a,1e-6);
        NEAR(s.i_dq.d,0,1e-5);
        NEAR(s.i_dq.q,1,1e-5);
    }
    sensor_current(&s,(float[3]){0});
    NEAR(s.i_dq.q,0.7f,1e-5);
    s.current_alpha=0;
    sensor_current(&s,(float[3]){0});
    NEAR(s.i_dq.q,0,1e-5);
}

static void test_current_transforms(void) {
    const float current[3] = {1.0f, 2.0f, -3.0f};
    tMcSensor sensor;
    tParameter p = parameters();
    sensor_init(&sensor, &p, 0.00005f);
    sensor_set_electrical_angle(&sensor, MATH_PI / 2);
    sensor_current(&sensor, current);
    NEAR(sensor.is[0], 1.0f, 1e-6);
    NEAR(sensor.is[1], 2.0f, 1e-6);
    NEAR(sensor.is[2], -3.0f, 1e-6);
    NEAR(sensor.i_dq.d, 5.0f * MATH_INSQRT3, 1e-5);
    NEAR(sensor.i_dq.q, -1.0f, 1e-5);

    sensor_set_electrical_angle(&sensor, 0);
    sensor_current(&sensor, (float[3]){1.0f, -0.5f, -0.5f});
    sensor_set_electrical_angle(&sensor, MATH_PI / 2);
    NEAR(sensor.i_dq.d, 1.0f, 1e-6);
    NEAR(sensor.i_dq.q, 0.0f, 1e-6);

    tPwm pwm;
    mc_pwm_modulate((tDq){0.5f, 0.0f}, sensor.sin, sensor.cos, pwm.duty);
    tAb applied = pwm_voltage(&pwm, 24.0f);
    NEAR(applied.alpha, 0.0f, 1e-6);
    NEAR(applied.beta, 12.0f * MATH_INSQRT3, 1e-6);
}

/* 与独立的电压/角度参考比较。 */
static void test_modulation_equivalence(void) {
    tPwm pwm;
    for (unsigned n = 0; n < 720; ++n) {
        float angle = (n * 0.5f + 0.13f) * MATH_PI / 180.0f;
        float dq_angle = (n * 1.5f + 0.21f) * MATH_PI / 180.0f;
        for (unsigned radius = 1; radius <= 4; ++radius) {
            float magnitude = radius * 0.25f;
            tDq u = {magnitude * cosf(dq_angle), magnitude * sinf(dq_angle)};
            float bus = n & 1 ? 12.0f : 48.0f;
            mc_pwm_modulate(u, sinf(angle), cosf(angle), pwm.duty);
            tAb v = pwm_voltage(&pwm, bus);
            float theta = angle + dq_angle;
            float base = bus / sqrtf(3.0f);
            NEAR(v.alpha, magnitude * base * cosf(theta), 3e-5);
            NEAR(v.beta, magnitude * base * sinf(theta), 3e-5);
        }
    }
    mc_pwm_modulate((tDq){0}, 0, 1, pwm.duty);
    for (unsigned i = 0; i < 3; ++i)
        NEAR(pwm.duty[i], 0.5f, 1e-7);
}

static void test_sensor_coordinates(void) {
    tParameter p = parameters();
    tMcSensor s;
    sensor_init(&s, &p, 0.001f);
    sensor_angle(&s, 6.2f);
    NEAR(s.rotor.pos, 6.2f, 1e-6); /* 首帧不伪造跨圈。 */
    sensor_zero(&s);
    sensor_angle(&s, 0.1f);
    NEAR(s.rotor.pos, MATH_2PI - 6.2f + 0.1f, 1e-6);
    assert(s.rotor.vel > 0);
    double pos = s.rotor.pos;
    /* 编码器驱动负责方向转换，sensor_angle 接收转换后的单圈角。 */
    tMcSensor reverse;
    sensor_init(&reverse, &p, 0.001f);
    sensor_angle(&reverse, MATH_2PI - 6.2f);
    sensor_zero(&reverse);
    sensor_angle(&reverse, MATH_2PI - 0.1f);
    NEAR(reverse.rotor.pos, -pos, 1e-6);
    NEAR(reverse.rotor.vel, -s.rotor.vel, 1e-6);
    NEAR(sin(reverse.rotor.theta_e), -sin(s.rotor.theta_e), 2e-6);
    p.sensorless = SENSORLESS_HFISMO;
    sensor_init(&s, &p, 0.001f);
    sensor_angle(&s, 0.1f);
    assert(!s.seeded);
}

static void test_pid_and_mit(void) {
    tMotorTiming timing = mc_timing_default(0.0001f); /* MIT 实际更新周期 1 ms。 */
    tPID pid;
    pid_init(&pid, 0, 0, 1, 1, 0.01f, -1000, 1000);
    NEAR(pid_update(&pid, 10, 5), 0, 1e-6);
    assert(pid_update(&pid, 10, 6) < 0);
    tPI pi;
    pi_init(&pi, 1, 10, 0.001f, -1, 1);
    for (unsigned i = 0; i < 10000; ++i)
        NEAR(pi_update(&pi, 100, 0), 1, 1e-6);
    NEAR(pi.integral, 0, 1e-6);
    assert(pi_update(&pi, -1, 0) < 0);
    /* 离散系数在 init 固定，PI 的运行状态没有微分项。 */
    assert(sizeof(tPI) < sizeof(tPID));
    pi_init(&pi, 2, 4, 0.01f, -10, 10);
    NEAR(pi_update(&pi, 1, 0), 2.04, 1e-6);
    NEAR(pi_update(&pi, 1, 0.5f), 1.06, 1e-6);
    pi_reset(&pi);
    NEAR(pi_update(&pi, 0.5f, 0.5f), 0, 1e-6);
    pid_init(&pid, 2, 4, 0.5f, 1, 0.01f, -100, 100);
    NEAR(pid_update(&pid, 1, 0), 2.04, 1e-6);
    NEAR(pid_update(&pid, 1, 0.1f), -3.124, 1e-5);
    pid_reset(&pid);
    NEAR(pid_update(&pid, 1, 0.1f), 1.836, 1e-5);

    tParameter p = parameters();
    tCtrl c;
    tCmdCfg cfg = cmd_default(MOTOR_MIT_MODE, &p);
    cfg.config.mit.kp = 1.0f;
    ctrl_configure(&c, &p, &timing, &cfg);
    tRef ref = {.pos = 0.1f};
    tRotor rotor = {0};
    ctrl_position_step(&c, &ref, &rotor);
    NEAR(c.qref, 0.5, 1e-6);
    ctrl_velocity_step(&c, &ref, &rotor);
    NEAR(c.qref, 0.5, 1e-6);
    cfg.config.mit.kp = 2.0f;
    ctrl_configure(&c, &p, &timing, &cfg);
    ctrl_position_step(&c, &ref, &rotor);
    NEAR(c.qref, 1.0, 1e-6);
}

static void test_current_limits_and_weakening(void) {
    tMotorTiming timing = mc_timing_default(0.00005f);
    tParameter p = parameters();
    p.fwlkp = 0;
    p.fwlki = 1;
    tCtrl c;
    tCmdCfg cfg = {.mode = MOTOR_SPEED_MODE, .config.fw_enable = true};
    ctrl_configure(&c, &p, &timing, &cfg);
    c.qref = p.motor_rated_current;
    ctrl_step(&c, NULL, (tDq){0}, MATH_SQRT3, 0.0f);
    NEAR(c.iref.d, 0, 1e-7);
    c.duty = (tDq){1, 0};
    ctrl_measure(&c, (tDq){3, 4});
    NEAR(MATH_HYPOT(c.iref.d, c.iref.q), p.motor_rated_current, 1e-7);
    NEAR(c.current_fb, 5.0f, 1e-7);
    NEAR(c.duty_output, 1.0f, 1e-7);
    ctrl_velocity_step(&c, &(tRef){0}, &(tRotor){0});
    tDq duty = ctrl_step(&c, NULL, (tDq){0}, MATH_SQRT3, 0.0f);
    NEAR(c.iref.d, -0.05f * timing.dt * timing.medium_div, 1e-10);
    assert(hypotf(c.iref.d, c.iref.q) <= p.motor_rated_current + 1e-5);
    assert(hypotf(duty.d, duty.q) <= 1.0f + 1e-5);

    p.fw_duty_threshold = 0.8f;
    p.fw_current_ratio = 0.25f;
    p.fwlkp = 100.0f;
    ctrl_configure(&c, &p, &timing, &cfg);
    c.duty_output = 0.75f;
    ctrl_velocity_step(&c, &(tRef){0}, &(tRotor){0});
    NEAR(c.iref.d, 0.0f, 1e-7);
    c.duty_output = 0.9f;
    ctrl_velocity_step(&c, &(tRef){0}, &(tRotor){0});
    NEAR(c.iref.d, -p.motor_rated_current * p.fw_current_ratio, 1e-7);

    p.qclkp = p.dclkp = 1;
    cfg = (tCmdCfg){.mode = MOTOR_CURRENT_MODE};
    ctrl_configure(&c, &p, &timing, &cfg);
    duty = ctrl_step(&c, &(tRef){.iq = 3}, (tDq){-3, 0}, MATH_SQRT3, 0.0f);
    NEAR(hypotf(duty.d, duty.q), 1.0f, 1e-5);
    assert(c.id.integral < 0 && c.iq.integral < 0);
}

static void test_start_and_multirate(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p = parameters();
    fixture(&m, &h, p);
    tCmdValue c = {.mode = MOTOR_OPENLOOP};
    c.value.openloop.value = 1.0f;
    c.value.openloop.duty = 0.25f;
    assert(!motor_cmd_set(&m, &c));
    assert(m.mode == MOTOR_IDLE && !m.value_pending);
    run(&m, c);
    assert(h.enabled);
    tAb applied = pwm_voltage(&h.written, m.vbus);
    NEAR(applied.alpha, 6.0f * MATH_INSQRT3 * cosf(1), 1e-5);
    NEAR(applied.beta, 6.0f * MATH_INSQRT3 * sinf(1), 1e-5);
    for (unsigned i = 1; i < 100; ++i)
        motor_tick(&m);
    tParameter modified = p;
    modified.qclkp = 0.0f;
    assert(!motor_config(&m, &modified));
    assert(m.param.qclkp == p.qclkp);
    tCmdValue other = {.mode = MOTOR_CURRENT_MODE};
    assert(!motor_cmd_set(&m, &other));
    assert(!m.value_pending);
    motor_stop(&m);
    assert(!h.enabled);
    assert(m.mode == MOTOR_IDLE);
    motor_tick(&m);
    assert(m.mode == MOTOR_IDLE);
    motor_config(&m, &p);
}

/* 用实际积分输出检查分频，不在固件里保留额外统计计数器。 */
static void test_outer_periods(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p = parameters();
    p.vlkp = 0;
    p.vlki = 1;
    p.acceleration_limit = p.deceleration_limit = 0.0f;
    fixture(&m, &h, p);
    tCmdValue cmd = {.mode = MOTOR_SPEED_MODE};
    cmd.value.vel = 1;
    run(&m, cmd);
    float medium_dt = m.timing.dt * m.timing.medium_div;
    for (unsigned tick = 0; tick < 111; ++tick) {
        unsigned updates = tick < 1 ? 0 : 1 + (tick - 1) / m.timing.medium_div;
        NEAR(m.ctrl.qref, updates * medium_dt, 1e-7);
        motor_tick(&m);
    }

    p.plkp = p.plkd = 0;
    p.plki = 1;
    p.vlkp = 1;
    p.vlki = 0;
    for (unsigned cascade = 0; cascade < 2; ++cascade) {
        p.pos_pidmode = cascade ? POS_PID_PVC : POS_PID_PC;
        fixture(&m, &h, p);
        cmd = (tCmdValue){.mode = MOTOR_POSITION_MODE};
        cmd.value.position.pos = 1;
        run(&m, cmd);
        unsigned factor = cascade ? MC_PVC_DIV : 1;
        unsigned pos_period = m.timing.medium_div * factor;
        float pos_dt = medium_dt * factor;
        for (unsigned tick = 0; tick < 111; ++tick) {
            unsigned pos_updates = 1 + tick / pos_period;
            unsigned q_updates = cascade && (tick % pos_period == 0)
                ? pos_updates - 1 : pos_updates;
            if (cascade)
                NEAR(m.ctrl.vref, pos_updates * pos_dt, 1e-7);
            NEAR(m.ctrl.qref, q_updates * pos_dt, 1e-7);
            motor_tick(&m);
        }
        motor_stop(&m);
        run(&m, cmd);
        NEAR(m.ctrl.iref.q, 0, 1e-7); /* 首拍快环在位置时隙之前。 */
    }
}

static void test_openloop_duty_limit(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p = parameters();
    fixture(&m, &h, p);
    tCmdValue cmd = {.mode = MOTOR_OPENLOOP};
    cmd.value.openloop.duty = 2.0f;
    run(&m, cmd);
    tPwm initial = h.written;
    h.sample.vbus = 12.0f;
    motor_tick(&m);
    for (unsigned i = 0; i < 3; ++i)
        NEAR(h.written.duty[i], initial.duty[i], 1e-7);
    h.sample.vbus = 24.0f;
    for (unsigned n = 0; n < 360; ++n) {
        cmd.value.openloop.value = n * MATH_PI / 180.0f;
        motor_cmd_set(&m, &cmd);
        for (unsigned i = 0; i < m.timing.medium_div + 2u; ++i)
            motor_tick(&m);
        tAb applied = pwm_voltage(&h.written, m.vbus);
        NEAR(hypotf(applied.alpha, applied.beta), 24 / sqrtf(3.0f), 1e-5);
        NEAR(m.ctrl.duty.d, 1, 1e-7);
    }
}

static void test_current_and_torque_command(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p = parameters();
    fixture(&m, &h, p);
    tCmdValue cmd = {.mode = MOTOR_CURRENT_MODE};
    cmd.value.current = 1.0f;
    run(&m, cmd);
    NEAR(m.ctrl.iref.q, 1.0f, 1e-6);
    m.ctrl.iq.integral = 0.2f;
    tCmdCfg cfg = {.mode = MOTOR_CURRENT_MODE, .config.torque_control = true};
    motor_cmd_cfg(&m, &cfg);
    cmd.value.current = 0.4f;
    motor_cmd_set(&m, &cmd);
    for (unsigned i = 0; i < m.timing.medium_div + 1u; ++i)
        motor_tick(&m);
    NEAR(m.ctrl.iref.q, 0.4f, 1e-6);
    assert(m.ctrl.iq.integral > 0.2f);
    motor_stop(&m);
    run_config(&m, cfg, cmd);
    NEAR(m.ctrl.iref.q, 2.0f, 1e-6);
    assert(m.ctrl.mode == MOTOR_CURRENT_MODE);
}

static void test_velocity_ramp(void) {
    tParameter p = parameters();
    tMotorTiming timing = mc_timing_default(0.001f);
    p.acceleration_limit = 100.0f;
    p.deceleration_limit = 50.0f;
    tCmdCfg cfg = {.mode = MOTOR_SPEED_MODE};
    tCmdValue cmd = {.mode = MOTOR_SPEED_MODE, .value.vel = 2.5f};
    tMcMotion motion;
    motion_begin(&motion, &cfg, &p, &(tRotor){0}, &timing);
    motion_accept(&motion, &cmd, &p);
    for (unsigned i = 1; i <= 3; ++i) {
        motion_step(&motion);
        NEAR(motion.ref.vel, fminf((float)i, 2.5f), 1e-6);
    }

    cmd.value.vel = -1.5f;
    motion_accept(&motion, &cmd, &p);
    for (unsigned i = 1; i <= 5; ++i) {
        motion_step(&motion);
        NEAR(motion.ref.vel, 2.5f - 0.5f * i, 1e-6);
    }
    motion_step(&motion);
    NEAR(motion.ref.vel, -1.0f, 1e-6);
    motion_step(&motion);
    NEAR(motion.ref.vel, -1.5f, 1e-6);

    cmd.value.vel = -0.25f;
    motion_accept(&motion, &cmd, &p);
    motion_step(&motion);
    NEAR(motion.ref.vel, -1.0f, 1e-6);

    p.acceleration_limit = p.deceleration_limit = 0.0f;
    motion_begin(&motion, &cfg, &p, &(tRotor){0}, &timing);
    motion_accept(&motion, &cmd, &p);
    motion_step(&motion);
    NEAR(motion.ref.vel, -0.25f, 1e-6);
}

static void test_current_duty_compensation(void) {
    tParameter p = parameters();
    tMotorTiming timing = mc_timing_default(0.00005f);
    tCtrl c;
    ctrl_configure(&c, &p, &timing, &(tCmdCfg){.mode = MOTOR_CURRENT_MODE});
    c.voltage_compensation_duty = (tDq){0.2f, -0.3f};
    c.hfi_duty_d = 0.1f;
    tDq duty = ctrl_step(&c, &(tRef){0}, (tDq){0}, MATH_SQRT3, 0.0f);
    NEAR(duty.d, 0.3f, 1e-6);
    NEAR(duty.q, -0.3f, 1e-6);
    c.hfi_duty_d = 1.0f;
    duty = ctrl_step(&c, &(tRef){0}, (tDq){0}, MATH_SQRT3, 0.0f);
    NEAR(hypotf(duty.d, duty.q), 1.0f, 1e-6);
}

static void test_openloop_speed(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p = parameters();
    fixture(&m, &h, p);
    tCmdValue cmd = {.mode = MOTOR_OPENLOOP};
    cmd.value.openloop.duty = 0.5f;
    tCmdCfg cfg = {.mode = MOTOR_OPENLOOP, .config.openloop_speed_control = true};
    cmd.value.openloop.value = 1000.0f;
    run_config(&m, cfg, cmd);
    for (unsigned tick = 0; tick <= 25; ++tick) {
        tAb applied = pwm_voltage(&h.written, m.vbus);
        float angle = tick * cmd.value.openloop.value * m.timing.dt;
        float voltage = 0.5f * m.vbus * MATH_INSQRT3;
        NEAR(m.motion.ref.theta_e, angle, 1e-6);
        NEAR(applied.alpha, voltage * cosf(m.motion.ref.theta_e), 3e-6);
        NEAR(applied.beta, voltage * sinf(m.motion.ref.theta_e), 3e-6);
        motor_tick(&m);
    }
}

static void test_first_closed_loop_angle_and_modes(void) {
    tParameter p = parameters();
    p.motor_polepairs = 1;
    p.qclkp = p.qclki = p.dclki = 0;
    p.dclkp = 0.1f;
    tMotorCtrl m;
    tMock h;
    fixture(&m, &h, p);
    h.sample.angle = MATH_PI / 2;
    h.sample.current[0] = 1.0f;
    h.sample.current[1] = h.sample.current[2] = -0.5f;
    run(&m, (tCmdValue){.mode = MOTOR_CURRENT_MODE});
    NEAR(m.sensor.i_dq.d, 0, 1e-6);
    NEAR(m.sensor.i_dq.q, -1, 1e-6);
    NEAR(m.ctrl.duty.d, 0, 1e-6);
    for (eMotorState mode = MOTOR_CURRENT_MODE; mode <= MOTOR_MIT_MODE; ++mode) {
        p = parameters();
        fixture(&m, &h, p);
        tCmdValue c = {.mode = mode};
        switch (mode) {
        case MOTOR_CURRENT_MODE: c.value.current = 1; break;
        case MOTOR_SPEED_MODE: c.value.vel = 1; break;
        case MOTOR_POSITION_MODE: c.value.position.pos = 1; break;
        case MOTOR_MIT_MODE:
            c.value.mit.tau_ff = 0.2f;
            c.value.mit.vel = 0.3f;
            break;
        default: break;
        }
        run(&m, c);
        for (unsigned i = 0; i < m.timing.medium_div; ++i)
            motor_tick(&m);
        assert(m.ctrl.iref.q > 0);
        assert(m.ctrl.iref.q <= p.motor_rated_current);
        if (mode == MOTOR_MIT_MODE) {
            NEAR(m.motion.ref.tau_ff, 0.2, 1e-6);
            NEAR(m.motion.ref.vel, 0.3, 1e-6);
        }
    }
}

static void test_stop_interrupt(void) {
    for (unsigned restart = 0; restart < 2; ++restart) {
        tMotorCtrl m;
        tMock h;
        tParameter p = parameters();
        fixture(&m, &h, p);
        run(&m, (tCmdValue){.mode = MOTOR_CURRENT_MODE});
        unsigned enables = h.enables;
        h.interrupt_restart = restart != 0;
        h.interrupt_at_lock = h.lock_calls + 2u; /* 输出提交前抢占。 */
        motor_tick(&m);
        assert(!h.enabled && h.enables == enables);
        for (unsigned slot = 0; slot < 4; ++slot)
            motor_tick(&m);
        assert(h.enabled == h.interrupt_restart);
        assert(h.enables == enables + restart);
    }
}

static void test_config_and_instance_isolation(void) {
    tParameter p = parameters();
    tMotorCtrl a, b;
    tMock ha, hb;
    p = parameters();
    fixture(&a, &ha, p);
    fixture(&b, &hb, p);
    active_mock = &ha;
    tCmdValue ca = {.mode = MOTOR_CURRENT_MODE};
    ca.value.current = 1;
    run(&a, ca);
    for (unsigned i = 0; i < 100; ++i)
        motor_tick(&a);
    assert(a.ctrl.iq.integral != b.ctrl.iq.integral);
    assert(!hb.enabled && b.mode == MOTOR_IDLE && hb.writes == 1);
    p.qclkp = 99;
    NEAR(a.param.qclkp, 0.1, 1e-6); /* 外部协议参数修改不渗入快环。 */
    motor_stop(&a);
    assert(!hb.enabled && b.mode == MOTOR_IDLE);
    assert(a.mode == MOTOR_IDLE && !ha.written.enabled);
    assert(ha.depth == 0 && hb.depth == 0);

}

static void test_rl_runs_and_stops_in_motor_tick(void) {
    tMotorCtrl motor;
    tMock mock;
    tParameter p = parameters();
    fixture(&motor, &mock, p);
    const tMotorRlLimits limits = {
        .min_voltage = 14.0f, .max_voltage = 34.0f, .max_current = 8.0f,
    };
    mock.sample.pwm_period = 4249;
    assert(motor_rl_sweep_start(&motor, 2.0f, limits));
    tCmdValue command = {.mode = MOTOR_OPENLOOP};
    assert(!motor_cmd_set(&motor, &command));

    const float rs = 0.25f;
    const float inductance = 150e-6f;
    float plant_current[3] = {0};
    float decay = expf(-rs * motor.timing.dt / inductance);
    unsigned rotation_ticks = 0;
    unsigned disturbed_ticks = 0;
    for (unsigned tick = 0; tick < 200000 && motor.rl.state == MOTOR_RL_RUNNING; ++tick) {
        if (mock.enabled) {
            for (unsigned phase = 0; phase < 3; ++phase) {
                mock.sample.pwm_compare[phase] =
                    (uint16_t)(mock.written.duty[phase] * mock.sample.pwm_period + 0.5f);
            }
            const uint16_t *compare = mock.sample.pwm_compare;
            float neutral = (compare[0] + compare[1] + compare[2]) / 3.0f;
            for (unsigned phase = 0; phase < 3; ++phase) {
                float phase_voltage = (compare[phase] - neutral) *
                    (mock.sample.vbus / mock.sample.pwm_period);
                plant_current[phase] = decay * plant_current[phase] +
                    (1.0f - decay) * phase_voltage / rs;
                float noise = (tick & 1U) ? 0.08f : -0.08f;
                mock.sample.current[phase] = plant_current[phase] +
                    (phase == 0 ? noise : -0.5f * noise);
            }
        }
        // 编码器读数变化不能影响 RL 使用的激励角或辨识结果。
        mock.sample.angle = (float)(tick % 100U) * 0.05f;
        const tTune_rl_ctx *rl = &motor.rl.rl_ctx;
        float previous_angle = rl->cmd.theta_e;
        float previous_duty = rl->cmd.duty;
        float previous_peak = rl->duty_peak;

        bool measuring_resistance = rl->angle_idx < 3U;
        // 在第一个方向已取到一个窗口后，叠加一段纯横向扰动。
        if (rl->angle_idx == 0U && rl->rs_fit.n >= 1U &&
            disturbed_ticks < rl->cfg.window_ticks) {
            mock.sample.current[1] += 0.6f;
            mock.sample.current[2] -= 0.6f;
            ++disturbed_ticks;
        }
        motor_tick(&motor);
        float angle_step = MATH_ANGLE_PI(rl->cmd.theta_e - previous_angle);
        if (measuring_resistance && fabsf(angle_step) > 1e-5f) {
            NEAR(angle_step, MATH_2PI / (3.0f * rl->cfg.transition_ticks), 2e-6f);
            NEAR(rl->cmd.duty, previous_duty, 1e-7f);
            NEAR(rl->cmd.duty, 0.65f * previous_peak, 1e-7f);
            assert(mock.enabled);
            ++rotation_ticks;
        }
    }
    assert(rotation_ticks == 3U * motor.rl.rl_ctx.cfg.transition_ticks);
    assert(disturbed_ticks == motor.rl.rl_ctx.cfg.window_ticks);
    assert(motor.rl.rl_ctx.rs_peak_q_rms[0] > 0.3f);
    for (unsigned direction = 0; direction < 3U; ++direction)
        NEAR(motor.rl.rl_ctx.rs_meas[direction], rs, 0.01);
    assert(motor.rl.state == MOTOR_RL_DONE && motor.rl.result == CAL_OK);
    assert(motor.mode == MOTOR_IDLE && !mock.enabled);
    assert(motor_rl_apply(&motor, &p));
    NEAR(p.motor_rs, rs, 0.01);
    NEAR(p.motor_ld, inductance, 5e-6);
    NEAR(p.motor_lq, inductance, 5e-6);

    tTune_rl_ctx one_bad_window;
    tune_rl_init(&one_bad_window, motor.rl.rl_ctx.cfg);
    unsigned bad_voltage_ticks = 0;
    for (unsigned tick = 0; tick < 100000 &&
         one_bad_window.state == TO_RUNNING && one_bad_window.angle_idx == 0U; ++tick) {
        float voltage = one_bad_window.cmd.duty * 24.0f * MATH_INSQRT3;
        float measured_voltage = voltage;
        if (one_bad_window.rs_fit.n == 7U && bad_voltage_ticks < one_bad_window.cfg.window_ticks) {
            measured_voltage += 0.2f;
            ++bad_voltage_ticks;
        }
        tune_rl_update(&one_bad_window, voltage / rs, 0.0f, measured_voltage, 0.0f, 0.0f);
    }
    assert(one_bad_window.state == TO_RUNNING && one_bad_window.angle_idx == 1U);
    assert(one_bad_window.rs_rejected_windows[0] == 1U);
    assert(one_bad_window.rs_fit.n ==
           2U * RL_RS_SWEEP_WINDOWS + 3U * RL_RS_HOLD_WINDOWS - 1U);
    NEAR(one_bad_window.rs_meas[0], rs, 0.01f);

    tTune_rl_ctx bad_alignment;
    tune_rl_init(&bad_alignment, motor.rl.rl_ctx.cfg);
    for (unsigned tick = 0; tick < 100000 && bad_alignment.state == TO_RUNNING; ++tick) {
        float voltage = bad_alignment.cmd.duty * 24.0f * MATH_INSQRT3;
        tune_rl_update(&bad_alignment, voltage / rs, 0.5f, voltage, 0.0f, 0.0f);
    }
    assert(bad_alignment.state == TO_RS_CROSS_CURRENT);
    assert(bad_alignment.cmd.duty == 0.0f);

    memset(mock.sample.current, 0, sizeof(mock.sample.current));
    assert(motor_rl_sweep_start(&motor, 2.0f, limits));
    motor_stop(&motor);
    assert(motor.rl.state == MOTOR_RL_FAILED && motor.rl.result == CAL_ABORTED);
    assert(!mock.enabled);

    assert(motor_rl_sweep_start(&motor, 2.0f, limits));
    mock.sample.vbus = 12.0f;
    unsigned enables = mock.enables;
    for (unsigned tick = 0; tick < 10; ++tick)
        motor_tick(&motor);
    assert(motor.rl.state == MOTOR_RL_FAILED && motor.rl.result == CAL_UNDERVOLTAGE);
    assert(!mock.enabled && mock.enables == enables);
}

static void run_spectral_rl(tMotorCtrl *motor, tMock *mock, float rs, float inductance) {
    const float decay = expf(-rs * motor->timing.dt / inductance);
    unsigned waiting = 0, frozen = 0;
    float applied[3] = {0.5f, 0.5f, 0.5f};
    for (unsigned tick = 0; tick < 300000 && motor->rl.state == MOTOR_RL_RUNNING; ++tick) {
        if (mock->enabled) {
            uint16_t *compare = mock->sample.pwm_compare;
            // A command written at peak k is sampled at k+1 and read at k+2.
            for (unsigned phase = 0; phase < 3; ++phase) {
                compare[phase] = (uint16_t)(applied[phase] * mock->sample.pwm_period + 0.5f);
                applied[phase] = mock->written.duty[phase];
            }
            const float average = (compare[0] + compare[1] + compare[2]) / 3.0f;
            const float scale = mock->sample.vbus / mock->sample.pwm_period;
            // 注入 R 段固定桥臂压降，验证双偏置差分能消掉其截距。
            xmc_phase_t stage = motor->rl.spectral.phase;
            float loss = 0.0f;
            if (stage == XMC_R_SETTLE || stage == XMC_R_MEASURE)
                loss = fminf(0.03f, fmaxf(0.0f, (compare[0] - average) * scale));
            for (unsigned phase = 0; phase < 3; ++phase) {
                const float v = (compare[phase] - average) * scale;
                const float steady = (v - (phase == 0 ? loss : -0.5f * loss)) / rs;
                mock->sample.current[phase] = decay * mock->sample.current[phase] + (1.0f - decay) * steady;
            }
        }
        motor_tick(motor);
        if (motor->rl.solve_pending) {
            if (!waiting)
                frozen = motor->rl.spectral.tick;
            assert(motor->rl.spectral.tick == frozen);
            assert(mock->written.duty[0] == mock->written.duty[1] &&
                   mock->written.duty[1] == mock->written.duty[2]);
            if (++waiting == 4U) {
                motor_rl_poll(motor);
                assert(!motor->rl.solve_pending);
                waiting = 0;
            }
        }
    }
}

static void test_rl_diagnostic_is_read_only(void) {
    tMotorCtrl motor;
    tMock mock;
    tParameter p = parameters();
    const float rs = 0.05f, inductance = 120e-6f;
    // 使用默认参数，Rs 初值是真实对象的十倍。
    assert(p.motor_rs == 0.5f);
    p.motor_rated_current = 10.0f;
    fixture(&motor, &mock, p);
    mock.sample.pwm_period = 4249;
    const tMotorRlLimits limits = {
        .min_voltage = 14.0f, .max_voltage = 34.0f, .max_current = 12.0f,
    };
    assert(motor_rl_diagnostic_start(&motor, 3.0f, limits));
    run_spectral_rl(&motor, &mock, rs, inductance);
    assert(motor.rl.state == MOTOR_RL_DONE && !mock.enabled);
    const xmc_result_t *res = &motor.rl.spectral.res;
    assert(res->r_valid && res->l0_valid && !res->axis_valid);
    NEAR(res->Rs, rs, 0.005f);
    NEAR(res->L0, inductance, 18e-6f);
    assert(!motor_rl_apply(&motor, &p));
    const xmc_debug_t *debug = &motor.rl.spectral.debug;
    assert(debug->requested_limit_a == 3.0f && debug->last_stage == XMC_L1000);
    assert(debug->r_low.evaluated && debug->r.evaluated &&
           debug->l750.evaluated && debug->l1000.evaluated);
    NEAR(debug->r_incremental_ohm, rs, 0.005f);
    NEAR(debug->r_offset_v, 0.03f, 0.005f);
    assert(debug->r_delta_i_a > 0.15f);
    assert(debug->r.u_dc_v > 0.0f && debug->r.i_ac_peak_a > 0.1f);
    assert(debug->r.samples > 0U && debug->r.i_alpha_min_a > 0.0f);
    assert(debug->r.i_alpha_nonpositive_samples == 0U);
    assert(debug->result.Rs == res->Rs && debug->result.L0 == res->L0);

    assert(motor_rl_diagnostic_start(&motor, 1.0f, limits));
    mock.sample.current[0] = 1.1f;
    for (unsigned tick = 0; tick < 20 && motor.rl.state == MOTOR_RL_RUNNING; ++tick)
        motor_tick(&motor);
    assert(motor.rl.result == CAL_OVERCURRENT && !mock.enabled);
    assert(motor.rl.diagnostic_overcurrent_phase == XMC_IDLE);
    NEAR(motor.rl.diagnostic_peak, 1.1f, 1e-6f);
    NEAR(debug->peak_phase_a, 1.1f, 1e-6f);

    assert(motor_rl_diagnostic_start(&motor, 6.0f, limits));
    const float l_voltage = motor.rl.spectral.v_l;
    const float l_voltage2 = motor.rl.spectral.v_l2;
    motor_stop(&motor);
    assert(motor_rl_diagnostic_start(&motor, 10.0f, limits));
    assert(debug->requested_limit_a == 10.0f && debug->l_reference_limit_a == 6.0f);
    assert(motor.rl.spectral.v_l == l_voltage && motor.rl.spectral.v_l2 == l_voltage2);
    motor_stop(&motor);
}

static void test_rl_searches_above_low_impedance_prior(void) {
    tMotorCtrl motor;
    tMock mock;
    tParameter p = parameters();
    p.motor_rs = 0.01f;
    p.motor_ld = p.motor_lq = 12e-6f;
    p.motor_rated_current = 10.0f;
    fixture(&motor, &mock, p);
    mock.sample.pwm_period = 4249;
    const tMotorRlLimits limits = {
        .min_voltage = 14.0f, .max_voltage = 34.0f, .max_current = 12.0f,
    };
    assert(motor_rl_diagnostic_start(&motor, 3.0f, limits));
    run_spectral_rl(&motor, &mock, 0.05f, 120e-6f);
    const xmc_debug_t *debug = &motor.rl.spectral.debug;
    assert(debug->r_low.gain > 1.0f && debug->r.gain > 1.0f);
    assert(debug->l750.gain > 1.0f && debug->l1000.gain > 1.0f);
    assert(motor.rl.spectral.res.l0_valid);
    NEAR(motor.rl.spectral.res.L0, 120e-6f, 18e-6f);
    assert(debug->r.i_dc_a > debug->r_low.i_dc_a);
    assert(motor.rl.diagnostic_peak <= 3.0f && !mock.enabled);
    assert(motor.rl.spectral.res.r_valid);
    NEAR(motor.rl.spectral.res.Rs, 0.05f, 0.005f);
}

static void test_rl_applies_spectral_results(void) {
    tMotorCtrl motor;
    tMock mock;
    tParameter p = parameters();
    fixture(&motor, &mock, p);
    mock.sample.pwm_period = 4249;
    const tMotorRlLimits limits = {
        .min_voltage = 14.0f, .max_voltage = 34.0f, .max_current = 8.0f,
    };
    assert(motor_rl_start(&motor, 3.0f, limits));
    assert(motor.rl.diagnostic && motor.rl.apply_allowed);
    assert(!motor_rl_apply(&motor, &p));
    run_spectral_rl(&motor, &mock, 0.05f, 120e-6f);
    assert(motor.rl.state == MOTOR_RL_DONE && !mock.enabled);
    const xmc_result_t *result = &motor.rl.spectral.res;
    assert(motor_rl_apply(&motor, &p));
    assert(p.motor_rs == result->Rs && p.motor_ld == result->L0 && p.motor_lq == result->L0);
    assert(motor.param.motor_rs == p.motor_rs && motor.param.dclkp == p.dclkp);
    assert(p.dclkp > 0.0f && p.dclki > 0.0f);

    assert(motor_rl_start(&motor, 3.0f, limits));
    motor_stop(&motor);
    assert(!motor_rl_apply(&motor, &p));
    assert(motor.param.motor_rs == p.motor_rs);

    assert(motor_rl_start(&motor, 3.0f, limits));
    memset(mock.sample.current, 0, sizeof(mock.sample.current));
    for (unsigned tick = 0; tick < 50000 && !motor.rl.solve_pending; ++tick)
        motor_tick(&motor);
    assert(motor.rl.solve_pending);
    mock.sample.vbus = 12.0f;
    motor_tick(&motor);
    motor_rl_poll(&motor);
    assert(motor.rl.state == MOTOR_RL_FAILED && motor.rl.result == CAL_UNDERVOLTAGE);
    assert(!motor.rl.solve_pending && !mock.enabled && !motor_rl_apply(&motor, &p));
}

static void test_fault_interlock(void) {
    tMotorCtrl m;
    tMock h;
    fixture(&m, &h, parameters());
    tCmdCfg cfg = {.mode = MOTOR_CURRENT_MODE};
    tCmdValue cmd = {.mode = MOTOR_CURRENT_MODE, .value.current = 1.0f};
    h.trip_on_write = true;
    assert(motor_cmd_cfg(&m, &cfg) && motor_cmd_set(&m, &cmd));
    for (unsigned i = 0; i < 4; ++i)
        motor_tick(&m);
    assert(m.mode == MOTOR_IDLE && !h.enabled && !h.enables && !m.pwm.enabled);
    h.blocked = true;
    assert(!motor_cmd_cfg(&m, &cfg));
    h.blocked = false;
    assert(motor_cmd_cfg(&m, &cfg));
    h.blocked = true;
    assert(!motor_cmd_set(&m, &cmd));
    motor_tick(&m);
    assert(m.mode == MOTOR_IDLE && !h.enabled);
    h.blocked = false;
    run_config(&m, cfg, cmd);
    h.blocked = true;
    motor_tick(&m);
    assert(m.mode == MOTOR_IDLE && !h.enabled);
    h.blocked = false;
    for (int i = 0; i < 8; ++i)
        motor_tick(&m);
    assert(m.mode == MOTOR_IDLE && !h.enabled);
}

static void test_soft_limits(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p = parameters();
    p.pos_limit_mode = POS_LIMIT_BOTH;
    p.pos_min_limit = -2;
    p.pos_max_limit = 2;
    fixture(&m,&h,p);
    run(&m,(tCmdValue){.mode=MOTOR_CURRENT_MODE,.value.current=-20});
    assert(m.motion.ref.iq == -p.motor_rated_current && motor_limit_flags(&m)==LIMIT_CURRENT && h.enabled);
    assert(motor_cmd_set(&m,&(tCmdValue){.mode=MOTOR_CURRENT_MODE,.value.current=0}));
    for (int i=0;i<20;i++) motor_tick(&m);
    assert(!motor_limit_flags(&m) && h.enabled);
    motor_stop(&m);
    run(&m,(tCmdValue){.mode=MOTOR_SPEED_MODE,.value.vel=2000});
    assert(m.motion.target_speed==p.velocity_limit && (motor_limit_flags(&m)&LIMIT_SPEED) && h.enabled);
    motor_stop(&m);
    run(&m,(tCmdValue){.mode=MOTOR_MIT_MODE,.value.mit={.pos=-3,.vel=-2000}});
    assert(m.motion.ref.pos==-2 && m.motion.ref.vel==-p.velocity_limit && h.enabled);
    assert((motor_limit_flags(&m)&6)==(LIMIT_POSITION|LIMIT_SPEED));
    motor_stop(&m);
    assert(!motor_limit_flags(&m));
}

static void test_openloop_command_step(void) {
    tMotorCtrl m;
    tMock h;
    fixture(&m, &h, parameters());
    tCmdCfg cfg = {.mode = MOTOR_OPENLOOP, .config.openloop_speed_control = true};
    tCmdValue cmd = {.mode = MOTOR_OPENLOOP};
    cmd.value.openloop.duty = 0.1f;
    run_config(&m, cfg, cmd);
    const float velocities[] = {500.0f, -750.0f, 0.0f, 30.0f};
    float expected = 0.0f;
    for (unsigned i = 0; i < sizeof(velocities) / sizeof(velocities[0]); ++i) {
        cmd.value.openloop.value = velocities[i];
        assert(motor_cmd_set(&m, &cmd));
        for (unsigned j = 0; j < 2U * m.timing.medium_div; ++j) {
            float old_speed = m.motion.ref.vel_e;
            motor_tick(&m);
            NEAR(m.motion.ref.theta_e, expected, 2e-6f);
            expected = MATH_ANGLE_2PI(expected + old_speed * m.timing.dt);
        }
        assert(m.motion.ref.vel_e == velocities[i]);
    }
}

static void test_encoder_timing(void) {
    tParameter p = parameters();
    const float speeds[] = {0.5f, 240.0f, -240.0f};
    for (unsigned k = 0; k < 3; ++k) {
        tMcSensor s;
        sensor_init(&s, &p, 0.00005f);
        tMcSample a = {.angle_timed=true, .angle_valid=true, .angle_time_us=UINT32_MAX-100};
        double pos = 6.20;
        for (int i = 0; i < 3000; ++i) {
            unsigned dt = i % 2 ? 83 : 57;
            pos += speeds[k] * dt * 1e-6;
            a.angle = MATH_ANGLE_2PI((float)pos);
            a.angle_time_us += dt;
            a.angle_age_us = 15;
            sensor_feedback(&s, &a);
            float estimate = s.angle, vel = s.vel;
            a.angle_age_us += 50;
            sensor_feedback(&s, &a);
            assert(s.vel == vel && s.angle == estimate);
        }
        NEAR(s.vel, speeds[k], 0.01);
        NEAR(s.rotor.pos, pos, 1e-5);
        NEAR(MATH_ANGLE_PI(s.rotor.theta - a.angle - speeds[k]*65e-6f), 0, 1e-5);
        a.angle_valid = false;
        a.angle_time_us += 6000;
        a.angle = 2;
        sensor_feedback(&s, &a);
        assert(s.angle_raw != 2);
        a.angle_valid = true;
        sensor_feedback(&s, &a);
        assert(s.angle == 2 && s.vel == 0);
    }
}

static void test_position_profile(void) {
    tParameter p = parameters();
    tMotorTiming t = mc_timing_default(0.00005f);
    tCmdCfg cfg = {.mode=MOTOR_POSITION_MODE};
    tCmdValue cmd = {.mode=MOTOR_POSITION_MODE};
    p.velocity_limit = 1.0f;
    p.pos_limit_mode = POS_LIMIT_BOTH;
    p.pos_min_limit = -1;
    p.pos_max_limit = 1;
    const float targets[] = {2, -2, 0.001f, -0.000003f};
    tMcMotion s;
    for (unsigned k=0; k<4; ++k) {
        motion_begin(&s,&cfg,&p,&(tRotor){0},&t);
        cmd.value.position.pos = targets[k];
        motion_accept(&s,&cmd,&p);
        assert(s.ref.pos==0 && fabsf(s.target_pos)<=1);
        for (int i=0; i<4000; ++i) {
            float before = s.ref.pos;
            float speed = fabsf(s.ref.vel);
            motion_step(&s);
            float v = fabsf(s.ref.vel);
            assert(v <= p.velocity_limit);
            assert(v-speed <= s.accel_step + 1e-5f);
            assert(speed-v <= s.decel_step + 1e-5f);
            assert(fabsf(s.ref.pos)>=fabsf(before) && fabsf(s.ref.pos)<=fabsf(s.target_pos));
        }
        assert(s.ref.pos==s.target_pos && s.ref.vel==0);
    }
    cmd.value.position.pos = 1;
    motion_begin(&s,&cfg,&p,&(tRotor){0},&t);
    motion_accept(&s,&cmd,&p);
    for (int i=0; i<300; ++i) motion_step(&s);
    cmd.value.position.pos = -1;
    motion_accept(&s,&cmd,&p);
    for (int i=0; i<5000; ++i) {
        float old = s.ref.vel;
        motion_step(&s);
        assert(!(old>0 && s.ref.vel<0));
    }
    assert(s.ref.pos==-1 && s.ref.vel==0);
    p.pos_limit_mode = 0;
    p.velocity_limit = 0.01f;
    motion_begin(&s,&cfg,&p,&(tRotor){.pos=10000},&t);
    cmd.value.position.pos = 10000.01f;
    motion_accept(&s,&cmd,&p);
    for (int i=0; i<3000; ++i) motion_step(&s);
    assert(s.ref.pos==s.target_pos && s.ref.vel==0);
}

static void test_outer_limits(void) {
    tParameter p=parameters();
    tMotorTiming t=mc_timing_default(0.00005f);
    tCtrl c;
    tRotor rotor={0};
    tRef ref={.vel=1,.pos=1};
    ctrl_configure(&c,&p,&t,&(tCmdCfg){.mode=MOTOR_SPEED_MODE});
    c.saturated=true;
    c.voltage.q=1;
    for (int i=0;i<1000;++i) ctrl_velocity_step(&c,&ref,&rotor);
    assert(c.vel.integral==0);
    rotor.vel=2;
    ctrl_velocity_step(&c,&ref,&rotor);
    assert(c.vel.integral<0 && c.qref<0);
    p.pos_pidmode=POS_PID_PVC;
    p.velocity_limit=1;
    p.plki=1;
    p.plkp=0.1f;
    ctrl_configure(&c,&p,&t,&(tCmdCfg){.mode=MOTOR_POSITION_MODE});
    for (int i=0;i<1000;++i) ctrl_position_step(&c,&ref,&rotor);
    assert(c.pos.integral==0 && c.vref==1);
    ref.vel=0;
    c.qref=c.q_limit;
    for (int i=0;i<1000;++i) ctrl_position_step(&c,&ref,&rotor);
    assert(c.pos.integral==0);
    ref.pos=-1;
    ctrl_position_step(&c,&ref,&rotor);
    assert(c.pos.integral<0 && c.vref<0);
    tCmdCfg mit={.mode=MOTOR_MIT_MODE,.config.mit={.kp=0,.kd=0.1f}};
    ctrl_configure(&c,&p,&t,&mit);
    ctrl_position_step(&c,&ref,&rotor);
    NEAR(c.qref,-1,1e-6);
    rotor.vel=-1000;
    ctrl_position_step(&c,&ref,&rotor);
    NEAR(c.qref,p.motor_rated_current,1e-6);
    assert(!cmd_value_valid(&(tCmdValue){.mode=MOTOR_POSITION_MODE,.value.position.pos=NAN}));
    mit.config.mit.kd=NAN;
    assert(!cmd_config_valid(&mit,&p));
}

int main(void) {
    test_position_profile();
    test_outer_limits();
    test_encoder_timing();
    test_openloop_command_step();
    test_soft_limits();
    test_fault_interlock();
    test_current_transforms();
    test_rotating_filter();
    test_modulation_equivalence();
    test_sensor_coordinates();
    test_pid_and_mit();
    test_current_limits_and_weakening();
    test_start_and_multirate();
    test_outer_periods();
    test_openloop_duty_limit();
    test_current_and_torque_command();
    test_velocity_ramp();
    test_current_duty_compensation();
    test_openloop_speed();
    test_first_closed_loop_angle_and_modes();
    test_stop_interrupt();
    test_config_and_instance_isolation();
    test_rl_runs_and_stops_in_motor_tick();
    test_rl_diagnostic_is_read_only();
    test_rl_searches_above_low_impedance_prior();
    test_rl_applies_spectral_results();
    puts("motor regression tests passed");
    return 0;
}
