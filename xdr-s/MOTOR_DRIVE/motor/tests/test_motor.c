#include "mc_motor.h"
#include "../../services/gd_modulation.h"

typedef struct { float duty[3]; bool enabled; } tMockPwm;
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
    tMockPwm prepared, written;
    unsigned writes, enables, lock_calls, depth, interrupt_at_lock;
    bool enabled, interrupt_restart, blocked, trip_on_write;
    bool shaft_locked, disturb_l, salient, terminal_offset, disturb_r;
} tMock;

static tMock *active_mock;
#if XDR_RS_BENCH
static bool inject_ripple;
static float bus_step;
#endif

static void read_sample(tMcSample *sample) {
    tMock *h = active_mock;
    *sample = h->sample;
#if XDR_RS_BENCH
    if (bus_step && rs_trace.count == 5 && rs_windows[1].count >= 400)
        sample->vbus += bus_step;
    if (inject_ripple && rs_trace.count == 5 && rs_windows[1].count) {
        float noise = rs_windows[1].count % 2 ? 0.33f : -0.33f;
        sample->current[0] += noise;
        sample->current[2] -= noise;
    }
#endif
    sample->voltage_base = gd_voltage_base(sample->vbus);
}

static tPwmFrame prepare_pwm(const tPwm *out) {
    tMock *h = active_mock;
    assert(!h->depth && out->enabled);
    h->prepared.enabled = true;
    assert(gd_modulate(out->voltage, out->vbus, h->prepared.duty));
    return (tPwmFrame){0};
}

static void write_pwm(const tPwmFrame *frame) {
    tMock *h = active_mock;
    assert(!frame || h->depth);
    tMockPwm *pwm = &h->written;
    *pwm = frame ? h->prepared : (tMockPwm){.duty={0.5f,0.5f,0.5f}};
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
        .prepare_pwm = prepare_pwm,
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
    assert(m->sensor.speed_mode == (cfg.mode == MOTOR_SPEED_MODE ||
           (cfg.mode == MOTOR_POSITION_MODE && m->param.pos_pidmode == POS_PID_PVC)));
}

static void run(tMotorCtrl *m, tCmdValue cmd) {
    run_config(m, cmd_default(cmd.mode, &m->param), cmd);
}

/* 用三相线电压重建 alpha/beta，独立验证最终 PWM 的物理输出。 */
static tAb pwm_voltage(const tMockPwm *pwm, float bus) {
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

    tMockPwm pwm;
    assert(gd_modulate(mc_inv_park((tDq){12 * MATH_INSQRT3, 0}, sensor.sin, sensor.cos), 24, pwm.duty));
    tAb applied = pwm_voltage(&pwm, 24.0f);
    NEAR(applied.alpha, 0.0f, 1e-6);
    NEAR(applied.beta, 12.0f * MATH_INSQRT3, 1e-6);
}

/* 与独立的电压/角度参考比较。 */
static void test_modulation_equivalence(void) {
    tMockPwm pwm;
    for (unsigned n = 0; n < 720; ++n) {
        float angle = (n * 0.5f + 0.13f) * MATH_PI / 180.0f;
        float dq_angle = (n * 1.5f + 0.21f) * MATH_PI / 180.0f;
        for (unsigned radius = 1; radius <= 4; ++radius) {
            float magnitude = radius * 0.25f;
            tDq u = {magnitude * cosf(dq_angle), magnitude * sinf(dq_angle)};
            float bus = n & 1 ? 12.0f : 48.0f;
            u.d *= bus * MATH_INSQRT3;
            u.q *= bus * MATH_INSQRT3;
            assert(gd_modulate(mc_inv_park(u, sinf(angle), cosf(angle)), bus, pwm.duty));
            // Original normalized dq pathway, compared after TIM1 rounding.
            float a = magnitude * cosf(angle + dq_angle) * MATH_INSQRT3;
            float b = magnitude * sinf(angle + dq_angle) * MATH_INSQRT3;
            float old[3] = {a, -0.5f*a + MATH_SQRT3_2*b, -0.5f*a - MATH_SQRT3_2*b};
            float hi = fmaxf(old[0], fmaxf(old[1], old[2]));
            float lo = fminf(old[0], fminf(old[1], old[2]));
            for (unsigned j=0; j<3; ++j) {
                long before = lroundf((old[j] + 0.5f - 0.5f*(hi+lo))*4249);
                long after = lroundf(pwm.duty[j]*4249);
                assert(before-after >= -1 && before-after <= 1);
            }
            tAb v = pwm_voltage(&pwm, bus);
            float theta = angle + dq_angle;
            float base = bus / sqrtf(3.0f);
            NEAR(v.alpha, magnitude * base * cosf(theta), 3e-5);
            NEAR(v.beta, magnitude * base * sinf(theta), 3e-5);
        }
    }
    assert(!gd_modulate((tAb){0}, 0, pwm.duty));
    assert(!gd_modulate((tAb){NAN, 0}, 16, pwm.duty));
    assert(gd_modulate((tAb){0}, 16, pwm.duty));
    for (unsigned i = 0; i < 3; ++i)
        NEAR(pwm.duty[i], 0.5f, 1e-7);
}

static void test_idle_config_position(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p = parameters();
    fixture(&m, &h, p);
    sensor_angle(&m.sensor, 3.8088744f);
    motor_zero(&m);
    sensor_angle(&m.sensor, 4.6947484f);
    NEAR(m.sensor.rotor.pos,.885874f,1e-6);
    for (int turn = 0; turn < 3; ++turn) {
        const float pos = m.sensor.rotor.pos;
        const float velocity = m.sensor.rotor.vel;
        for (int i=0; i<10; ++i) {
            p.mit_tmax = i%2 ? .016f : 0;
            p.cfalpha = .25f;
            assert(motor_config(&m,&p));
            assert(m.sensor.rotor.pos == pos && m.sensor.rotor.vel == velocity);
            assert(m.sensor.turns == turn && m.sensor.current_alpha == .25f);
            assert(!h.enabled && m.mode == MOTOR_IDLE);
        }
        sensor_angle(&m.sensor, 4.6947484f);
        NEAR(m.sensor.rotor.pos,pos,1e-6);
        sensor_angle(&m.sensor, 6.2f);
        sensor_angle(&m.sensor, .1f);
        sensor_angle(&m.sensor, 2.5f);
        sensor_angle(&m.sensor, 4.6947484f);
    }
    const float before = m.sensor.rotor.pos;
    p.positive_dir = !p.positive_dir;
    assert(motor_config(&m,&p));
    sensor_angle(&m.sensor,MATH_2PI - 4.6947484f);
    NEAR(m.sensor.rotor.pos,-before,4e-6);
    p.rotor_enc = ENC_NONE;
    assert(motor_config(&m,&p) && !m.sensor.seeded && !m.sensor.encoder_enabled);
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

// 1 kHz encoder, 256 samples/revolution. Cross the 32-bit microsecond wrap
// at speed, then recover from a gap longer than the estimator's age limit.
static void test_encoder_long_run(void) {
    tParameter p = parameters();
    p.motor_polepairs = 14;
    for (int dir = -1; dir <= 1; dir += 2) {
        tMcSensor s;
        sensor_init(&s, &p, .00005f);
        s.speed_mode = true;
        tMcSample sample = {.angle_timed=true, .angle_valid=true};
        float speed = dir * MATH_2PI * (1000.f / 256.f);
        float peak_error = 0;
        unsigned end = 17200U * 256U;
        for (unsigned k = 0; k <= end; ++k) {
            unsigned phase = (dir > 0 ? k : 0U - k) & 255U;
            sample.angle = phase * (MATH_2PI / 256.f);
            sample.angle_time_us = k * 1000U;
            sensor_feedback(&s, &sample);
            if (!phase) assert(s.turns == dir * (int32_t)(k / 256));
            if (k >= 100) {
                float error = fabsf(s.rotor.vel - speed);
                assert(isfinite(error) && error < .01f);
                if (error > peak_error) peak_error = error;
            }
        }
        printf("encoder %d turns, peak speed error %.6f rad/s\n", s.turns, peak_error);
        float pos = s.rotor.pos;
        sample.angle_valid = false;
        sample.angle_time_us += ENC_MAX_AGE_US + 1U;
        sample.angle = dir > 0 ? .15f : MATH_2PI - .15f;
        sensor_feedback(&s, &sample);
        assert(s.rotor.pos == pos);
        sample.angle_valid = true;
        sensor_feedback(&s, &sample);
        assert(s.rotor.vel == 0.f);
        NEAR(s.rotor.pos - pos, dir * .15f, .016);
        sensor_zero(&s);
        assert(!s.turns && !s.rotor.pos);
    }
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
    // A step straddling either rail must use the remaining headroom only.
    for (int sign=-1; sign<=1; sign+=2) {
        pi_init(&pi, .1f, 2.f, .0005f, -2.f, 2.f);
        float e = sign * 19.9f;
        NEAR(pi_limited(&pi, e, 0, true), sign * 1.99f, 1e-6);
        assert(pi.integral == 0);
        for (int i=0; i<100; ++i)
            NEAR(pi_update(&pi, e, 0), sign * 2.f, 1e-6);
        NEAR(pi.integral, sign * .01f, 1e-6);
        assert(sign * pi_update(&pi, -e, 0) < 0);
        assert(sign * pi.integral < 0);
    }
    pi_init(&pi, .1f, 2.f, .0005f, -1.f, 0.f);
    NEAR(pi_update(&pi, -9.95f, 0), -1.f, 1e-6);
    NEAR(pi_update(&pi, 1.f, 0), 0.f, 1e-6);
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

    for (int sign = -1; sign <= 1; sign += 2) {
        pid_init(&pid, 1.f, 10.f, 0.f, 1.f, .01f, -1.f, 1.f);
        for (int j = 0; j < 100; ++j)
            NEAR(pid_limited(&pid, sign*.75f, 0, false, sign*.2f), sign*1.f, 1e-6);
        NEAR(pid.integral, sign*.05f, 1e-6);
        pid_update(&pid, sign*2.f, 0);
        NEAR(pid.integral, sign*.05f, 1e-6);
        pid_limited(&pid, -sign*.75f, 0, true, 0);
        NEAR(pid.integral, sign*.05f, 1e-6);
        NEAR(pid_update(&pid, -sign*.75f, 0), -sign*.775f, 1e-6);
    }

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
    tCmdCfg cfg = {.mode = MOTOR_SPEED_MODE};
    p.fw_enable = false;
    ctrl_configure(&c, &p, &timing, &cfg);
    assert(!c.fw_enable);
    p.fw_enable = true;
    cfg.flux_calibration = true;
    ctrl_configure(&c, &p, &timing, &cfg);
    assert(!c.fw_enable);
    cfg.flux_calibration = false;
    ctrl_configure(&c, &p, &timing, &cfg);
    c.qref = p.motor_rated_current;
    ctrl_step(&c, NULL, (tDq){0}, 1.0f, 0.0f);
    NEAR(c.iref.d, 0, 1e-7);
    c.voltage = (tDq){1, 0};
    ctrl_measure(&c, (tDq){3, 4});
    NEAR(MATH_HYPOT(c.iref.d, c.iref.q), p.motor_rated_current, 1e-7);
    NEAR(c.current_fb, 5.0f, 1e-7);
    NEAR(c.voltage_use, 1.0f, 1e-7);
    ctrl_velocity_step(&c, &(tRef){0}, &(tRotor){0});
    tDq volts = ctrl_step(&c, NULL, (tDq){0}, 1.0f, 0.0f);
    NEAR(c.iref.d, -0.05f * timing.dt * timing.medium_div, 1e-10);
    assert(hypotf(c.iref.d, c.iref.q) <= p.motor_rated_current + 1e-5);
    assert(hypotf(volts.d, volts.q) <= 1.0f + 1e-5);

    p.fw_duty_threshold = 0.8f;
    p.fw_current_ratio = 0.25f;
    p.fwlkp = 100.0f;
    ctrl_configure(&c, &p, &timing, &cfg);
    c.voltage_use = 0.75f;
    ctrl_velocity_step(&c, &(tRef){0}, &(tRotor){0});
    NEAR(c.iref.d, 0.0f, 1e-7);
    c.voltage_use = 0.9f;
    ctrl_velocity_step(&c, &(tRef){0}, &(tRotor){0});
    NEAR(c.iref.d, -p.motor_rated_current * p.fw_current_ratio, 1e-7);

    p.qclkp = p.dclkp = 1;
    cfg = (tCmdCfg){.mode = MOTOR_CURRENT_MODE};
    ctrl_configure(&c, &p, &timing, &cfg);
    volts = ctrl_step(&c, &(tRef){.iq = 3}, (tDq){-3, 0}, 1.0f, 0.0f);
    NEAR(hypotf(volts.d, volts.q), 1.0f, 1e-5);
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
    tMockPwm initial = h.written;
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
        NEAR(gd_command_duty(&m.pwm), 1, 1e-6);
        NEAR(m.ctrl.voltage.d, m.vbus * MATH_INSQRT3, 1e-6);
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

static void test_speed_enable(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p = parameters();
    tCmdCfg cfg = cmd_default(MOTOR_SPEED_MODE, &p);
    const float invalid[] = {-1.f, NAN, INFINITY};
    fixture(&m, &h, p);
    for (unsigned i = 0; i < sizeof invalid / sizeof invalid[0]; ++i) {
        cfg.speed_current_cap = invalid[i];
        assert(!motor_cmd_cfg(&m, &cfg));
        cfg.speed_current_cap = 0;
        cfg.acceleration_cap = invalid[i];
        assert(!motor_cmd_cfg(&m, &cfg));
        cfg.acceleration_cap = 0;
    }
    assert(m.mode == MOTOR_IDLE && !h.enabled);
    assert(cmd_config_valid(&cfg, &p));
    tParameter missing = p;
    missing.dclkp = missing.dclki = 0;
    assert(!cmd_config_valid(&cfg, &missing));
    missing = p;
    missing.qclkp = missing.qclki = 0;
    assert(!cmd_config_valid(&cfg, &missing));
    p.vlkp = p.vlki = 0;
    fixture(&m, &h, p);
    assert(!motor_cmd_cfg(&m, &cfg) && m.mode == MOTOR_IDLE && !h.enabled);
    cfg.flux_calibration = true;
    cfg.speed_current_cap = 2;
    assert(!motor_cmd_cfg(&m, &cfg));
    cfg.acceleration_cap = 10;
    assert(motor_cmd_cfg(&m, &cfg));
    motor_stop(&m);
}

static void test_mechanical_sweep(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p = parameters();
    fixture(&m, &h, p);
    assert(!motor_sweep_start(&m, p.motor_ke, 2.75f, false)); // tighter configured ramps
    p.velocity_limit = 1.f;
    p.acceleration_limit = p.deceleration_limit = 80.f;
    p.fw_enable = false;
    fixture(&m, &h, p);
    h.sample.angle_timed = true; // feed simulated PLL velocity directly
    assert(!motor_sweep_start(&m, NAN, 2.75f, false));
    assert(!motor_sweep_start(&m, p.motor_ke * 2, 2.75f, false));
    assert(!motor_sweep_start(&m, p.motor_ke, 0, false));
    assert(!motor_sweep_start(&m, p.motor_ke, -1, false));
    assert(!motor_sweep_start(&m, p.motor_ke, NAN, false));
    assert(!motor_sweep_start(&m, p.motor_ke, INFINITY, false));
    m.sensor.rotor.vel = 2;
    assert(!motor_sweep_start(&m, p.motor_ke, 2.75f, false));
    m.sensor.rotor.vel = 0;
    assert(motor_sweep_start(&m, p.motor_ke, 2.75f, false));
    assert(!motor_cmd_set(&m, &(tCmdValue){.mode=MOTOR_SPEED_MODE,.value.vel=90}));
    int peaks = 0;
    float prev = 0;
    for (int i=0; i<86000 && m.sweep.active; ++i) {
        m.sensor.rotor.vel = prev;
        if (i >= 14000 && i < 14040) m.sensor.rotor.vel -= 9.f; // 2 ms ripple
        motor_tick(&m);
        if (!m.sweep.active) break;
        float v = m.motion.ref.vel;
        assert(v >= 0 && v <= 60.001f && fabsf(v-prev) <= 80.f*m.motion.dt+.0001f);
        if (v > 59 && prev <= 59) ++peaks;
        if (h.enabled) assert(m.ctrl.imax == 2.75f);
        prev = v;
    }
    assert(peaks == 3 && !h.enabled && m.mode == MOTOR_IDLE && m.sweep.result == CAL_OK);
    assert(m.param.velocity_limit == 1.f);
    assert(!motor_sweep_start(&m,p.motor_ke,2.75f,11));
    for (int n=1;n<=4;++n) for (int dir=-1;dir<=1;dir+=2) {
        m.param.vsched_enable = dir>0;
        assert(motor_sweep_start(&m,p.motor_ke,2.75f,dir*(6+n)));
        assert(m.sweep.peak==n);
        for (int i=0; i<86000 && m.sweep.active; ++i) {
            m.sensor.rotor.vel=m.motion.ref.vel;
            motor_tick(&m);
            if (i==20000 || i==50000) {
                assert(m.motion.ref.vel==dir*n);
                assert(m.sweep.schedule_kp==(dir>0));
            }
        }
        assert(!h.enabled && m.mode==MOTOR_IDLE && m.sweep.result==CAL_OK);
    }
    assert(!motor_sweep_start(&m,p.motor_ke,2.75f,6));
    m.param.vsched_enable=false;
    assert(!motor_sweep_start(&m,p.motor_ke,2.75f,-5));
    const tRippleTerm harmonics[4]={{24,.105f,-.282f},{28,.045f,-.114f},{168,.022f,.064f},{192,.054f,.086f}};
    tRippleMap check;
    assert(!ripple_build_trial(&check,harmonics,.55f));
    assert(!ripple_build(&check,harmonics,4));
    assert(ripple_build_trial(&check,harmonics,.6f));
    for (unsigned i=0; i<RIPPLE_SIZE; ++i) {
        double expected=0;
        for (int j=0; j<4; ++j) {
            double a=6.283185307179586*i*harmonics[j].order/RIPPLE_SIZE;
            expected+=harmonics[j].cosine*cos(a)+harmonics[j].sine*sin(a);
        }
        NEAR(check.ma[i],expected*1000,.55);
    }
    tRippleMap wave,mid;
    for (unsigned i=0;i<RIPPLE_SIZE;++i)
        wave.ma[i]=(int16_t)round(500*cos(i*168*6.283185307179586/RIPPLE_SIZE));
    ripple_midpoints(&mid,&wave);
    float weight=1;
    for (unsigned i=0;i<2*RIPPLE_SIZE;++i) {
        float angle=i*(MATH_2PI/(2*RIPPLE_SIZE));
        NEAR(ripple_dense_step(&wave,&mid,angle,1,.0005f,&weight),.5*cos(168.*angle),.006);
    }
    assert(!ripple_dense_step(&wave,&mid,NAN,1,.0005f,&weight) && !weight);
    uint8_t crawl[20]={24,100,0,0,0,28,99,0,0,0,56,50,0,0,0,84,50,0,0,0};
    m.param.motor_rated_current=5;
    m.param.motor_max_current=15;
    assert(!motor_crawl_start(&m,p.motor_ke,2,1,crawl,20));
    assert(!motor_crawl_start(&m,p.motor_ke,5,6,crawl,20));
    assert(!motor_crawl_start(&m,p.motor_ke,5,1,crawl,19));
    assert(!motor_crawl_start(&m,p.motor_ke,6,1,crawl,20));
    crawl[15]=24;
    assert(!motor_crawl_start(&m,p.motor_ke,5,1,crawl,20));
    crawl[15]=84;
    assert(!motor_crawl_start(&m,p.motor_ke,5,-6,crawl,20));
    assert(!motor_crawl_start(&m,p.motor_ke,5,0,crawl,20));
    for (int speed=-5; speed<=5; ++speed) {
        if (!speed) continue;
        assert(motor_crawl_start(&m,p.motor_ke,5,speed,crawl,20));
        assert(m.sweep.crawl && m.sweep.hold_speed*m.sweep.low_direction==speed && m.sweep.crawl_map.ma[0]==299);
        assert(!motor_crawl_start(&m,p.motor_ke,5,speed,crawl,20));
        for (unsigned i=0; i<86000 && m.sweep.active; ++i) {
            m.sensor.rotor.vel=m.motion.ref.vel;
            motor_tick(&m);
            if (i==20000) assert(m.ctrl.ripple_ff>.29f);
        }
        assert(!m.sweep.crawl && !h.enabled && !m.ctrl.ripple_ff && m.sweep.result==CAL_OK);
    }
    uint8_t block[34]={5,1};
    assert(!motor_map_block(&m,block,34));
    block[1]=0;
    block[3]=3;
    assert(!motor_map_block(&m,block,34));
    block[3]=0;
    for (unsigned run=0; run<6; ++run) {
        int16_t values[16]={300,-300};
        if (run==0) values[1]=0;
        memcpy(block+2,values,sizeof values);
        for (block[1]=0; block[1]<(run==1 ? 31 : 32); ++block[1])
            assert(motor_map_block(&m,block,34));
        uint32_t hash=m.sweep.map_hash ^ (run==2);
        bool ok=motor_crawl_start(&m,p.motor_ke,run==3 ? 2 : 5,run==4 ? 3 : 1,(uint8_t *)&hash,4);
        assert(ok==(run==5));
        assert(!m.sweep.map_blocks);
        if (ok) {
            block[1]=0;
            assert(!motor_map_block(&m,block,34));
            assert(m.sweep.crawl && m.sweep.hold_speed==1);
            motor_stop(&m);
            assert(!m.sweep.crawl && !m.ctrl.ripple_ff);
        }
        assert(!motor_crawl_start(&m,p.motor_ke,5,1,(uint8_t *)&hash,4));
    }
    uint8_t enable[9]={8};
    for (unsigned i=0;i<2;++i) {
        int16_t values[16]={100+200*(int)i,-100-200*(int)i};
        memcpy(block+2,values,sizeof values);
        for (block[1]=0;block[1]<32;++block[1]) assert(motor_map_block(&m,block,34));
        uint8_t stage[5]={6+i};
        memcpy(stage+1,&m.sweep.map_hash,4);
        memcpy(enable+1+4*i,stage+1,4);
        assert(motor_anticog_request(&m,stage,5));
        if (!i) assert(!motor_anticog_request(&m,enable,9));
    }
    enable[8]^=1;
    assert(!motor_anticog_request(&m,enable,9));
    enable[8]^=1;
    assert(motor_anticog_request(&m,enable,9));
    assert(!motor_sweep_start(&m,p.motor_ke,5,7));
    assert(motor_sweep_start(&m,p.motor_ke,5,11));
    uint8_t clear=9;
    assert(!motor_anticog_request(&m,&clear,1));
    motor_stop(&m);
    assert(motor_cmd_cfg(&m,&(tCmdCfg){.mode=MOTOR_SPEED_MODE}));
    for(int i=0;i<50;++i) motor_tick(&m);
    assert(m.mode==MOTOR_SPEED_MODE);
    m.ctrl.ripple_weight=1;
    NEAR(motor_anticog_step(&m,0,1),.1,.0001);
    NEAR(motor_anticog_step(&m,0,1.5f),.2,.0001);
    NEAR(motor_anticog_step(&m,0,2),.3,.0001);
    const float step=50*m.timing.dt*m.timing.medium_div;
    NEAR(motor_anticog_step(&m,0,2.1f),.3f*(.9f-step),1e-5);
    for(int i=0;i<100;++i) motor_anticog_step(&m,0,2.1f);
    assert(!m.ctrl.ripple_weight && !motor_anticog_step(&m,0,.8f));
    NEAR(motor_anticog_step(&m,0,1),.1f*step,1e-5);
    m.ctrl.ripple_weight=1;
    NEAR(motor_anticog_step(&m,0,.99f),.1f*(.99f-step),1e-5);
    assert(!motor_anticog_step(&m,0,0) && !m.ctrl.ripple_weight);
    m.ctrl.ripple_weight=1;
    assert(!motor_anticog_step(&m,0,-1) && !motor_anticog_step(&m,0,2.1f));
    motor_stop(&m);
    assert(motor_anticog_request(&m,&clear,1));
    assert(!motor_anticog_request(&m,enable,9));
    m.param=p;
    uint8_t trial[21]={1,24,80};
    assert(motor_ripple_request(&m,trial,sizeof trial));
    trial[0]=2; trial[1]=trial[2]=0;
    assert(motor_ripple_request(&m,trial,sizeof trial));
    assert(!motor_crawl_start(&m,p.motor_ke,2.75f,1,crawl,20));
    assert(!motor_sweep_start(&m,p.motor_ke,2.75f,5));
    assert(!motor_sweep_start(&m,p.motor_ke,2.75f,6));
    trial[0]=3;
    assert(motor_ripple_request(&m,trial,sizeof trial));
    for(int mode=5;mode<=6;++mode) {
        assert(motor_sweep_start(&m,p.motor_ke,2.75f,mode));
        for(int i=0;i<5000;++i) {
            m.sensor.rotor.vel=m.motion.ref.vel;
            motor_tick(&m);
        }
        assert(m.sweep.active && !m.ripple_enabled);
        assert((m.ctrl.ripple_weight>0)==(mode==6));
        motor_stop(&m);
        assert(!m.ripple_enabled && !m.sweep.trial_map && !m.ctrl.ripple_ff);
        m.sensor.rotor.vel=0;
    }
    for (int kind=4; kind>=1; --kind) for (int dir=-1; dir<=1; dir+=2) {
        assert(motor_sweep_start(&m, p.motor_ke, 2.75f, dir*kind));
        int transitions = 0;
        for (int i=0; i<86000 && m.sweep.active; ++i) {
            m.sensor.rotor.vel = m.motion.ref.vel;
            motor_tick(&m);
            if (i > 1000 && i < 81000 && m.sweep.active) {
                float speed = fabsf(m.motion.ref.vel);
                float factor = kind != 4 || speed <= 5 ? 1.f : (20.f-speed)/15.f;
                NEAR(m.ctrl.vel.kp, p.vlkp*factor, p.vlkp*.005f);
                if (speed > 6.f && speed < 9.f) transitions |= i < 60000 ? 1 : 2;
            }
            if (i == 20000) assert(m.motion.ref.vel == dir*(kind==3 ? 10.f : 5.f));
            if (i == 50000) assert(m.motion.ref.vel == dir*(kind==2 ? 5.f : 10.f));
        }
        if (kind == 4) assert(transitions == 3);
        assert(!h.enabled && m.mode == MOTOR_IDLE && m.sweep.result == CAL_OK);
    }
    m.param.deceleration_limit = 40.f;
    assert(motor_sweep_start(&m, p.motor_ke, 2.75f, false));
    assert(m.sweep.peak == 30.f);
    motor_stop(&m);
    for (int i=0; i<4; ++i) {
        m.sensor.rotor.vel = 0;
        assert(motor_sweep_start(&m, p.motor_ke, 2.75f, false));
        if (i == 0) motor_stop(&m);
        for (int k=0; k<16000 && m.sweep.active; ++k) {
            m.sensor.rotor.vel = i == 1 ? 69 : i == 2 ? -3 : 0;
            motor_tick(&m);
        }
        assert(!h.enabled && !m.sweep.active && m.mode == MOTOR_IDLE);
        assert(m.sweep.result == (i ? CAL_INVALID_DATA : CAL_ABORTED));
        if (i == 3) assert(m.sweep.tracking_time >= .005f && fabsf(m.sweep.elapsed - .405f) < .001f);
        if (i == 1 || i == 2) assert(m.sweep.elapsed < .002f);
    }
}

static void test_speed_caps(void) {
    tParameter p = parameters();
    p.motor_rated_current = 5.f;
    p.vlkp = .05f;
    p.vlki = .01f;
    p.acceleration_limit = 0;
    tMotorTiming timing = mc_timing_default(.00005f);
    tCmdCfg cfg = {.mode=MOTOR_SPEED_MODE, .speed_current_cap=2.f, .acceleration_cap=180.f/14};
    tCtrl c;
    tMcMotion motion;
    ctrl_configure(&c,&p,&timing,&cfg);
    motion_begin(&motion,&cfg,&p,&(tRotor){0},&timing);
    assert(c.vel.maximum==2 && c.vel.minimum==-2 && c.vel.kp==p.vlkp);
    NEAR(motion.accel_step,180.f/14*c.medium_dt,1e-6);
    cfg.flux_calibration=true;
    ctrl_configure(&c,&p,&timing,&cfg);
    assert(c.vel.kp==.10f && c.vel.maximum==2 && p.vlkp==.05f && p.vlki==.01f);
    NEAR(c.vel.ki_dt,.08f*c.medium_dt,1e-8);
    tRef ramp = {.vel=12.f};
    for (unsigned i=0;i<1.f/c.medium_dt;i++)
        ctrl_velocity_step(&c,&ramp,&(tRotor){.vel=10.f});
    assert(c.vel.kp==.10f);
    for (unsigned i=0;i<1.f/c.medium_dt;i++) {
        ctrl_velocity_step(&c,&ramp,&(tRotor){.vel=12.f+2.f*sinf(i*c.medium_dt*125.66f)});
        assert(fabsf(c.qref)<=2.f);
    }
    NEAR(c.vel.kp,.049f,1e-6);
    NEAR(c.vel.ki_dt,.0392f*c.medium_dt,1e-8);
    assert(c.flux_speed.reductions==2 && !c.flux_speed.active);
    ctrl_configure(&c,&p,&timing,&cfg);
    assert(c.vel.kp==.10f && !c.flux_speed.reductions);
    p.velocity_limit=1.f;
    cfg.calibration_speed=105.f;
    motion_begin(&motion,&cfg,&p,&(tRotor){0},&timing);
    tCmdValue request={.mode=MOTOR_SPEED_MODE,.value.vel=120.f};
    motion_accept(&motion,&request,&p);
    assert(motion.target_speed==105.f);
    cfg.calibration_speed=0;
    cfg.flux_calibration=false;
    ctrl_configure(&c,&p,&timing,&cfg);
    assert(!c.flux_speed.active && c.vel.kp==p.vlkp);
    motion_begin(&motion,&cfg,&p,&(tRotor){0},&timing);
    motion_accept(&motion,&request,&p);
    assert(motion.target_speed==1.f);
    p.acceleration_limit=3;
    p.motor_rated_current=1;
    ctrl_configure(&c,&p,&timing,&cfg);
    motion_begin(&motion,&cfg,&p,&(tRotor){0},&timing);
    assert(c.vel.maximum==1 && c.vel.kp==p.vlkp);
    NEAR(motion.accel_step,3*c.medium_dt,1e-6);
}

static void test_ripple(void) {
    tRippleMap map;
    tRippleTerm terms[]={{24,.1f,0},{28,.05f,0}};
    assert(ripple_build(&map,terms,2));
    NEAR(ripple_current(&map,0,2),.15,1e-6);
    NEAR(ripple_current(&map,MATH_2PI,-2),.15,1e-6);
    NEAR(ripple_current(&map,0,.5f),.15,1e-6);
    float weight=0;
    for(int i=1;i<=40;i++)
        NEAR(ripple_step(&map,0,.25f,.0005f,&weight),.15*i/40,1e-6);
    NEAR(ripple_step(&map,0,-.25f,.0005f,&weight),.15,1e-6);
    NEAR(ripple_step(&map,0,-12,.0005f,&weight),.075,1e-6);
    assert(!ripple_step(&map,0,16,.0005f,&weight));
    assert(!ripple_step(&map,0,0,.001f,&weight));
    weight=1;
    for(int i=19;i>=0;i--)
        NEAR(ripple_step(&map,0,0,.001f,&weight),.15*i/20,1e-6);
    assert(weight==0);
    assert(!ripple_step(&map,0,NAN,.001f,&weight) && weight==0);
    NEAR(ripple_current(&map,0,-12),.075,1e-6);
    assert(!ripple_current(&map,0,16) && !ripple_current(&map,0,0));
    assert(!ripple_current(&map,NAN,1));
    NEAR(ripple_current(&map,MATH_2PI*(511.5f/512),4),
         (map.ma[511]+map.ma[0])*.0005f,1e-5);
    terms[1].order=24;
    assert(!ripple_build(&map,terms,2));
    terms[1].order=28;
    terms[1].sine=NAN;
    assert(!ripple_build(&map,terms,2));
    tMotorCtrl m;
    tMock h;
    tParameter p=parameters();
    p.acceleration_limit=0;
    p.vsched_enable=true;
    p.motor_j=9.554745e-6f; p.motor_b=1.277808e-5f; p.motor_ke=.016354764f;
    p.motor_rs=.071337f; p.dclki=p.qclki=224.112f;
    p.vlkp=.241488f; p.vlki=16.144796f;
    p.vsched_start=5; p.vsched_end=10; p.vsched_ratio=2.f/3;
    p.deceleration_limit=0;
    fixture(&m,&h,p);
    run(&m,(tCmdValue){.mode=MOTOR_SPEED_MODE,.value.vel=1});
    // Closed loop with a first-order current response and uncertain inertia.
    for (int load=1;load<=4;++load) {
        tCtrl c=m.ctrl;
        pi_reset(&c.vel);
        float dt=c.medium_dt, speed=0, iq=0, ref=0;
        const float goals[]={2,60,-60,-2,0};
        for(unsigned g=0;g<sizeof(goals)/sizeof(*goals);++g) {
            int settled=0;
            for(int k=0;k<20000 && settled*dt<1.f;++k) {
                ref+=MATH_CLAMP(goals[g]-ref,-80*dt,80*dt);
                if(ref==goals[g]) ++settled;
                float previous=c.vel.integral;
                ctrl_schedule_velocity(&c,&p,ref);
                assert(c.vel.integral==previous);
                ctrl_velocity_step(&c,&(tRef){.vel=ref},&(tRotor){.vel=speed});
                iq+=(1.f-expf(-2000.f*dt))*(c.qref-iq);
                speed+=dt*(iq*p.motor_ke-p.motor_b*speed)/(p.motor_j*.5f*load);
                assert(fabsf(speed-ref)<2 && fabsf(c.qref)<1);
            }
            assert(settled*dt>=1.f);
            NEAR(speed,goals[g],.01f);
        }
    }
    const float refs[]={2,3.5f,5,10,5,2,0,-2,-3.5f,-5,-10,0};
    for(unsigned i=0;i<sizeof(refs)/sizeof(*refs);++i) {
        assert(motor_cmd_set(&m,&(tCmdValue){.mode=MOTOR_SPEED_MODE,.value.vel=refs[i]}));
        for(int k=0;k<50;k++) motor_tick(&m);
        float v=fabsf(refs[i]);
        NEAR(m.ctrl.vel.ki_dt/m.ctrl.medium_dt,v<=2?p.vlki:v>=5?1.1532f:8.648998f,.0002);
        NEAR(m.ctrl.vel.kp,p.vlkp*(v>=10?p.vsched_ratio:1),1e-6);
    }
    motor_stop(&m);
    p=parameters();
    p.acceleration_limit=0;
    p.vsched_enable=true;
    p.vsched_start=1; p.vsched_end=3; p.vsched_ratio=.5f;
    fixture(&m,&h,p);
    for (int sign=-1; sign<=1; sign+=2) {
        run(&m,(tCmdValue){.mode=MOTOR_SPEED_MODE,.value.vel=sign*2.f});
        for(int i=0;i<100;i++) motor_tick(&m);
        NEAR(m.ctrl.vel.kp,p.vlkp*.75f,1e-6);
        motor_stop(&m);
    }
    p.vsched_enable=false;
    fixture(&m,&h,p);
    tCmdValue cmd={.mode=MOTOR_SPEED_MODE,.value.vel=2};
    run(&m,cmd);
    motor_tick(&m);
    float base=m.ctrl.qref;
    assert(!m.ripple_enabled && base>0);
    motor_stop(&m);
    assert(motor_set_ripple(&m,&map));
    map.ma[0]=201;
    assert(!motor_set_ripple(&m,&map) && m.ripple.ma[0]==150);
    run(&m,cmd);
    motor_tick(&m);
    NEAR(m.ctrl.qref,base+.15f*m.timing.dt*m.timing.medium_div*50,1e-6);
    assert(!motor_set_ripple(&m,NULL));
    motor_stop(&m);
    assert(!m.sensor.speed_mode && !m.ctrl.ripple_weight && !m.ctrl.ripple_ff);
    tCmdCfg cfg={.mode=MOTOR_SPEED_MODE,.bypass_ripple=true};
    run_config(&m,cfg,cmd);
    motor_tick(&m);
    assert(m.ctrl.qref==base);
    motor_stop(&m);
    cfg.bypass_ripple=false;
    cfg.speed_current_cap=.5f;
    cmd.value.vel=2.49f; // First ramp step crosses the cap before integration.
    run_config(&m,cfg,cmd);
    motor_tick(&m);
    assert(m.ctrl.qref==.5f && m.ctrl.vel.integral==0);
    motor_stop(&m);
    cfg.flux_calibration=true;
    cfg.acceleration_cap=100;
    run_config(&m,cfg,cmd);
    motor_tick(&m);
    assert(m.ctrl.ripple_ff==0);
    motor_stop(&m);
    cfg.flux_calibration=false;
    p.fw_enable=true;
    p.fwlkp=10;
    p.fw_current_ratio=.6f;
    p.fw_duty_threshold=.8f;
    for(int sign=-1;sign<=1;sign+=2) {
        tCtrl c;
        ctrl_configure(&c,&p,&m.timing,&cfg);
        c.voltage_use=1;
        c.ripple_ff=sign*.15f;
        ctrl_velocity_step(&c,&(tRef){.vel=sign*1.5f},&(tRotor){0});
        NEAR(c.iref.d,-.3f,1e-6);
        NEAR(c.qref,sign*.4f,1e-6);
        assert(c.vel.integral==0);
    }
    assert(motor_set_ripple(&m,NULL) && !m.ripple_enabled);
    assert(motor_set_ripple(&m,&m.ripple));
    assert(motor_config(&m,&p) && !m.ripple_enabled);
    uint8_t req[21]={2};
    assert(!motor_ripple_request(&m,req,sizeof req));
    uint8_t load[21]={1,24,100,0,206,255,28,50,0,0,0};
    assert(!motor_ripple_request(&m,load,20));
    assert(motor_ripple_request(&m,load,sizeof load));
    assert(!m.ripple_enabled && m.ripple.ma[0]==150 && m.ripple.ma[16]==85);
    assert(!memcmp(m.ripple_slots,load+1,20));
    assert(motor_ripple_request(&m,req,sizeof req) && m.ripple_enabled);
    load[6]=24;
    assert(!motor_ripple_request(&m,load,sizeof load) && m.ripple_enabled);
    load[6]=28;
    run(&m,cmd);
    assert(!motor_ripple_request(&m,load,sizeof load));
    req[0]=3;
    assert(!motor_ripple_request(&m,req,sizeof req));
    motor_stop(&m);
    assert(motor_ripple_request(&m,req,sizeof req) && !m.ripple_enabled);
    assert(m.ripple_slots[0]==24);
    uint8_t bands[21]={4,14,100,0,0,0,28,50,0,0,0,14,20,0,0,0,28,30,0,0,0};
    assert(motor_ripple_request(&m,bands,sizeof bands) && !m.ripple_enabled);
    weight=1;
    NEAR(ripple_blend_step(&m.ripple,&m.ripple_high,0,5,.001f,&weight),.15f,1e-6);
    NEAR(ripple_blend_step(&m.ripple,&m.ripple_high,0,-7.5f,.001f,&weight),.1f,1e-6);
    NEAR(ripple_blend_step(&m.ripple,&m.ripple_high,0,10,.001f,&weight),.0375f,1e-6);
    bands[12]=180;
    assert(!motor_ripple_request(&m,bands,sizeof bands));
    assert(m.ripple_high.ma[0]==50);
    p.fw_enable=false;
    p.motor_rated_current=5;
    assert(motor_config(&m,&p));
    uint8_t pair[41]={11,24,100,0,0,0,28,20,0,0,0,72,20,0,0,0,84,10,0,0,0,
                        24,156,255,0,0,28,20,0,0,0,72,20,0,0,0,84,10,0,0,0};
    assert(!motor_ripple_request(&m,pair,40));
    assert(motor_ripple_request(&m,pair,41) && !m.ripple_enabled);
    pair[36]=24;
    assert(!motor_ripple_request(&m,pair,41) && m.ripple_slots[35]==84);
    req[0]=2;
    assert(motor_ripple_request(&m,req,21));
    weight=0;
    for(int i=0;i<50;i++)
        ripple_direction_step(&m.ripple,&m.ripple_high,0,4,.0005f,&weight);
    NEAR(ripple_direction_step(&m.ripple,&m.ripple_high,0,5,.0005f,&weight),.15f,1e-6);
    NEAR(ripple_direction_step(&m.ripple,&m.ripple_high,0,-5,.0005f,&weight),-.00125f,1e-6);
    assert(!ripple_direction_step(&m.ripple,&m.ripple_high,0,0,.0005f,&weight) && !weight);
    for(int sign=-1;sign<=1;sign+=2) {
        cmd.value.vel=sign*5.f;
        run(&m,cmd);
        for(int i=0;i<1000;i++) motor_tick(&m);
        NEAR(m.ctrl.ripple_ff,sign>0?.15f:-.05f,1e-5);
        motor_stop(&m);
    }
    assert(motor_ripple_request(&m,load,21) && !m.ripple_slots[20]);
    assert(motor_config(&m,&p) && !m.ripple_slots[0]);
    p.ripple_enable=true;
    assert(!motor_config(&m,&p));
    p.ripple_order1=24; p.ripple_cos1=56; p.ripple_sin1=-184;
    p.ripple_order2=28; p.ripple_cos2=3; p.ripple_sin2=-5;
    fixture(&m,&h,p);
    assert(m.ripple_enabled && m.ripple.ma[0]==59 && m.ripple_slots[5]==28);
    assert(!motor_ripple_request(&m,load,sizeof load));
    p.ripple_order2=24;
    assert(!motor_config(&m,&p));
    p.ripple_order2=28; p.ripple_sin2=-20;
    assert(!motor_config(&m,&p) && m.ripple_enabled && m.ripple.ma[0]==59);
    p.ripple_sin2=-5; p.ripple_enable=false;
    assert(motor_config(&m,&p) && !m.ripple_enabled && m.ripple_slots[0]==24);
    mc_clear_ripple(&p);
    assert(motor_config(&m,&p) && !m.ripple_slots[0]);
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

    // At 400 rad/s a 5e-6 rad/s increment is smaller than half a float ULP.
    timing = mc_timing_default(.00005f);
    p.velocity_limit = 500;
    p.acceleration_limit = p.deceleration_limit = .01f;
    for (int sign=-1; sign<=1; sign+=2) {
        motion_begin(&motion,&cfg,&p,&(tRotor){.vel=sign*400.f},&timing);
        motion_step(&motion);
        assert(motion.ref.vel==sign*400.f);
        cmd.value.vel=sign*600.f;
        for (int i=0;i<2000;i++) {
            motion_accept(&motion,&cmd,&p);
            motion_step(&motion);
        }
        assert(motion.target_speed==sign*500.f);
        NEAR(motion.ref.vel,sign*400.01,2e-5);
        cmd.value.vel=0;
        motion_accept(&motion,&cmd,&p);
        for (int i=0;i<2000;i++) motion_step(&motion);
        NEAR(motion.ref.vel,sign*400.f,2e-5);
    }
}

static void test_speed_retarget(void) {
    tParameter p=parameters();
    p.velocity_limit=100;
    p.acceleration_limit=100;
    p.deceleration_limit=200;
    tMotorTiming t=mc_timing_default(.00005f);
    tCmdCfg cfg={.mode=MOTOR_SPEED_MODE,.speed_current_cap=2};
    tMcMotion m;
    tCtrl c;
    tRotor stalled={0};
    motion_begin(&m,&cfg,&p,&stalled,&t);
    ctrl_configure(&c,&p,&t,&cfg);
    motion_accept(&m,&(tCmdValue){.mode=MOTOR_SPEED_MODE,.value.vel=50},&p);
    for(int i=0;i<4000;i++){
        motion_step(&m);
        ctrl_velocity_step(&c,&m.ref,&stalled);
        assert(c.qref>=0 && c.qref<=2);
    }
    assert(c.qref==2 && m.ref.vel==50);
    // A load release with overspeed must immediately request braking.
    ctrl_velocity_step(&c,&m.ref,&(tRotor){.vel=65});
    assert(c.qref<0);
    motion_accept(&m,&(tCmdValue){.mode=MOTOR_SPEED_MODE,.value.vel=-20},&p);
    for(int i=0;i<250;i++) motion_step(&m);
    NEAR(m.ref.vel,25,1e-4);
    motion_accept(&m,&(tCmdValue){.mode=MOTOR_SPEED_MODE},&p);
    for(int i=0;i<251;i++) motion_step(&m);
    assert(m.ref.vel==0 && m.speed_residual==0);
}

static void test_speed_boost(void) {
    tParameter p=parameters();
    tMotorTiming t=mc_timing_default(.00005f);
    tCtrl c;
    assert(!p.vsched_enable);
    p.vsched_start=p.vsched_end;
    assert(!mc_config_valid(&p,&t));
    p.vsched_start=5;
    p.vsched_ratio=1.01f;
    assert(!mc_config_valid(&p,&t));
    p.vsched_ratio=.5f;
    assert(!p.boost_enable);
    p.boost_enable=true;
    p.motor_rated_current=5;
    p.motor_max_current=15;
    p.fw_enable=false;
    assert(mc_config_valid(&p,&t));
    p.boost_exit_speed=p.boost_full_speed;
    assert(!mc_config_valid(&p,&t));
    p.boost_exit_speed=30;
    ctrl_configure(&c,&p,&t,&(tCmdCfg){.mode=MOTOR_SPEED_MODE});
    c.voltage_limit=9;
    c.vref=5;
    ctrl_boost(&c,&p,0,25);
    NEAR(c.iref.d,.0025,1e-6);
    for(int k=0;k<250;k++) ctrl_boost(&c,&p,5,25);
    NEAR(c.iref.d,.5,1e-6);
    c.vref=-20;
    for(int k=0;k<200;k++) ctrl_boost(&c,&p,-20,25);
    NEAR(c.iref.d,.25,1e-6);
    c.qref=-5;
    ctrl_boost(&c,&p,-20,25);
    assert(c.iref.d==0);
    c.qref=0;
    c.vref=5;
    ctrl_boost(&c,&p,5,25);
    ctrl_boost(&c,&p,5,p.overtemp_threshold);
    assert(c.iref.d==0);
    c.fw_enable=true;
    c.iref.d=-.1f;
    ctrl_boost(&c,&p,5,25);
    assert(c.iref.d==-.1f && c.boost_id==0);
    c.fw_enable=false;
    for(int k=0;k<250;k++) ctrl_boost(&c,&p,5,25);
    c.vref=0;
    for(int k=0;k<250;k++) ctrl_boost(&c,&p,0,25);
    assert(c.iref.d==0);
}

static void test_phase_resistance(void) {
    tParameter p = parameters();
    tMotorTiming timing = mc_timing_default(.00005f);
    tCmdCfg cfg = {.mode=MOTOR_CURRENT_MODE};
    tCtrl c;
    p.motor_rs=p.motor_rw=.1f;
    p.motor_ru=.105f;
    p.motor_rv=.095f;
    const float phase[3]={2,-1,-1};
    assert(!p.phase_r_enable);
    ctrl_configure(&c,&p,&timing,&cfg);
    assert(!c.phase_r_active);
    tDq v=ctrl_step(&c,&(tRef){0},(tDq){0},1,0);
    assert(v.d==0 && v.q==0);
    p.phase_r_enable=true;
    ctrl_configure(&c,&p,&timing,&cfg);
    assert(c.phase_r_active);
    ctrl_phase_voltage(&c,phase,1,0);
    v=ctrl_step(&c,&(tRef){0},(tDq){0},1,0);
    NEAR(v.d,.005f*MATH_INSQRT3,1e-7);
    NEAR(v.q,-.005f,1e-7);
    v=ctrl_step(&c,&(tRef){0},(tDq){0},.002f,0);
    assert(c.saturated);
    NEAR(hypotf(v.d,v.q),.002f,1e-7);
    cfg.mode=MOTOR_OPENLOOP;
    ctrl_prepare(&c,&p,&timing,&cfg);
    assert(!c.phase_r_active);
    cfg.mode=MOTOR_SPEED_MODE;
    cfg.flux_calibration=true;
    ctrl_prepare(&c,&p,&timing,&cfg);
    assert(!c.phase_r_active);
    cfg.flux_calibration=false;
    p.motor_ru=.106f;
    p.motor_rv=.094f;
    ctrl_prepare(&c,&p,&timing,&cfg);
    assert(!c.phase_r_active);
    p.motor_ru=p.motor_rv=p.motor_rw=0;
    ctrl_prepare(&c,&p,&timing,&cfg);
    assert(!c.phase_r_active);
}

static void test_current_duty_compensation(void) {
    tParameter p = parameters();
    tMotorTiming timing = mc_timing_default(0.00005f);
    tCtrl c;
    ctrl_configure(&c, &p, &timing, &(tCmdCfg){.mode = MOTOR_CURRENT_MODE});
    c.voltage_compensation = (tDq){0.2f, -0.3f};
    c.hfi_voltage_d = 0.1f;
    tDq volts = ctrl_step(&c, &(tRef){0}, (tDq){0}, 1.0f, 0.0f);
    NEAR(volts.d, 0.3f, 1e-6);
    NEAR(volts.q, -0.3f, 1e-6);
    c.hfi_voltage_d = 1.0f;
    volts = ctrl_step(&c, &(tRef){0}, (tDq){0}, 1.0f, 0.0f);
    NEAR(hypotf(volts.d, volts.q), 1.0f, 1e-6);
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
    NEAR(m.ctrl.voltage.d, 0, 1e-6);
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

#ifndef XDR_SPECTRAL_RL_ONLY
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
    mock.sample.startup_hold = true;
    for (unsigned tick = 0; tick < 7; ++tick)
        motor_tick(&motor);
    assert(mock.enabled && motor.rl.state == MOTOR_RL_RUNNING);
    mock.sample.current[0] = limits.max_current + 1.f;
    motor_tick(&motor);
    assert(!mock.enabled && motor.rl.result == CAL_OVERCURRENT);
    mock.sample.current[0] = 0.f;
    assert(motor_rl_sweep_start(&motor, 2.0f, limits));
    mock.sample.vbus = 12.0f;
    unsigned enables = mock.enables;
    for (unsigned tick = 0; tick < 10; ++tick)
        motor_tick(&motor);
    assert(motor.rl.state == MOTOR_RL_FAILED && motor.rl.result == CAL_UNDERVOLTAGE);
    assert(!mock.enabled && mock.enables == enables);
}
#endif

#if XDR_RS_BENCH
static bool nonlinear_drop;
#endif
static void run_spectral_rl(tMotorCtrl *motor, tMock *mock, float rs, float inductance) {
    const float half_decay = expf(-0.5f * rs * motor->timing.dt / inductance);
    float previous_steady[3] = {0};
    unsigned waiting = 0, frozen = 0;
    float applied[3] = {0.5f, 0.5f, 0.5f};
    float rotor_rate = 0;
    for (unsigned tick = 0; tick < 450000 && motor->rl.state == MOTOR_RL_RUNNING; ++tick) {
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
#if XDR_RS_BENCH
            if (motor->rl.staircase) {
                mock->sample.adc_sequence++;
                mock->sample.adc_word = mock->sample.adc_sequence ^ 0x12345678u;
                mock->sample.adc_pair = 1;
                mock->sample.sampled_sector = 6;
                float a = fmaxf(0, mock->sample.current[0]);
                float drop = nonlinear_drop ? 0.20f*(1-expf(-a/0.65f)) : 0;
                loss = fminf(0.03f + drop, fmaxf(0, (compare[0]-average)*scale));
            }
#endif
            if (stage == XMC_R_SETTLE || stage == XMC_R_MEASURE)
                loss = fminf(0.03f, fmaxf(0.0f, (compare[0] - average) * scale));
            float q_correction = 0.f;
            float sc = 0.f, cc = 1.f;
            if (mock->salient && (stage == XMC_L750 || stage == XMC_L1000)) {
                // Superimpose the difference of two exact half-step RL
                // responses along the physical q axis. Lq = 2 * Ld.
                float theta = sensor_electrical_angle(&motor->sensor, mock->sample.angle, 0);
                sc = sinf(theta);
                cc = cosf(theta);
                float *i = mock->sample.current;
                float iq = (i[1]-i[2])*MATH_INSQRT3*cc - i[0]*sc;
                float old = (previous_steady[1]-previous_steady[2])*MATH_INSQRT3*cc - previous_steady[0]*sc;
                float next = ((compare[1]-compare[2])*MATH_INSQRT3*cc - (compare[0]-average)*sc)*scale/rs;
                float h = sqrtf(half_decay);
                q_correction = (half_decay-half_decay*half_decay)*iq +
                    (h*(1-h)-half_decay*(1-half_decay))*old + (half_decay-h)*next;
            }
            for (unsigned phase = 0; phase < 3; ++phase) {
                const float v = (compare[phase] - average) * scale;
                const float steady = (v - (phase == 0 ? loss : -0.5f * loss)) / rs;
                // Peak to valley uses the previous duty. Valley to peak uses the new duty.
                float valley = half_decay * mock->sample.current[phase] +
                               (1.0f - half_decay) * previous_steady[phase];
                mock->sample.current[phase] = half_decay * valley + (1.0f - half_decay) * steady;
                previous_steady[phase] = steady;
            }
            mock->sample.current[0] -= sc*q_correction;
            mock->sample.current[1] += (.5f*sc+MATH_SQRT3_2*cc)*q_correction;
            mock->sample.current[2] += (.5f*sc-MATH_SQRT3_2*cc)*q_correction;
        }
        if (motor->rl.precision.active && mock->sample.angle_timed) {
            mock->sample.angle_time_us += 50;
            if (mock->sample.angle_valid && !mock->shaft_locked &&
                !(mock->terminal_offset && motor->rl.staircase && motor->rl.precision.axis==0)) {
                // Free shaft, damped inertia. Drive it from the simulated
                // phase currents, independently of the commanded field.
                float theta = sensor_electrical_angle(&motor->sensor, mock->sample.angle, 0);
                const float *i = mock->sample.current;
                float iq = (i[1]-i[2])*MATH_INSQRT3*cosf(theta) - i[0]*sinf(theta);
                rotor_rate += (6000.f*iq - 100.f*rotor_rate)*motor->timing.dt;
                mock->sample.angle = MATH_ANGLE_2PI(mock->sample.angle +
                    rotor_rate*motor->timing.dt/motor->sensor.polepairs);
                if (mock->disturb_r && motor->rl.staircase && motor->rl.rs_hold_bus > 0)
                    mock->sample.angle += .05f/motor->sensor.polepairs;
                if (mock->disturb_l && motor->rl.spectral.phase==XMC_L750 &&
                    motor->rl.spectral.n==motor->rl.spectral.n_skip)
                    mock->sample.angle += .06f/motor->sensor.polepairs;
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

static void test_controller_tune(void) {
    tMotorCtrl m;
    tMock mock;
    tParameter p = parameters();
    p.motor_rs=.08f;
    p.motor_ld=25e-6f;
    p.motor_lq=35e-6f;
    p.dclbw=p.qclbw=4000.f;
    p.clbw_coef=.5f;
    p.motor_j=0;
    fixture(&m,&mock,p);
    tParameter before=p;
    assert(motor_controller_tune(&m,&p,&(tMechanicalFit){m.param.motor_ke,m.param.motor_j,m.param.motor_b})==CAL_INVALID_DATA);
    assert(!memcmp(&p,&before,sizeof p) && m.param.dclkp==before.dclkp);
    p.motor_rs=.12f;
    assert(motor_controller_tune(&m,&p,NULL)==CAL_NOT_READY);
    assert(p.dclkp==before.dclkp && m.param.dclkp==before.dclkp);
    p=before;
    assert(motor_controller_tune(&m,&p,NULL)==CAL_OK);
    assert(p.vlkp==before.vlkp && p.vlki==before.vlki);
    assert(p.dclkp<p.qclkp && p.dclki==p.qclki && p.cfalpha==m.sensor.current_alpha);
    NEAR(p.dclki,160.f,.001f);
    tMechanicalFit fit = {p.motor_ke*2, 1e-4f, .0001f};
    assert(motor_controller_tune(&m,&p,&fit)==CAL_NOT_READY);
    assert(p.motor_j==before.motor_j && m.param.motor_j==before.motor_j);
    fit.kt = p.motor_ke;
    assert(motor_controller_tune(&m,&p,&fit)==CAL_OK);
    float w=20.f*MATH_PI;
    NEAR(p.vlkp,(2*p.motor_j*w-p.motor_b)/p.motor_ke,1e-6f);
    NEAR(p.vlki,p.motor_j*w*w/p.motor_ke,1e-5f);
    const tParameter fixed=p;
    p.vsched_enable = true;
    assert(motor_controller_tune(&m,&p,&fit)==CAL_NOT_READY);
    m.param.vsched_enable = true;
    m.param.vsched_ratio = p.vsched_ratio = .75f;
    assert(motor_controller_tune(&m,&p,&fit)==CAL_OK);
    assert(p.vsched_enable && m.param.vsched_ratio == .75f && p.vsched_ratio == .75f);
    assert(p.motor_j==fit.j && p.motor_b==fit.b && m.param.motor_j==fit.j && m.param.motor_b==fit.b);
    NEAR(p.vlkp,(p.motor_j*(2000.f/7.5f)-p.motor_b)/p.motor_ke,1e-6f);
    NEAR(p.vlki,.5f*p.motor_j*w*w/p.motor_ke,1e-5f);
    float scheduled_kp=p.vlkp;
    m.param.vsched_ratio = p.vsched_ratio = .1f;
    assert(motor_controller_tune(&m,&p,&fit)==CAL_OK);
    float high=(p.motor_b+p.motor_ke*p.vlkp*.1f)/p.motor_j;
    NEAR(p.vlki,p.motor_j*high*high*.25f/p.motor_ke,1e-6f);
    NEAR(p.vlkp,scheduled_kp,1e-6f);
    m.param.vsched_ratio = p.vsched_ratio = .75f;
    assert(motor_controller_tune(&m,&p,&fit)==CAL_OK);
    assert(p.vlki==m.param.vlki && p.plkp==before.plkp && p.mit_kp==before.mit_kp);
    // Test fixed gain and both schedule endpoints with first-order torque lag.
    for (int variant=0; variant<3; ++variant) for (int direction=-1; direction<=1; direction+=2) {
        tCtrl c;
        tCmdCfg cfg={.mode=MOTOR_SPEED_MODE};
        ctrl_configure(&c,variant ? &p : &fixed,&m.timing,&cfg);
        if (variant==2) c.vel.kp*=p.vsched_ratio;
        float dt=m.timing.dt*m.timing.medium_div,iq=0,vel=0;
        for (int k=0;k<1000;k++) {
            ctrl_velocity_step(&c,&(tRef){.vel=direction},&(tRotor){.vel=vel});
            iq+=(1.f-expf(-2000.f*dt))*(c.qref-iq);
            vel+=dt*(iq*p.motor_ke-p.motor_b*vel)/p.motor_j;
            assert(isfinite(vel) && fabsf(vel)<1.2f);
        }
        NEAR(vel,direction,.002f);
    }
    assert(!mock.enabled && !mock.enables && m.mode==MOTOR_IDLE);
    before=p;
    m.param.motor_b=1;
    assert(motor_controller_tune(&m,&p,&(tMechanicalFit){m.param.motor_ke,m.param.motor_j,m.param.motor_b})==CAL_INVALID_DATA);
    m.param.motor_b=0;
    m.param.motor_ke=NAN;
    assert(motor_controller_tune(&m,&p,&(tMechanicalFit){m.param.motor_ke,m.param.motor_j,m.param.motor_b})==CAL_INVALID_DATA);
    m.param=before;
    m.param.motor_ld=0;
    assert(motor_controller_tune(&m,&p,NULL)==CAL_INVALID_DATA);
    m.param=before;
    m.mode=MOTOR_SPEED_MODE;
    assert(motor_controller_tune(&m,&p,&(tMechanicalFit){m.param.motor_ke,m.param.motor_j,m.param.motor_b})==CAL_BUSY);
    assert(!memcmp(&p,&before,sizeof p) && !mock.enables);
}

static void test_common_window(void) {
    tRsTrace trace[3]={0};
    tPrecisionRl p={0};
    for (unsigned a=0;a<3;++a) {
        trace[a].count=14;
        trace[a].limit=5;
        for (unsigned k=0;k<7;++k) {
            float i=.75f+.5f*k;
            float u=.03f+.07f*i;
            if (a==0 && k<2) u-=.015f*(2-k);
            if (a==1 && k==6) u+=.015f;
            trace[a].points[k]=trace[a].points[13-k]=(tRsPoint){i,u,i,0,0};
        }
    }
    assert(rs_common_fit(trace,&p) && rs_fit.first==3 && rs_fit.last==6);
    for (int a=0;a<3;++a) NEAR(p.slope[a],.07,1e-6);
    for (int k=0;k<14;++k) trace[2].points[k].u*=1.2f;
    assert(rs_common_fit(trace,&p) && !star_resistance(p.slope,&p.resistance));
    trace[2].points[3].u+=.05f;
    assert(!rs_common_fit(trace,&p));
}

static void test_precision_rl(void) {
    test_common_window();
    const tMotorRlLimits limits = {.min_voltage=12,.max_voltage=30,.max_current=5};
    for (int failure=-4; failure<=4; ++failure) {
        tMotorCtrl m;
        tMock mock;
        tParameter p=parameters();
        p.phase_r_enable = failure==-3;
        float current = failure==-2 ? 20.f : failure==-1 ? 2.f : 5.f;
        tMotorRlLimits gate = limits;
        gate.max_current = p.motor_rated_current = current;
        p.motor_rs=.09f;
        p.motor_ld=p.motor_lq=9.4e-6f;
        fixture(&m,&mock,p);
        mock.sample.vbus=16;
        mock.sample.pwm_period=4249;
        mock.sample.angle_timed=true;
        mock.sample.angle_valid=failure!=1;
        assert(!motor_rl_precision_start(&m,current+1,gate));
        mock.sample.angle = (failure<0 ? 5.8f : .7f)/m.sensor.polepairs;
        // Replay the stable 0.254 electrical rad offset observed at U.
        mock.terminal_offset = failure==-4;
        if (mock.terminal_offset) mock.sample.angle = .25426f/m.sensor.polepairs;
        mock.salient = failure==-3;
        mock.shaft_locked = failure==2;
        mock.disturb_r = failure==4;
        mock.disturb_l = failure==3;
        assert(motor_rl_precision_start(&m,current,gate));
        run_spectral_rl(&m,&mock,.08f,9e-6f);
        assert(!mock.enabled);
        if (failure>0) {
            assert(m.rl.state==MOTOR_RL_FAILED && !motor_rl_apply(&m,&p));
            assert(m.rl.result==(failure==1 ? CAL_ENCODER_SIGNAL :
                                 failure==2 ? CAL_TIMEOUT : CAL_INVALID_DATA));
            continue;
        }
        assert(m.rl.state==MOTOR_RL_DONE && m.rl.precision.axis==2);
        for (int j=0;j<3;j++) NEAR(m.rl.precision.resistance.phase[j],.08f,.002f);
        assert(m.rl.precision.split==mock.salient && motor_rl_apply(&m,&p));
        assert(p.phase_r_enable==mock.salient);
        NEAR(p.motor_ru,m.rl.precision.resistance.phase[0],1e-7);
        NEAR(p.motor_rv,m.rl.precision.resistance.phase[1],1e-7);
        NEAR(p.motor_rw,m.rl.precision.resistance.phase[2],1e-7);
        NEAR(p.motor_rs,.08f,.001f);
        if (mock.salient) {
            NEAR(p.motor_lq,18e-6f,.5e-6f);
        } else assert(p.motor_ld==p.motor_lq);
        NEAR(p.motor_ld,9e-6f,.25e-6f);
        assert(motor_rl_start(&m,current,gate) && !m.rl.precision.active);
        motor_rl_abort(&m,CAL_ABORTED);
    }
}

static void test_combined_rl_apply(void) {
    const tMotorRlLimits limits = {.min_voltage=12, .max_voltage=30, .max_current=5};
    for (int failure = 0; failure <= 2; ++failure) {
        tMotorCtrl motor;
        tMock mock;
        tParameter p = parameters();
        p.motor_rated_current = 5;
        p.motor_ru=p.motor_rv=p.motor_rw=.09f;
        p.phase_r_enable=true;
        p.motor_rs = .09f;
        p.motor_ld = p.motor_lq = 9.4e-6f;
        fixture(&motor, &mock, p);
        mock.sample.vbus = 16;
        mock.sample.pwm_period = 4249;
        assert(motor_rl_start(&motor, 5, limits) && motor.rl.staircase);
        tParameter before = p;
        if (failure == 1) { // No current response during the staircase.
            for (int n = 0; n < 100000 && motor.rl.state == MOTOR_RL_RUNNING; ++n) {
                motor_tick(&motor);
                motor_rl_poll(&motor);
            }
        } else {
            if (failure == 2) motor.rl.spectral_cfg.i_min_frac = 100;
            run_spectral_rl(&motor, &mock, .08f, 9e-6f);
        }
        assert(!mock.enabled && motor.rl.state != MOTOR_RL_RUNNING);
        assert(motor.rl.spectral.res.r_valid == (failure != 1));
        if (failure) {
            assert(!motor_rl_apply(&motor, &p));
            assert(!memcmp(&before, &p, sizeof(p)));
        } else {
            assert(motor_rl_apply(&motor, &p));
            assert(p.phase_r_enable && !p.motor_ru && !p.motor_rv && !p.motor_rw);
            NEAR(p.motor_rs, .08f, .001f);
            NEAR(p.motor_ld, 9e-6f, .2e-6f);
            assert(p.motor_ld == p.motor_lq && p.dclbw > 0);
        }
    }
}

static void check_rl_point(float rs, float inductance, int limit) {
const tMotorRlLimits limits = {.min_voltage=12, .max_voltage=30, .max_current=5};
    tMotorCtrl motor;
    tMock mock;
    tParameter p = parameters();
    p.motor_rated_current = 5;
    p.motor_rs = rs;
    p.motor_ld = p.motor_lq = inductance;
    fixture(&motor, &mock, p);
    mock.sample.vbus = 16;
    mock.sample.pwm_period = 4249;
    assert(motor_rl_diagnostic_start(&motor, limit, limits));
    assert(motor.rl.staircase);
    run_spectral_rl(&motor, &mock, p.motor_rs, p.motor_ld);
    const xmc_result_t *r = &motor.rl.spectral.res;
    const xmc_t *cal = &motor.rl.spectral;
    printf("RL %d A %.1f mOhm %.1f uH: %.4f mOhm, %.4f/%.4f uH\n",
           limit, rs*1e3, inductance*1e6, r->Rs*1e3, r->L0*1e6, cal->debug.l1000.l0_h*1e6);
    assert(motor.rl.state == MOTOR_RL_DONE && !mock.enabled && r->r_valid && r->l0_valid);
    NEAR(r->Rs, p.motor_rs, 0.001f);
    NEAR(r->L0, p.motor_ld, 0.02f * inductance);
    assert(cal->have_l750 && cal->have_l1000);
    // Imaginary part of the midpoint-sampled RL impedance divided by omega.
    double b = exp(-0.5 * rs * motor.timing.dt / inductance);
    for (int j = 0; j < 2; ++j) {
        double w = MATH_2PI * (j ? cal->cfg->f_l2 : cal->cfg->f_l);
        double angle = w * motor.timing.dt;
        double expected = rs*b*(1+b)*sin(angle) / ((1-b)*(1+b*b+2*b*cos(angle))*w);
        NEAR(j ? cal->debug.l1000.l0_h : cal->debug.l750.l0_h, expected, 0.01e-6);
    }
}

#if XDR_RS_BENCH
static void test_rs_replay(const char *path) {
    tRsTrace data;
    _Static_assert(sizeof data == 292, "V4.4.7 dump layout");
    FILE *file = fopen(path, "rb");
    assert(file && fread(&data, sizeof data, 1, file) == 1 && fgetc(file) == EOF);
    fclose(file);
    rs_trace = data;
    assert(rs_bench_fit());
    printf("RS_FIT %.0f %u %u %.6f %.6f %.6f %.6f\n", data.limit,
           (unsigned)rs_fit.first, (unsigned)rs_fit.last, rs_fit.ohm*1000,
           rs_fit.rms_v*1000, rs_fit.direction*100, rs_fit.spread*100);
    rs_trace.count = 13;
    assert(!rs_bench_fit() && !rs_fit.first);
    rs_trace = data;
    rs_trace.peak = data.limit + 1.f;
    assert(rs_bench_fit());
    rs_trace.peak = NAN;
    assert(!rs_bench_fit());
    rs_trace = data;
    rs_trace.points[0].u = NAN;
    assert(!rs_bench_fit());
    rs_trace = data;
    for (int k=0; k<14; ++k)
        rs_trace.points[k].i = 1;
    assert(!rs_bench_fit());
}

static void test_rs_staircase(void) {
    tMotorCtrl m;
    tMock mock;
    tParameter p = parameters();
    p.motor_rated_current = 5;
    const tMotorRlLimits limits = {.min_voltage=12, .max_voltage=30, .max_current=5};
    for (unsigned axis=1;axis<=6;++axis) {
        fixture(&m,&mock,p);
        mock.sample.vbus=16;
        mock.sample.pwm_period=4249;
        assert(!motor_low_rs_start(&m,0,limits) && !motor_low_rs_start(&m,7,limits));
        assert(motor_low_rs_start(&m,axis,limits));
        run_spectral_rl(&m,&mock,.09f,9.4e-6f);
        assert(m.rl.state==MOTOR_RL_DONE && !mock.enabled && !motor_rl_apply(&m,&p));
        assert(rs_trace.count==14 && rs_trace.peak<1.5f);
        for(unsigned k=0;k<14;k++) {
            tRsPoint point=rs_trace.points[k];
            assert(point.u>0 && fabsf(point.i-point.target)<.05f);
        }
    }
    for (int trial=0; trial<6; ++trial) {
        int limit = 3 + trial%3;
        nonlinear_drop = trial >= 3;
        fixture(&m, &mock, p);
        mock.sample.vbus = 16;
        mock.sample.pwm_period = 4249;
        assert(!motor_rs_bench_start(&m, 5.1f, limits));
        assert(motor_rs_bench_start(&m, limit, limits));
        run_spectral_rl(&m, &mock, 0.09f, 9.4e-6f);
        assert(m.rl.state == MOTOR_RL_DONE && !mock.enabled && !motor_rl_apply(&m, &p));
        assert(rs_trace.count == 14 && rs_trace.peak < limit);
        assert(rs_windows[0].step == 14 && rs_windows[0].count == 800);
        assert(rs_windows[1].step == 6 && rs_windows[1].count == 800);
        bool valid = rs_bench_fit();
        assert(valid == (!nonlinear_drop || limit != 3));
        if (!nonlinear_drop) {
            assert(rs_fit.first == 1 && rs_fit.last == 7);
            NEAR(rs_fit.ohm, 0.09f, 0.00025f);
        }
        for (int k=0; k<14; ++k) {
            tRsPoint pt = rs_trace.points[k];
            printf("RS_POINT %d %d %d %.8f %.8f %.8f %.8f %.8f\n",
                   nonlinear_drop, limit, k, pt.target, pt.u, pt.i, pt.ripple, pt.drift);
        }
    }
    fixture(&m, &mock, p);
    mock.sample.vbus = 16;
    mock.sample.pwm_period = 4249;
    assert(motor_rs_bench_start(&m, 5, limits));
    inject_ripple = true;
    bus_step = -0.08f;
    run_spectral_rl(&m, &mock, 0.09f, 9.4e-6f);
    inject_ripple = false;
    bus_step = 0;
    assert(!mock.enabled && m.rl.result == CAL_INVALID_DATA && rs_trace.count == 5);
    assert(rs_trace.points[5].ripple > 0.30f && !rs_bench_fit());
    assert(rs_windows[1].step == 6 && rs_windows[1].count == 800);
    double sum = 0, sum2 = 0;
    for (unsigned j=0; j<800; ++j) {
        tRsFrame f = rs_windows[1].frames[j];
        assert(f.vbus == (j < 400 ? 16.0f : 15.92f));
        for (unsigned phase=0; phase<3; ++phase)
            assert(f.compare[phase] == rs_windows[1].frames[0].compare[phase]);
        assert(f.sequence == rs_windows[1].frames[0].sequence+j);
        assert(f.adc == (f.sequence ^ 0x12345678u) && f.pair == 1 && f.sector == 6);
        sum += f.current[0];
        sum2 += f.current[0]*f.current[0];
    }
    NEAR(sum/800, rs_trace.points[5].i, 0.0001);
    NEAR(sqrt(sum2/800-sum*sum/640000), rs_trace.points[5].ripple, 0.001);
    fixture(&m, &mock, p);
    mock.sample.vbus = 16;
    mock.sample.pwm_period = 4249;
    assert(motor_rs_bench_start(&m, 5, limits));
    bus_step = 0.6f;
    run_spectral_rl(&m, &mock, 0.09f, 9.4e-6f);
    bus_step = 0;
    assert(!mock.enabled && m.rl.result == CAL_INVALID_DATA && rs_trace.count == 5);
    assert(motor_rs_bench_start(&m, 3, limits));
    assert(!rs_windows[0].count && !rs_windows[1].count);
    mock.sample.current[0] = 3.1f;
    for (int i=0; i<50 && m.rl.state==MOTOR_RL_RUNNING; ++i)
        motor_tick(&m);
    assert(!mock.enabled && m.rl.result == CAL_OVERCURRENT);
}
#endif

static void test_rl_current_sweep(void) {
    const float resistances[] = {0.089f, 0.090f, 0.103f};
    const float inductances[] = {8.9e-6f, 9.2e-6f, 9.4e-6f};
    for (int limit = 4; limit <= 5; ++limit) {
        for (unsigned i = 0; i < 3; ++i)
            for (unsigned j = 0; j < 3; ++j)
                check_rl_point(resistances[i], inductances[j], limit);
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

    // V5.13B startup sample. Exercise both sides of the independent trip limit.
    for (int trip = 0; trip < 2; ++trip) {
        tMotorRlLimits bounds = limits;
        bounds.max_current = trip ? 5.5f : 12.f;
        motor.param.motor_rs = .075f;
        assert(motor_rl_start(&motor, 5.f, bounds) && motor.rl.staircase);
        memset(mock.sample.current, 0, sizeof mock.sample.current);
        for (unsigned tick = 0; tick < 20; ++tick) motor_tick(&motor);
        assert(mock.enabled);
        mock.sample.current[0] = 5.896280f;
        mock.sample.current[1] = -2.952798f;
        mock.sample.current[2] = -2.943482f;
        motor_tick(&motor);
        assert(mock.enabled == !trip);
        assert(trip ? motor.rl.result == CAL_OVERCURRENT : motor.rl.state == MOTOR_RL_RUNNING);
        NEAR(motor.rl.diagnostic_peak, 5.896280f, 1e-5f);
        motor_stop(&motor);
    }
    motor.param.motor_rs = p.motor_rs;
    assert(motor_rl_diagnostic_start(&motor, 1.0f, limits));
    memset(mock.sample.current, 0, sizeof mock.sample.current);
    mock.sample.current[0] = 1.1f;
    for (unsigned tick = 0; tick < 20 && motor.rl.state == MOTOR_RL_RUNNING; ++tick)
        motor_tick(&motor);
    assert(motor.rl.state == MOTOR_RL_RUNNING && mock.enabled);
    NEAR(motor.rl.diagnostic_peak, 1.1f, 1e-6f);
    mock.sample.current[0] = limits.max_current;
    motor_tick(&motor);
    assert(motor.rl.state == MOTOR_RL_RUNNING && mock.enabled);
    mock.sample.current[0] = limits.max_current + 0.1f;
    motor_tick(&motor);
    assert(motor.rl.result == CAL_OVERCURRENT && !mock.enabled);
    NEAR(motor.rl.diagnostic_peak, limits.max_current + 0.1f, 1e-6f);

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
    assert(motor_rl_diagnostic_start(&motor, 2.5f, limits));
    assert(!motor.rl.staircase);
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

    assert(motor_rl_start(&motor, 2.5f, limits));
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

static void test_psif_angle(void) {
    tParameter p = parameters();
    p.motor_polepairs = 14;
    p.theta_offset = .13855776f;
    for (int sign = -1; sign <= 1; sign += 2) {
        p.positive_dir = sign > 0;
        tMcSensor s;
        sensor_init(&s, &p, .00005f);
        s.rotor.vel_e = sign * 300.f;
        float raw = MATH_ANGLE_2PI(sign * (p.theta_offset + .1f));
        float projected = sensor_electrical_angle(&s, raw, .0005f);
        NEAR(projected, MATH_ANGLE_2PI(sign * 1.55f), 2e-5f);
    }
}

static void test_encoder_velocity_step(void) {
    tParameter p = parameters();
    for (int speed_mode = 0; speed_mode <= 1; ++speed_mode)
    for (int sign = -1; sign <= 1; sign += 2) {
        tMcSensor s;
        sensor_init(&s, &p, 0.00005f);
        s.speed_mode = speed_mode;
        tMcSample a = {.angle_timed=true, .angle_valid=true, .angle=3.0f};
        sensor_feedback(&s, &a);
        unsigned t90 = 0;
        float peak = 0;
        for (unsigned i = 1; i <= 1000; ++i) {
            a.angle_time_us = i * 50;
            a.angle = 3.0f + sign * 20.0f * a.angle_time_us * 1e-6f;
            sensor_feedback(&s, &a);
            float speed = sign * s.rotor.vel;
            if (!t90 && speed >= 18.0f)
                t90 = a.angle_time_us;
            if (speed > peak)
                peak = speed;
        }
        printf("PLL %+d rad/s: T90=%u us, peak=%.3f rad/s (magnitude)\n", sign*20, t90, peak);
        assert(t90 && t90 <= (speed_mode ? 4000u : 10000u) && peak < 22.0f);
        NEAR(s.rotor.vel, sign * 20, 0.01);
        // Reverse without resetting the PLL. Its velocity initially has the old sign.
        for (unsigned i = 1; i <= 1000; ++i) {
            a.angle_time_us += 50;
            a.angle = 3.0f + sign * .001f * (1000 - i);
            sensor_feedback(&s, &a);
            NEAR(s.rotor.theta, a.angle, 1e-6);
        }
        NEAR(s.rotor.vel, -sign * 20, 0.01);
    }
}

static void test_encoder_timing(void) {
    tParameter p = parameters();
    for (int sign = -1; sign <= 1; sign += 2) {
        tMcSensor s;
        sensor_init(&s, &p, 0.00005f);
        tMcSample a = {.angle_timed=true, .angle_valid=true,
                       .angle=MATH_ANGLE_2PI(-sign * 0.02f)};
        sensor_feedback(&s, &a);
        sensor_zero(&s);
        a.angle_time_us += ENC_MAX_AGE_US + 1;
        a.angle = MATH_ANGLE_2PI(sign * 0.03f);
        sensor_feedback(&s, &a);
        NEAR(s.rotor.pos, sign * 0.05f, 1e-6);
        assert(s.turns == sign && s.vel == 0 && s.angle == a.angle);
    }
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
            float predicted = a.angle + vel * 65e-6f;
            NEAR(MATH_ANGLE_PI(s.rotor.theta - predicted), 0, 1e-6);
            NEAR(MATH_ANGLE_PI(s.rotor.theta_e -
                 (predicted - s.commutation_offset) * s.polepairs), 0, 2e-5);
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
        assert(s.angle == 2 && s.vel == 0 && s.rotor.theta == 2);
        sensor_angle(&s, 2.01f);
        assert(s.rotor.theta == 2.01f && s.angle != s.rotor.theta);
    }
}

static void test_position_enable(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p=parameters();
    tCmdCfg cfg={.mode=MOTOR_POSITION_MODE};
    p.pos_pidmode=POS_PID_PVC;
    p.vlkp=p.vlki=0;
    fixture(&m,&h,p);
    assert(!motor_cmd_cfg(&m,&cfg) && m.mode==MOTOR_IDLE && !h.enabled);
    p.pos_pidmode=POS_PID_PC;
    assert(cmd_config_valid(&cfg,&p));
    p.plkp=p.plki=0;
    assert(!cmd_config_valid(&cfg,&p)); // D alone cannot hold an angle
    p.plkp=1;
    p.qclkp=p.qclki=0;
    assert(!cmd_config_valid(&cfg,&p));
    p=parameters();
    p.dclkp=p.dclki=0;
    assert(!cmd_config_valid(&cfg,&p));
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
    tParameter saved = p;
    // L10: reverse during acceleration, reach both soft limits, then return.
    for (int sign = -1; sign <= 1; sign += 2) {
        const float origin = 5.63f, span = .012271846f;
        p.pos_min_limit = origin - span;
        p.pos_max_limit = origin + span;
        p.acceleration_limit = p.deceleration_limit = .25f;
        motion_begin(&s, &cfg, &p, &(tRotor){.pos=origin}, &t);
        const int sequence[] = {2, -2, 2, 0};
        for (int k = 0; k < 4; ++k) {
            cmd.value.position.pos = origin + sign * sequence[k] * span;
            motion_accept(&s, &cmd, &p);
            float expected = origin + sign * sequence[k] * .5f * span;
            assert(s.target_pos == expected);
            int count = (int)((k ? 1.f : .2f) / s.dt);
            for (int j = 0; j < count; ++j) {
                float old = s.ref.vel;
                motion_step(&s);
                assert(s.ref.pos >= p.pos_min_limit && s.ref.pos <= p.pos_max_limit);
                assert(old * s.ref.vel >= 0.f);
            }
            if (!k) assert(s.ref.vel * sign > 0.f);
            else assert(s.ref.pos == expected && s.ref.vel == 0.f);
        }
    }
    p = saved;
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
    // Drive the actual voltage limiter, then demand braking while still clipped.
    for (int sign=-1; sign<=1; sign+=2) {
        tCtrl drive;
        ctrl_configure(&drive,&p,&t,&(tCmdCfg){.mode=MOTOR_SPEED_MODE});
        tRef demand={.vel=sign};
        ctrl_velocity_step(&drive,&demand,&(tRotor){0});
        ctrl_step(&drive,&demand,(tDq){0},.001f,0);
        assert(drive.saturated && sign*drive.voltage.q>0);
        float saved=drive.vel.integral;
        ctrl_velocity_step(&drive,&demand,&(tRotor){0});
        assert(drive.vel.integral==saved);
        demand.vel=-sign;
        ctrl_velocity_step(&drive,&demand,&(tRotor){0});
        assert(sign*drive.qref<0 && sign*drive.vel.integral<sign*saved);
    }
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

#if XDR_IQ_STEP
#include "../../app/iq_step.h"

static void step_tick(tMotorCtrl *m) {
    step_before(m,true);
    motor_tick(m);
    step_after(m,(uint16_t[]){100,200,300},4250,400,500,600,3);
}

static void test_fixed_preloads(void) {
    for (unsigned test=0; test<5; ++test) {
        tMotorCtrl m;
        tMock h;
        tParameter p=parameters();
        p.motor_rated_current=5;
        fixture(&m,&h,p);
        h.sample.vbus=16;
        run(&m,(tCmdValue){.mode=MOTOR_OPENLOOP});
        iq_step.request=test==0 ? 22 : 23;
        tPwmFrame frame;
        for(unsigned i=0; i<STEP_ROWS; ++i) {
            if(i==51 && test==2) h.sample.current[2]=1.2f;
            if(i==51 && test==3) iq_step.request=2;
            step_before(&m,!(i==51 && test==4));
            if(i==51 && test>=3) {
                assert(!h.enabled && !step_fixed_frame(&frame));
                break;
            }
            bool fixed=step_fixed_frame(&frame);
            assert(fixed==(i>=30 && i<110));
            if (fixed) {
                assert(frame.sector==3 && frame.compare[0]==(test ? 2080 : 2088));
                assert(frame.compare[1]==(test ? 2177 : 2169) && frame.compare[2]==(test ? 2110 : 2126));
            }
            motor_tick(&m);
            step_after(&m,(uint16_t[]){1,2,3},4249,1,2,3,3);
            if(i==51 && test==2) break;
        }
        assert(!h.enabled && !step_fixed_frame(&frame));
        assert(iq_step.count==(test<2 ? STEP_ROWS : 51));
        assert(iq_step.state==(test<2 ? STEP_DONE : test==4 ? STEP_MISSED : STEP_ABORTED));
    }
}

static void test_voltage_scan(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p=parameters();
    p.motor_rated_current=5;
    for (int test=0;test<7;test++) {
        fixture(&m,&h,p);
        h.sample.vbus=16;
        h.sample.angle=0.45f;
        run(&m,(tCmdValue){.mode=MOTOR_OPENLOOP});
        iq_step.request=test==1 ? 21 : 20;
        float axis=m.sensor.rotor.theta_e;
        for (int i=0;i<SCAN_ROWS;i++) {
            if (i==60) {
                if (test==2) h.sample.current[1]=-2.5f;
                if (test==3) step_before(&m,false);
                if (test==4) iq_step.request=2;
                if (test==5) h.sample.vbus=14;
                if (test==6) m.sensor.rotor.vel=3;
            }
            step_tick(&m);
            if (i==60 && test>=2) {
                assert(!h.enabled && iq_step.count==60);
                assert(iq_step.state==(test==3 ? STEP_MISSED : STEP_ABORTED));
                break;
            }
            float v=(i<20 || i>=380) ? 0 : (1+(i-20)/40)*(test==1 ? -0.04f : 0.04f);
            NEAR(iq_step.rows[i].ud,v,1e-6);
            NEAR(iq_step.rows[i].uq,axis,1e-6);
            if (i<SCAN_ROWS-1) {
                tAb ab=pwm_voltage(&h.written,16);
                NEAR(ab.alpha,v*cosf(axis),1e-5);
                NEAR(ab.beta,v*sinf(axis),1e-5);
            }
        }
        if (test<2) assert(iq_step.state==STEP_DONE && iq_step.count==400 && !h.enabled);
    }
}

static void test_iq_step(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p=parameters();
    p.motor_rated_current=5;
    const float expected[]={0.25f,-0.25f,0.5f,-0.5f,1,-1,2,-2};
#if XDR_COMP_TRIAL
    p.motor_rs=0.090853244f;
    for (unsigned source=0;source<=STEP_F4;source++)
#endif
    for (unsigned level=0;level<8;level++)
    for (unsigned phase=0;phase<10;phase++) {
        fixture(&m,&h,p);
        iq_step.request=1;
        step_tick(&m);
        assert(!h.enabled && iq_step.state==STEP_REJECTED);
        run(&m,(tCmdValue){.mode=MOTOR_CURRENT_MODE});
        for (unsigned i=0;i<phase;i++) step_tick(&m);
#if XDR_COMP_TRIAL
        iq_step.request=100*(1+source/4)+level*4+source%4;
#else
        iq_step.request=10+level;
#endif
        unsigned high=0;
        for (unsigned i=0;i<STEP_ROWS;i++) {
            step_tick(&m);
            assert(iq_step.count==i+1 && iq_step.rows[i].vbus==24);
#if XDR_COMP_TRIAL
            assert(step_source==source);
            static const unsigned profiles[]={0,2,2,2,1,2,3,4,5,6,7,8,7,7,7,7};
            assert(step_profile()==profiles[source]);
            if (source>=STEP_F1) {
                float a=iq_step.rows[i].iq_ref;
                float gain=source==STEP_F4 ? 2 : source==STEP_F3 ? 1.5f : 0;
                float ff=copysignf(fminf(.1f,gain*p.motor_rs*fmaxf(0,fabsf(a)-.25f)),a);
                NEAR(m.ctrl.voltage_compensation.q,ff,1e-6);
                NEAR(m.ctrl.iq.kp,p.qclkp*(source==STEP_F1 ? 1 : 1.25f),1e-6);
                NEAR(m.ctrl.iq.ki_dt,p.qclki*m.timing.dt*(source==STEP_F1 ? 1 : 1.1f),1e-8);
                NEAR(m.ctrl.id.kp,p.dclkp,1e-6);
                assert(m.param.qclkp==p.qclkp && m.param.qclki==p.qclki);
            } else if (source>=STEP_D1) {
                static const float ns[]={200,300,400,300,300,350,400,400};
                static const float blend[]={.76f,.76f,.76f,.40f,.40f,.50f,.55f,.76f};
                unsigned k=source-STEP_D1;
                NEAR(comp_trial[k].seconds*1e9f,ns[k],1e-4);
                NEAR(comp_trial[k].gain,1.0f/blend[k],1e-6);
                assert(comp_trial[k].seconds<=COMP_TRIAL_MAX_S);
            }
            tMotorCtrl probe={0};
            probe.sensor.sin=1;
            probe.sensor.i_dq=(tDq){1,-2};
            probe.ctrl.iref=(tDq){-2,3};
            float out[3];
            const float *abc=step_phases(&probe,out);
            if (source<2) assert(abc==probe.sensor.is);
            else {
                NEAR(abc[0],source==2 ? 2 : -3,1e-6);
                NEAR((abc[1]-abc[2])*MATH_INSQRT3,source==2 ? 1 : -2,1e-6);
                NEAR(abc[0]+abc[1]+abc[2],0,1e-6);
            }
#endif
            assert(iq_step.rows[i].sampled[1]==200 && iq_step.rows[i].preload[2]==600);
            assert(iq_step.rows[i].period==4250 && iq_step.rows[i].sector==3);
            if (iq_step.rows[i].iq_ref==expected[level]) {
                assert(i>=31 && i<120);
                high++;
            } else assert(iq_step.rows[i].iq_ref==0);
        }
        assert(high==80 && iq_step.state==STEP_DONE && !h.enabled && m.mode==MOTOR_IDLE);
#if XDR_COMP_TRIAL
        step_tick(&m);
        assert(step_source==source && iq_step.state==STEP_DONE);
        if (source>=STEP_F1) {
            run(&m,(tCmdValue){.mode=MOTOR_CURRENT_MODE});
            assert(m.ctrl.iq.kp==p.qclkp && m.ctrl.iq.ki_dt==p.qclki*m.timing.dt);
            assert(!m.ctrl.voltage_compensation.q);
            motor_stop(&m);
        }
#endif
    }
    for (int cause=0;cause<5;cause++) {
        fixture(&m,&h,p);
        run(&m,(tCmdValue){.mode=MOTOR_CURRENT_MODE});
        iq_step.request=1;
        for (int i=0;i<60;i++) step_tick(&m);
        assert(iq_step.state==STEP_RUNNING && m.ctrl.iref.q==1);
        if (cause==0) step_before(&m,false);
        if (cause==1) iq_step.request=2;
        if (cause==2) m.sensor.rotor.vel=3;
        if (cause==3) assert(motor_cmd_set(&m,&(tCmdValue){.mode=MOTOR_CURRENT_MODE,.value.current=2}));
        if (cause==4) motor_stop(&m);
        step_tick(&m);
        assert(iq_step.state==(cause ? STEP_ABORTED : STEP_MISSED));
        assert(!h.enabled && m.mode==MOTOR_IDLE && iq_step.count==60);
    }
}
#endif

static void test_neutral_start(void) {
    for (unsigned mode=MOTOR_OPENLOOP; mode<=MOTOR_MIT_MODE; ++mode) {
        tMotorCtrl m;
        tMock h;
        fixture(&m,&h,parameters());
        tCmdCfg cfg=cmd_default(mode,&m.param);
        assert(motor_cmd_cfg(&m,&cfg));
        for (int k=0;k<3;k++) motor_tick(&m);
        unsigned slot=m.medium_slot;
        h.sample.startup_hold=true;
        h.sample.current[0]=5.f;
        h.sample.current[1]=h.sample.current[2]=-2.5f;
        for (int k=0;k<4;k++) {
            motor_tick(&m);
            assert(h.enabled && h.enables==1 && slot==m.medium_slot);
            assert(!m.sensor.current_seeded && !m.ctrl.iq.integral && !m.ctrl.id.integral);
            for(int j=0;j<3;j++) assert(h.written.duty[j]==.5f);
        }
        memset(h.sample.current,0,sizeof(h.sample.current));
        h.sample.startup_hold=false;
        motor_tick(&m);
        assert(m.sensor.current_seeded && m.medium_slot!=slot);
        assert(!m.sensor.i_dq.d && !m.sensor.i_dq.q);
        motor_stop(&m);
        assert(!h.enabled);
    }
}

// Independent stationary-frame RL load, driven by reconstructed PWM voltage.
static void test_encoder_sweep_tracking(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p = parameters();
    const float rs = .3f, inductance = .001f;
    p.motor_rated_current = 5.f;
    p.dclkp = p.qclkp = inductance * 2000.f;
    p.dclki = p.qclki = rs * 2000.f;
    p.cfalpha = .5f;
    fixture(&m, &h, p);
    m.enc_current.target = 3.f;
    m.enc_current.ramp_step = 3.f * m.timing.dt / .1f;
    run(&m, (tCmdValue){.mode=MOTOR_OPENLOOP});
    const float decay = expf(-rs * m.timing.dt / inductance);
    float a=0, b=0, peak_d=0, peak_q=0;
    for (int k=0; k<34000; ++k) {
        tAb u = pwm_voltage(&h.written, h.sample.vbus);
        a = decay*a + (1-decay)*u.alpha/rs;
        b = decay*b + (1-decay)*u.beta/rs;
        h.sample.current[0] = a;
        h.sample.current[1] = -.5f*a + MATH_SQRT3_2*b;
        h.sample.current[2] = -.5f*a - MATH_SQRT3_2*b;
        if (k>=6000 && k%20==0) {
            float angle = (k<=20000 ? k-6000 : 34000-k)*m.timing.dt*10.f;
            tCmdValue command = {.mode=MOTOR_OPENLOOP};
            command.value.openloop.value = angle;
            assert(motor_cmd_set(&m, &command));
        }
        if (k>=6000) {
            float theta = motion_openloop_angle(&m.motion);
            float d = a*cosf(theta)+b*sinf(theta);
            float q = b*cosf(theta)-a*sinf(theta);
            assert(isfinite(d) && isfinite(q));
            peak_d = fmaxf(peak_d, fabsf(d-3.f));
            peak_q = fmaxf(peak_q, fabsf(q));
        }
        motor_tick(&m);
        if (k==13000) assert(fabsf(m.sensor.transform_angle-3.5f)<.03f);
    }
    printf("Encoder RL sweep peak errors d=%.5f q=%.5f A\n", peak_d, peak_q);
    assert(peak_d<.03f && peak_q<.08f);
    motor_stop(&m);
}

static void test_encoder_current_loop(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p = parameters();
    p.motor_rated_current = 5.f;
    p.dclkp = 1.2f;
    p.qclkp = .75f;
    p.dclki = 10.f;
    p.qclki = 20.f;
    p.current_feedforward = CURRENT_FF_FLUX;
    p.motor_ld = p.motor_lq = .001f;
    p.motor_psif = .01f;
    fixture(&m, &h, p);
    m.timing.modulation_limit = .5f;
    m.enc_current.target = 4.f;
    m.enc_current.ramp_step = 4.f * m.timing.dt / .1f;
    h.sample.startup_hold = true;
    run(&m, (tCmdValue){.mode=MOTOR_OPENLOOP});
    assert(!m.ctrl.iref.d && !m.ctrl.id.integral);
    assert(m.ctrl.id.kp == p.dclkp && m.ctrl.iq.kp == p.qclkp);
    assert(m.ctrl.id.ki_dt == p.dclki*m.timing.dt && m.ctrl.iq.ki_dt == p.qclki*m.timing.dt);
    assert(!m.ctrl.ld && !m.ctrl.flux);
    h.sample.startup_hold = false;
    for (int i=0; i<1000; ++i) motor_tick(&m);
    assert(fabsf(m.ctrl.iref.d - 2.f) < .001f && !m.ctrl.iref.q);
    assert(m.ctrl.voltage.d > 2.4f && !m.ctrl.voltage.q);
    for (int i=0; i<1100; ++i) motor_tick(&m);
    assert(m.ctrl.iref.d == 4.f && !m.ctrl.iref.q);
    h.sample.vbus = 12.f;
    motor_tick(&m);
    assert(m.ctrl.saturated);
    assert(fabsf(m.ctrl.voltage.d - gd_voltage_base(12.f)*.5f) < 1e-5f);
    motor_stop(&m);
    assert(!m.ctrl.iref.d && !m.enc_current.target && !m.enc_current.ramp_step);
    run(&m, (tCmdValue){.mode=MOTOR_OPENLOOP, .value.openloop.duty=.1f});
    assert(fabsf(m.ctrl.voltage.d - gd_voltage_base(12.f)*.1f) < 1e-5f);
    motor_stop(&m);
}

static void test_release_restart(void) {
    tMotorCtrl m;
    tMock h;
    tParameter p = parameters();
    fixture(&m, &h, p);
    tCmdValue cmd = {.mode=MOTOR_CURRENT_MODE, .value.current=1.0f};
    run(&m, cmd);
    m.ctrl.iq.integral = 0.4f;
    m.ctrl.voltage_compensation.d = 0.5f;
    m.ctrl.hfi_voltage_d = 0.3f;
    m.ctrl.fw_enable = m.ctrl.saturated = true;
    m.ctrl.vref = m.ctrl.current_fb = 1;
    m.enc_current.target = m.ctrl.iref.d = 1;
    cmd.value.current = -2;
    assert(motor_cmd_set(&m, &cmd) && m.value_pending);
    motor_stop(&m);
    assert(!h.enabled && !h.written.enabled && !m.pwm.enabled && !m.value_pending);
    assert(m.mode == MOTOR_IDLE && !m.enc_current.target && !m.ctrl.iref.d);
    assert(!m.ctrl.current_fb && !m.ctrl.vref && !m.ctrl.saturated && !m.ctrl.fw_enable);
    assert(!m.ctrl.iref.q && !m.ctrl.voltage.q && !m.motion.ref.iq);
    // No idle tick and no new target. Neither the old mailbox nor PI may drive PWM.
    tCmdCfg cfg = cmd_default(MOTOR_CURRENT_MODE, &m.param);
    assert(motor_cmd_cfg(&m, &cfg));
    for (int i=0; i<3; ++i) {
        motor_tick(&m);
        assert(!h.enabled);
    }
    assert(!m.ctrl.iq.integral && !m.ctrl.voltage_compensation.d && !m.ctrl.hfi_voltage_d);
    motor_tick(&m);
    assert(h.enabled && !m.ctrl.iref.q && !m.ctrl.voltage.d && !m.ctrl.voltage.q);
    for (int i=0; i<3; ++i) assert(h.written.duty[i]==0.5f);
    motor_stop(&m);
    assert(motor_cmd_cfg(&m, &cfg) && motor_cmd_set(&m, &cmd));
    motor_stop(&m);
    assert(!m.value_pending && !h.enabled && m.mode==MOTOR_IDLE);
}

static void test_clear_bounds(void) {
    unsigned char data[sizeof(tCtrl) + 8];
    for (size_t offset = 1; offset <= 4; ++offset) {
        for (size_t size = 0; size <= sizeof(tCtrl); ++size) {
            memset(data, 0xa5, sizeof data);
            mc_clear(data + offset, size);
            for (size_t i = 0; i < sizeof data; ++i)
                assert(data[i] == ((i >= offset && i < offset + size) ? 0 : 0xa5));
        }
    }
}

static void test_cancel_during_startup(void) {
    tMotorCtrl m;
    tMock h;
    fixture(&m, &h, parameters());
    for (unsigned ticks = 1; ticks <= 3; ++ticks) {
        tCmdCfg cfg = cmd_default(MOTOR_POSITION_MODE, &m.param);
        assert(motor_cmd_cfg(&m, &cfg));
        for (unsigned i = 0; i < ticks; ++i)
            motor_tick(&m);
        assert(!h.enabled && !m.pwm.enabled);
        if (ticks == 2) {
            assert(m.ctrl.mode == MOTOR_IDLE && m.ctrl.iq.kp == m.param.qclkp);
            assert(!m.ctrl.pos.seeded && !m.ctrl.iq.integral);
        }
        motor_stop(&m);
        run(&m, (tCmdValue){.mode = MOTOR_CURRENT_MODE});
        assert(m.ctrl.mode == MOTOR_CURRENT_MODE && !m.ctrl.cascade_position);
        assert(!m.ctrl.pos.kp && !m.ctrl.iref.q && !m.ctrl.iq.integral);
        motor_stop(&m);
    }
}

// Keep the controller instance across modes. No idle tick before some restarts.
static void test_repeated_release(void) {
    tMotorCtrl m;
    tMock h;
    fixture(&m, &h, parameters());
    const float buses[] = {12.f, 16.f, 24.f, 30.f};
    unsigned count = 0;
    for (unsigned pass = 0; pass < 1000; ++pass)
    for (unsigned bus = 0; bus < 4; ++bus)
    for (unsigned mode = MOTOR_OPENLOOP; mode <= MOTOR_MIT_MODE; ++mode) {
        h.sample.vbus = buses[bus];
        tCmdCfg cfg = cmd_default(mode, &m.param);
        tCmdValue cmd = {.mode=mode};
        float sign = (pass & 1) ? -1.f : 1.f;
        switch (mode) {
        case MOTOR_OPENLOOP: cmd.value.openloop.duty = .05f; break;
        case MOTOR_CURRENT_MODE: cmd.value.current = sign; break;
        case MOTOR_SPEED_MODE: cmd.value.vel = sign * 2.f; break;
        case MOTOR_POSITION_MODE: cmd.value.position.pos = sign * .1f; break;
        case MOTOR_MIT_MODE: cmd.value.mit.tau_ff = sign * .1f; break;
        }
        assert(motor_cmd_cfg(&m, &cfg) && motor_cmd_set(&m, &cmd));
        unsigned ticks = pass % 5 == 0 ? (pass / 5) % 4 : 4 + (pass / 5) % 32;
        for (unsigned k = 0; k < ticks; ++k) motor_tick(&m);
        assert(h.enabled == (ticks >= 4));
        assert(motor_cmd_set(&m, &cmd));
        unsigned enables = h.enables;
        switch (pass % 5) {
        case 0: case 1: motor_stop(&m); break;
        case 2: h.blocked = true; motor_tick(&m); break;
        case 3: h.trip_on_write = true; motor_tick(&m); break;
        case 4: h.interrupt_at_lock = h.lock_calls + 2; motor_tick(&m); break;
        }
        assert(!h.enabled && !h.written.enabled && !m.pwm.enabled);
        assert(!h.depth && !m.value_pending && m.mode == MOTOR_IDLE);
        assert(!m.ctrl.iref.q && !m.ctrl.iref.d && !m.motion.ref.iq);
        assert(!motor_cmd_set(&m, &cmd));
        if (h.blocked) assert(!motor_cmd_cfg(&m, &cfg));
        h.blocked = false;
        if (pass & 1) motor_tick(&m);
        assert(h.enables == enables && !h.enabled && !h.trip_on_write);
        // With fixed zero feedback, a fresh current session must start neutral.
        if (pass % 7 == 0) {
            tCmdCfg neutral = cmd_default(MOTOR_CURRENT_MODE, &m.param);
            assert(motor_cmd_cfg(&m, &neutral));
            for (unsigned k = 0; k < 4; ++k) motor_tick(&m);
            assert(h.enabled && !m.ctrl.iref.q && !m.ctrl.voltage.d && !m.ctrl.voltage.q);
            for (unsigned k = 0; k < 3; ++k) assert(h.written.duty[k] == .5f);
            motor_stop(&m);
        }
        ++count;
    }
    printf("release/restart: %u cycles passed\n", count);
}

int main(int argc, char **argv) {
#if XDR_RS_BENCH
    for (int j=1; j<argc; ++j)
        test_rs_replay(argv[j]);
#else
    (void)argc;
    (void)argv;
#endif
    test_neutral_start();
    test_encoder_sweep_tracking();
    test_encoder_current_loop();
    test_release_restart();
    test_clear_bounds();
    test_cancel_during_startup();
    test_repeated_release();
#if XDR_IQ_STEP
    test_fixed_preloads();
    test_voltage_scan();
    test_iq_step();
#endif
    test_position_enable();
    test_position_profile();
    test_outer_limits();
    test_encoder_timing();
    test_psif_angle();
    test_encoder_velocity_step();
    test_openloop_command_step();
    test_soft_limits();
    test_fault_interlock();
    test_current_transforms();
    test_rotating_filter();
    test_modulation_equivalence();
    test_sensor_coordinates();
    test_idle_config_position();
    test_encoder_long_run();
    test_pid_and_mit();
    test_current_limits_and_weakening();
    test_start_and_multirate();
    test_outer_periods();
    test_openloop_duty_limit();
    test_current_and_torque_command();
    test_speed_enable();
    test_mechanical_sweep();
    test_speed_caps();
    test_velocity_ramp();
    test_ripple();
    test_speed_retarget();
    test_speed_boost();
    test_phase_resistance();
    test_current_duty_compensation();
    test_openloop_speed();
    test_first_closed_loop_angle_and_modes();
    test_stop_interrupt();
    test_config_and_instance_isolation();
#ifndef XDR_SPECTRAL_RL_ONLY
    test_rl_runs_and_stops_in_motor_tick();
#endif
    test_rl_diagnostic_is_read_only();
#if XDR_RS_BENCH
    test_rs_staircase();
#endif
    test_rl_current_sweep();
    test_controller_tune();
    test_precision_rl();
    test_combined_rl_apply();
    test_rl_searches_above_low_impedance_prior();
    test_rl_applies_spectral_results();
    puts("motor regression tests passed");
    return 0;
}
