#include "mc_motor.h"
#include "bsp_critical.h"
#include <assert.h>
#include <string.h>

bool mc_rl_tick(tMotorCtrl *motor, const tMcSample *sample);

static void pwm_off(tMotorCtrl *m) {
    m->port.set_enable(false);
    m->pwm.enabled = false;
    for (unsigned i = 0; i < 3; ++i)
        m->pwm.duty[i] = 0.5f;
    m->port.write_pwm(&m->pwm);
}

enum {
    MC_SLOT_MOTION,
    MC_SLOT_MEASURE,
    MC_SLOT_CONFIG,
    MC_SLOT_POSITION,
    MC_SLOT_VELOCITY
};

_Static_assert(MC_SLOT_VELOCITY + 1 == MC_MEDIUM_MIN_DIV, "invalid medium schedule");

static void run_motion_slot(tMotorCtrl *m, eMotorState mode) {
    uint32_t token = bsp_critical_enter();
    if (m->mode != mode) {
        bsp_critical_exit(token);
        return;
    }
    bool starting = mode == MOTOR_STARTING;
    tCmdCfg cfg;
    tCmdValue value;
    if (starting)
        cfg = m->pending_config;
    bool pending = m->value_pending;
    if (pending) {
        value = m->pending_value;
        m->value_pending = false;
    }
    bsp_critical_exit(token);

    if (starting)
        motion_begin(&m->motion, &cfg, &m->param, &m->sensor.rotor, &m->timing);
    if (pending)
        motion_accept(&m->motion, &value, &m->param);
    motion_step(&m->motion);
}

static void run_medium_slot(tMotorCtrl *m, uint16_t slot, eMotorState mode) {
    switch (slot) {
    case MC_SLOT_MOTION:
        run_motion_slot(m, mode);
        break;
    case MC_SLOT_MEASURE:
        ctrl_measure(&m->ctrl, m->sensor.i_dq);
        break;
    case MC_SLOT_CONFIG:
        if (mode == MOTOR_STARTING) {
            ctrl_configure(&m->ctrl, &m->param, &m->timing, &m->motion.cfg);
            uint32_t token = bsp_critical_enter();
            if (m->mode == mode)
                m->mode = m->motion.cfg.mode;
            bsp_critical_exit(token);
        }
        break;
    case MC_SLOT_POSITION:
        ctrl_position_step(&m->ctrl, motion_reference(&m->motion),
                           &m->sensor.rotor);
        break;
    case MC_SLOT_VELOCITY:
        ctrl_velocity_step(&m->ctrl, motion_reference(&m->motion),
                           &m->sensor.rotor);
        break;
    default:
        break;
    }
}

static void reset_algorithms(tMotorCtrl *m) {
    sensor_init(&m->sensor, &m->param, m->timing.dt);
    m->ctrl = (tCtrl){0};
    m->motion = (tMcMotion){0};
    m->value_pending = false;
}

void motor_init(tMotorCtrl *m, const tParameter *p,
                const tMotorTiming *t, const tMotorOps *port) {
    assert(mc_config_valid(p, t));
    memset(m, 0, sizeof(*m));
    m->mode = MOTOR_IDLE;
    m->param = *p;
    m->timing = *t;
    m->port = *port;
    pwm_off(m);
    reset_algorithms(m);
}

bool motor_config(tMotorCtrl *m, const tParameter *p) {
    if (!mc_config_valid(p, &m->timing))
        return false;

    uint32_t token = bsp_critical_enter();
    bool accepted = m->mode == MOTOR_IDLE;
    if (accepted) {
        m->param = *p;
        reset_algorithms(m);
    }
    bsp_critical_exit(token);
    return accepted;
}

bool motor_cmd_cfg(tMotorCtrl *m, const tCmdCfg *cfg) {
    uint32_t token = bsp_critical_enter();
    bool accepted = m->mode == MOTOR_IDLE && cmd_config_valid(cfg, &m->param);
    if (accepted) {
        m->pending_config = *cfg;
        m->value_pending = false;
        m->medium_slot = MC_SLOT_MOTION;
        m->mode = MOTOR_STARTING;
    }
    bsp_critical_exit(token);
    return accepted;
}

bool motor_cmd_set(tMotorCtrl *m, const tCmdValue *cmd) {
    uint32_t token = bsp_critical_enter();
    eMotorState mode = m->mode == MOTOR_STARTING ? m->pending_config.mode : m->mode;
    bool accepted = m->rl.state != MOTOR_RL_RUNNING &&
                    mc_mode_is_active(mode) && cmd->mode == mode;
    if (accepted) {
        m->pending_value = *cmd;
        m->value_pending = true;
    }
    bsp_critical_exit(token);
    return accepted;
}

void motor_stop(tMotorCtrl *m) {
    uint32_t token = bsp_critical_enter();
    m->mode = MOTOR_IDLE;
    m->enc_current.target = 0.0f;
    if (m->rl.state == MOTOR_RL_RUNNING) {
        m->sensor.current_alpha = m->param.cfalpha;
        m->rl.result = CAL_ABORTED;
        m->rl.state = MOTOR_RL_FAILED;
    }
    m->value_pending = false;
    pwm_off(m);
    bsp_critical_exit(token);
}

void motor_zero(tMotorCtrl *m) {
    uint32_t token = bsp_critical_enter();
    if (m->mode == MOTOR_IDLE) {
        sensor_zero(&m->sensor);
    }
    bsp_critical_exit(token);
}

void motor_tick(tMotorCtrl *m) {
    /* 只快照本拍读取的 PWM 状态，避免整体复制 tPwm。 */
    uint32_t token = bsp_critical_enter();
    bool pwm_enabled = m->pwm.enabled;
    float pwm_duty[3] = {
        m->pwm.duty[0],
        m->pwm.duty[1],
        m->pwm.duty[2],
    };
    eMotorState mode = m->mode;
    uint16_t slot = m->medium_slot;
    bsp_critical_exit(token);

    tMcSample sample = {0};
    m->port.read_sample(&sample);
    sensor_angle(&m->sensor, sample.angle);
    m->vbus = sample.vbus;

    bool active = mc_mode_is_active(mode);
    if (active) {
        if (mode == MOTOR_OPENLOOP && m->rl.state == MOTOR_RL_RUNNING) {
            sensor_current(&m->sensor, sample.current);
            if (!mc_rl_tick(m, &sample))
                return;
            sensor_set_electrical_angle(&m->sensor, motion_openloop_angle(&m->motion, m->timing.dt));
        } else {
            float angle = mode == MOTOR_OPENLOOP
                ? motion_openloop_angle(&m->motion, m->timing.dt)
                : m->sensor.rotor.theta_e;
            if (!pwm_enabled)
                sensor_set_electrical_angle(&m->sensor, angle);
            sensor_current(&m->sensor, sample.current);
            if (pwm_enabled)
                sensor_set_electrical_angle(&m->sensor, angle);
        }

        if (m->rl.state == MOTOR_RL_RUNNING && m->rl.diagnostic) {
            float ua, ub;
            xmc_get_voltage(&m->rl.spectral, &ua, &ub);
            ua *= m->rl.diagnostic_gain;
            ub *= m->rl.diagnostic_gain;
            // αβ 指令限幅在 0.2 Vbus 内，保留调制和过流余量。
            float magnitude = hypotf(ua, ub);
            float scale = MATH_SQRT3 /
                fmaxf(m->vbus, 5.0f * magnitude);
            m->ctrl.duty = (tDq){ua * scale, ub * scale};
            mc_pwm_modulate(m->ctrl.duty, 0.0f, 1.0f, pwm_duty);
        } else if (mode == MOTOR_OPENLOOP && m->enc_current.target > 0.0f) {
            // Park uses the preceding applied sweep angle, modulation uses the new one.
            m->enc_current.reference = fminf(m->enc_current.target,
                m->enc_current.reference + m->enc_current.ramp_step);
            const float vmax = m->vbus * MATH_INSQRT3;
            // Per-axis limits keep the combined request within 20% of Vmax.
            const float bound = 0.14142136f * vmax;
            m->enc_current.d.minimum = m->enc_current.q.minimum = -bound;
            m->enc_current.d.maximum = m->enc_current.q.maximum = bound;
            const tDq duty = vmax > 0.0f ? (tDq){
                pi_update(&m->enc_current.d, m->enc_current.reference, m->sensor.i_dq.d) / vmax,
                pi_update(&m->enc_current.q, 0.0f, m->sensor.i_dq.q) / vmax,
            } : (tDq){0};
            m->ctrl.duty = duty;
            mc_pwm_modulate(duty, m->sensor.sin, m->sensor.cos, pwm_duty);
        } else {
            tDq duty = ctrl_step(&m->ctrl, motion_reference(&m->motion), m->sensor.i_dq);
            mc_pwm_modulate(duty, m->sensor.sin, m->sensor.cos, pwm_duty);
        }
    } else {
        sensor_current(&m->sensor, sample.current);
        if (mode == MOTOR_IDLE)
            return;
    }

    /* 模式变化时丢弃当前拍的 PWM 和中频任务。 */
    token = bsp_critical_enter();
    if (m->mode != mode) {
        bsp_critical_exit(token);
        return;
    }
    if (active) {
        bool enable = !pwm_enabled;
        m->pwm.duty[0] = pwm_duty[0];
        m->pwm.duty[1] = pwm_duty[1];
        m->pwm.duty[2] = pwm_duty[2];
        m->pwm.enabled = true;
        m->port.write_pwm(&m->pwm);
        if (enable)
            m->port.set_enable(true);
    }
    m->medium_slot = slot + 1u == m->timing.medium_div ? 0u : slot + 1u;
    bsp_critical_exit(token);

    if (slot <= MC_SLOT_VELOCITY)
        run_medium_slot(m, slot, mode);
}
