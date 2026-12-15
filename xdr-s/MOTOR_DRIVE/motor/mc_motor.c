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

_Static_assert(MC_SLOT_VELOCITY + 1 == MC_MEDIUM_MIN_DIV, "invalid medium schedule");

static void run_motion_slot(tMotorCtrl *m, eMotorState mode) {
    // Only the ISR owns the trajectory. No mailbox access between commands.
    if (mode != MOTOR_STARTING && !m->value_pending) {
        motion_step(&m->motion);
        return;
    }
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
        if (mode == MOTOR_STARTING || mode == MOTOR_SPEED_MODE ||
            mode == MOTOR_POSITION_MODE || m->value_pending)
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
        if (mode == MOTOR_POSITION_MODE || mode == MOTOR_MIT_MODE)
            ctrl_position_step(&m->ctrl, motion_reference(&m->motion), &m->sensor.rotor);
        break;
    case MC_SLOT_VELOCITY:
        if (mode == MOTOR_SPEED_MODE || m->ctrl.cascade_position)
            ctrl_velocity_step(&m->ctrl, motion_reference(&m->motion), &m->sensor.rotor);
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
    bool accepted = m->mode == MOTOR_IDLE && m->port.can_enable() && cmd_config_valid(cfg, &m->param);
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
    if (!cmd_value_valid(cmd))
        return false;
    uint32_t token = bsp_critical_enter();
    eMotorState mode = m->mode == MOTOR_STARTING ? m->pending_config.mode : m->mode;
    bool accepted = m->port.can_enable() && m->rl.state != MOTOR_RL_RUNNING &&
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
    m->medium_slot = MC_SLOT_MOTION;
    m->enc_current.target = 0.0f;
    if (m->rl.state == MOTOR_RL_RUNNING) {
        m->sensor.current_alpha = m->param.cfalpha;
        m->rl.solve_pending = false;
        m->rl.result = CAL_ABORTED;
        m->rl.state = MOTOR_RL_FAILED;
    }
    pwm_off(m);
    m->value_pending = false;
    m->pending_config = (tCmdCfg){0};
    m->pending_value = (tCmdValue){0};
    m->ctrl = (tCtrl){0};
    m->motion = (tMcMotion){0};
    m->enc_current.reference = 0.0f;
    m->enc_current.d = m->enc_current.q = (tPI){0};
    bsp_critical_exit(token);
}

void motor_zero(tMotorCtrl *m) {
    uint32_t token = bsp_critical_enter();
    if (m->mode == MOTOR_IDLE) {
        sensor_zero(&m->sensor);
    }
    bsp_critical_exit(token);
}

// Read on demand. These flags describe commanded limits, never faults.
uint8_t motor_limit_flags(const tMotorCtrl *m) {
    if (!m->pwm.enabled || !mc_mode_is_active(m->mode))
        return 0;
    const tParameter *p = &m->param;
    const tRef *ref = &m->motion.ref;
    if (m->mode == MOTOR_OPENLOOP)
        return m->motion.cfg.config.openloop_speed_control &&
               fabsf(ref->vel_e) >= p->velocity_limit * p->motor_polepairs ? LIMIT_SPEED : 0;

    uint8_t flags = 0;
    if (fabsf(m->ctrl.iref.q) >= m->ctrl.q_limit ||
        (m->mode == MOTOR_CURRENT_MODE && fabsf(ref->iq) >= p->motor_rated_current))
        flags |= LIMIT_CURRENT;
    if ((m->mode == MOTOR_SPEED_MODE && fabsf(m->motion.target_speed) >= p->velocity_limit) ||
        (m->mode == MOTOR_POSITION_MODE && (fabsf(ref->vel) >= p->velocity_limit ||
         (m->ctrl.cascade_position && fabsf(m->ctrl.vref) >= p->velocity_limit))) ||
        (m->mode == MOTOR_MIT_MODE && fabsf(ref->vel) >= p->velocity_limit))
        flags |= LIMIT_SPEED;
    float target = m->mode == MOTOR_POSITION_MODE ? m->motion.target_pos : ref->pos;
    if ((m->mode == MOTOR_POSITION_MODE || m->mode == MOTOR_MIT_MODE) &&
        (((p->pos_limit_mode & POS_LIMIT_MIN) && target <= p->pos_min_limit) ||
         ((p->pos_limit_mode & POS_LIMIT_MAX) && target >= p->pos_max_limit)))
        flags |= LIMIT_POSITION;
    return flags;
}

void motor_tick(tMotorCtrl *m) {
    uint32_t token = bsp_critical_enter();
    bool pwm_enabled = m->pwm.enabled;
    float pwm_duty[3]; // every active branch fills all three outputs
    eMotorState mode = m->mode;
    uint16_t slot = m->medium_slot;
    bsp_critical_exit(token);

    tMcSample sample = {0};
    m->port.read_sample(&sample);
    sensor_feedback(&m->sensor, &sample);
    m->vbus = sample.vbus;

    bool active = mc_mode_is_active(mode);
    if (active) {
        if (mode == MOTOR_OPENLOOP && m->rl.state == MOTOR_RL_RUNNING) {
            sensor_current(&m->sensor, sample.current);
            if (!mc_rl_tick(m, &sample))
                return;
            sensor_set_electrical_angle(&m->sensor, motion_openloop_angle(&m->motion));
        } else {
            float angle = mode == MOTOR_OPENLOOP
                ? motion_openloop_angle(&m->motion)
                : m->sensor.rotor.theta_e;
            if (!pwm_enabled) {
                m->sensor.current_seeded = false;
                sensor_set_electrical_angle(&m->sensor, angle);
            }
            sensor_current(&m->sensor, sample.current);
            if (pwm_enabled)
                sensor_set_electrical_angle(&m->sensor, angle);
        }

        if (m->rl.state == MOTOR_RL_RUNNING && m->rl.diagnostic) {
            float ua = 0.0f, ub = 0.0f;
            if (!m->rl.solve_pending)
                xmc_get_voltage(&m->rl.spectral, &ua, &ub);
            ua *= m->rl.diagnostic_gain;
            ub *= m->rl.diagnostic_gain;
            // αβ 指令限幅在 0.2 Vbus 内，保留调制和过流余量。
            // L1 bounds the vector norm. Keep the original limiter at the
            // boundary and for non-finite inputs; avoid hypotf well below it.
            float bus = m->vbus;
            if (!(fabsf(ua) + fabsf(ub) < 0.19f * bus))
                bus = fmaxf(bus, 5.0f * hypotf(ua, ub));
            float scale = MATH_SQRT3 / bus;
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
            const float inv_vmax = vmax > 0.0f ? 1.0f / vmax : 0.0f;
            const tDq duty = vmax > 0.0f ? (tDq){
                pi_update(&m->enc_current.d, m->enc_current.reference, m->sensor.i_dq.d) * inv_vmax,
                pi_update(&m->enc_current.q, 0.0f, m->sensor.i_dq.q) * inv_vmax,
            } : (tDq){0};
            m->ctrl.duty = duty;
            mc_pwm_modulate(duty, m->sensor.sin, m->sensor.cos, pwm_duty);
        } else {
            tDq duty = ctrl_step(&m->ctrl, motion_reference(&m->motion), m->sensor.i_dq,
                                 m->vbus, m->sensor.rotor.vel_e);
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
    if ((active || mode == MOTOR_STARTING) && !m->port.can_enable()) {
        motor_stop(m);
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
        // A missed preload deadline can synchronously trip and release the motor.
        if (!m->pwm.enabled || m->mode != mode) {
            bsp_critical_exit(token);
            return;
        }
        if (enable)
            m->port.set_enable(true);
    }
    m->medium_slot = slot + 1u == m->timing.medium_div ? 0u : slot + 1u;
    bsp_critical_exit(token);

    if (slot <= MC_SLOT_VELOCITY)
        run_medium_slot(m, slot, mode);
}
