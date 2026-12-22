#include "mc_motor.h"
#include "bsp_critical.h"
#include <assert.h>
#include <string.h>

bool mc_rl_tick(tMotorCtrl *motor, const tMcSample *sample);

#if defined(XDR_POSITION_ACCEPTANCE) && XDR_POSITION_ACCEPTANCE == 2
// One direct position capture after reset. iref and iq precede the new qref.
typedef struct {
    float position, reference, integral, derivative_a, qref, iref, iq;
} tPositionTraceRow;
static volatile struct {
    uint32_t count;
    tPositionTraceRow samples[2600];
} position_trace;
#elif (defined(XDR_POSITION_ACCEPTANCE) && XDR_POSITION_ACCEPTANCE == 3) || (defined(XDR_LOCKED_SWEEP) && XDR_LOCKED_SWEEP != 6)
// Last 204.8 ms before release, one sample per current loop after PWM commit.
typedef struct {
#if defined(XDR_LOCKED_SWEEP) && XDR_LOCKED_SWEEP == 5
    float theta_e, id, iq;
    int16_t d_ref, q_ref; // 10 uA/count, limited to 0.24 A in this build
#else
    float position, iref, iq, uq;
#endif
} tCurrentTraceRow;
static volatile struct {
    uint32_t count;
    tCurrentTraceRow samples[4096];
} current_trace;
#endif

static void pwm_off(tMotorCtrl *m) {
    m->port.set_enable(false);
    m->pwm = (tPwm){0};
    m->port.write_pwm(NULL);
}

_Static_assert(MC_SLOT_VELOCITY + 1 == MC_MEDIUM_MIN_DIV, "invalid medium schedule");

// Rotor-side calibration. The ISR owns the trajectory and its deadline,
// independent of USB servicing. All target changes pass through the ramp.
static void sweep_step(tMotorCtrl *m) {
    float v = m->sensor.rotor.vel;
    float time = (m->sweep.elapsed += m->motion.dt);
    // Tracking concerns the trajectory. Reject sustained error, not a single
    // sample of periodic speed ripple. Absolute limits still trip immediately.
    if (time > .4f && fabsf(v - m->motion.ref.vel) > 8.f)
        m->sweep.tracking_time += m->motion.dt;
    else
        m->sweep.tracking_time = 0.f;
    if (!isfinite(v) || v < -2.f || v > m->sweep.peak + 8.f ||
        !isfinite(m->sensor.i_dq.q) || // Overcurrent is handled by the common gate driver.
        m->sweep.tracking_time >= .005f) {
        m->sweep.result = CAL_INVALID_DATA;
        motor_stop(m);
        return;
    }
    if (time >= 4.25f) {
        m->sweep.result = fabsf(v) <= 2.f ? CAL_OK : CAL_INVALID_DATA;
        motor_stop(m);
        return;
    }
    // Separate the identification cycles from the post-tuning tracking test.
    if (m->sweep.low_speed) {
        m->motion.target_speed = time < 1.75f ? 5.f : time < 3.5f ? 10.f : 0.f;
    } else {
        float bottom = m->sweep.peak / 3.f;
        m->motion.target_speed = time < .5f ? bottom : time >= 3.5f ? 0.f :
            (((unsigned)((time - .5f) * 2.f) & 1U) ? bottom : m->sweep.peak);
    }
    motion_step(&m->motion);
}

static void run_motion_slot(tMotorCtrl *m, eMotorState mode) {
    if (mode == MOTOR_SPEED_MODE && m->sweep.active) {
        sweep_step(m);
        return;
    }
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
    if (starting && m->sweep.active) {
        m->motion.speed_limit = m->sweep.peak;
        m->motion.accel_step = m->motion.decel_step = m->sweep.acceleration * m->motion.dt;
    }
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
            if (m->mode == mode) {
                m->mode = m->motion.cfg.mode;
                m->sensor.speed_mode = m->mode == MOTOR_SPEED_MODE || m->ctrl.cascade_position;
            }
            bsp_critical_exit(token);
        }
        break;
    case MC_SLOT_POSITION:
        if (mode == MOTOR_POSITION_MODE || mode == MOTOR_MIT_MODE)
            ctrl_position_step(&m->ctrl, motion_reference(&m->motion), &m->sensor.rotor);
#if defined(XDR_POSITION_ACCEPTANCE) && XDR_POSITION_ACCEPTANCE == 2
        if (mode == MOTOR_POSITION_MODE && !m->ctrl.cascade_position) {
            uint32_t i = position_trace.count;
            if (i < sizeof(position_trace.samples) / sizeof(tPositionTraceRow)) {
                position_trace.samples[i] = (tPositionTraceRow){
                    m->sensor.rotor.pos, m->motion.ref.pos, m->ctrl.pos.integral,
                    m->ctrl.pos.kd_over_dt * m->ctrl.pos.derivative,
                    m->ctrl.qref, m->ctrl.iref.q, m->sensor.i_dq.q
                };
                position_trace.count = i + 1u;
            }
        }
#endif
        break;
    case MC_SLOT_VELOCITY:
        if (mode == MOTOR_SPEED_MODE && m->ripple_enabled &&
            !m->motion.cfg.flux_calibration && !m->motion.cfg.bypass_ripple)
            m->ctrl.ripple_ff = ripple_step(&m->ripple, m->sensor.rotor.theta,
                                            m->motion.ref.vel, m->timing.dt * m->timing.medium_div,
                                            &m->ctrl.ripple_weight);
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

bool motor_set_ripple(tMotorCtrl *m, const tRippleMap *map) {
    if (map)
        for (unsigned i=0; i<RIPPLE_SIZE; ++i)
            if (map->ma[i] < -RIPPLE_MAX_MA || map->ma[i] > RIPPLE_MAX_MA)
                return false;
    uint32_t token = bsp_critical_enter();
    bool idle = m->mode == MOTOR_IDLE && !m->pwm.enabled;
    if (idle) {
        if (map) m->ripple = *map;
        m->ripple_enabled = map != NULL;
        memset(m->ripple_slots, 0, sizeof m->ripple_slots);
    }
    bsp_critical_exit(token);
    return idle;
}

// Serialized USB command handler. Build in foreground, publish only while idle.
bool motor_ripple_request(tMotorCtrl *m, const uint8_t *data, unsigned len) {
    if (len != 21 || data[0] > 3) return false;
    if (data[0] != 1) {
        for (unsigned i=1; i<len; ++i) if (data[i]) return false;
        if (!data[0]) return true;
    }
    if (m->mode != MOTOR_IDLE || m->pwm.enabled) return false;
    static tRippleMap scratch;
    if (data[0] == 1) {
        tRippleTerm terms[4];
        unsigned n=0;
        for (unsigned i=0; i<4; ++i) {
            const uint8_t *slot=data+1+5*i;
            int16_t ma[2];
            memcpy(ma,slot+1,sizeof ma); // STM32 little endian
            if (!slot[0]) {
                if (ma[0] || ma[1]) return false;
                continue;
            }
            if (n!=i || (!ma[0] && !ma[1])) return false;
            terms[n++]=(tRippleTerm){slot[0],ma[0]*.001f,ma[1]*.001f};
        }
        if (!ripple_build(&scratch,terms,n)) return false;
    }
    uint32_t token=bsp_critical_enter();
    bool ok=m->mode==MOTOR_IDLE && !m->pwm.enabled && (data[0]!=2 || m->ripple_slots[0]);
    if (ok) {
        if (data[0]==1) {
            m->ripple=scratch;
            memcpy(m->ripple_slots,data+1,sizeof m->ripple_slots);
        }
        m->ripple_enabled=data[0]==2;
    }
    bsp_critical_exit(token);
    return ok;
}

void motor_apply_idle_config(tMotorCtrl *m, const tParameter *p) {
    assert(m->mode == MOTOR_IDLE && !m->pwm.enabled);
    m->ripple_enabled = false;
    memset(m->ripple_slots,0,sizeof m->ripple_slots);
    m->param = *p;
    reset_algorithms(m);
}

bool motor_config(tMotorCtrl *m, const tParameter *p) {
    if (!mc_config_valid(p, &m->timing))
        return false;

    uint32_t token = bsp_critical_enter();
    bool accepted = m->mode == MOTOR_IDLE;
    if (accepted)
        motor_apply_idle_config(m, p);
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

bool motor_sweep_start(tMotorCtrl *m, float kt, float current, bool low_speed) {
    const tParameter *p = &m->param;
    // External speed commands retain velocity_limit. Calibration uses its own
    // trajectory, with a half-second ramp between the lower and upper speeds.
    float rate = low_speed ? 40.f : 80.f;
    if (p->acceleration_limit > 0) rate = fminf(rate, p->acceleration_limit);
    if (p->deceleration_limit > 0) rate = fminf(rate, p->deceleration_limit);
    if (!(kt > 0.f && isfinite(kt) && kt == p->motor_ke && p->vlkp > 0.f &&
          isfinite(current) && current > 0.f && rate >= 40.f) || p->fw_enable)
        return false;
    tCmdCfg cfg = {.mode = MOTOR_SPEED_MODE, .speed_current_cap = current};
    uint32_t token = bsp_critical_enter();
    bool ok = !m->pwm.enabled && fabsf(m->sensor.rotor.vel) <= 1.f && motor_cmd_cfg(m, &cfg);
    if (ok) {
        m->sweep.elapsed = m->sweep.tracking_time = 0.f;
        m->sweep.low_speed = low_speed;
        m->sweep.acceleration = rate;
        m->sweep.peak = low_speed ? 10.f : .75f * rate;
        m->sweep.result = CAL_ABORTED;
        m->sweep.active = true;
    }
    bsp_critical_exit(token);
    return ok;
}

bool motor_cmd_set(tMotorCtrl *m, const tCmdValue *cmd) {
    if (!cmd_value_valid(cmd))
        return false;
    uint32_t token = bsp_critical_enter();
    eMotorState mode = m->mode == MOTOR_STARTING ? m->pending_config.mode : m->mode;
    bool accepted = m->port.can_enable() && m->rl.state != MOTOR_RL_RUNNING &&
                    !m->sweep.active && mc_mode_is_active(mode) && cmd->mode == mode;
    if (accepted) {
        m->pending_value = *cmd;
        m->value_pending = true;
    }
    bsp_critical_exit(token);
    return accepted;
}

void motor_stop(tMotorCtrl *m) {
    uint32_t token = bsp_critical_enter();
    m->sweep.active = false;
    pwm_off(m);
    m->mode = MOTOR_IDLE;
    m->medium_slot = MC_SLOT_MOTION;
    m->enc_current.target = m->enc_current.reference = 0.0f;
    if (m->rl.state == MOTOR_RL_RUNNING) {
        m->sensor.current_alpha = m->param.cfalpha;
        m->rl.solve_pending = false;
        m->rl.result = CAL_ABORTED;
        m->rl.state = MOTOR_RL_FAILED;
    }
    // Invalidate the mailbox and clear idle telemetry. motion_begin and
    // ctrl_configure rebuild all private state before the next PWM enable.
    m->value_pending = false;
    m->sensor.speed_mode = false;
    m->ctrl.mode = MOTOR_IDLE;
    m->ctrl.ripple_ff = m->ctrl.ripple_weight = 0;
    m->ctrl.fw_enable = m->ctrl.saturated = false;
    m->ctrl.current_fb = m->ctrl.vref = m->ctrl.qref = 0.0f;
    m->ctrl.iref = m->ctrl.voltage = (tDq){0};
    m->motion.ref = (tRef){0};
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
    if ((m->mode == MOTOR_SPEED_MODE && !m->sweep.active && fabsf(m->motion.target_speed) >= p->velocity_limit) ||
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
    tAb voltage;
    tPwmFrame frame;
    tPwm output;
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
            const float scale = fabsf(ua) + fabsf(ub) < 0.19f * m->vbus ? 1.0f :
                m->vbus / fmaxf(m->vbus, 5.0f * hypotf(ua, ub));
            voltage = (tAb){ua * scale, ub * scale};
        } else {
            const float base = sample.voltage_base;
            if (mode != MOTOR_OPENLOOP) {
                ctrl_step(&m->ctrl, motion_reference(&m->motion), m->sensor.i_dq,
                          base * m->timing.modulation_limit, m->sensor.rotor.vel_e);
            } else if (m->enc_current.target > 0.0f) {
                // Feedback uses the preceding angle, output uses the new sweep angle.
                m->enc_current.reference = fminf(m->enc_current.target,
                    m->enc_current.reference + m->enc_current.ramp_step);
                const float bound = 0.14142136f * base;
                m->enc_current.d.minimum = m->enc_current.q.minimum = -bound;
                m->enc_current.d.maximum = m->enc_current.q.maximum = bound;
                m->ctrl.voltage = base > 0.0f ? (tDq){
                    pi_update(&m->enc_current.d, m->enc_current.reference, m->sensor.i_dq.d),
                    pi_update(&m->enc_current.q, 0.0f, m->sensor.i_dq.q)
                } : (tDq){0};
            } else {
                // Preserve the host's open-loop convention: 100% = Vbus/sqrt(3).
                m->ctrl.voltage = (tDq){motion_reference(&m->motion)->openloop_duty * base, 0};
            }
            voltage = mc_inv_park(m->ctrl.voltage, m->sensor.sin, m->sensor.cos);
        }
        output = (tPwm){.voltage = voltage, .vbus = m->vbus, .enabled = true};
        tPwm modulation = output;
        if (m->rl.state == MOTOR_RL_RUNNING && m->rl.diagnostic &&
            m->rl.staircase && m->rl.rs_hold_bus > 0)
            modulation.vbus = m->rl.rs_hold_bus;
        frame = m->port.prepare_pwm(&modulation);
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
        m->pwm = output;
        m->port.write_pwm(&frame);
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

#if (defined(XDR_POSITION_ACCEPTANCE) && XDR_POSITION_ACCEPTANCE == 3) || (defined(XDR_LOCKED_SWEEP) && XDR_LOCKED_SWEEP != 6)
#ifdef XDR_LOCKED_SWEEP
    if (mode == MOTOR_CURRENT_MODE) {
#else
    if (mode == MOTOR_POSITION_MODE && !m->ctrl.cascade_position) {
#endif
        uint32_t i = current_trace.count;
        current_trace.samples[i & 4095u] = (tCurrentTraceRow){
#if defined(XDR_LOCKED_SWEEP) && XDR_LOCKED_SWEEP == 5
            m->sensor.rotor.theta_e, m->sensor.i_dq.d, m->sensor.i_dq.q,
            (int16_t)(m->ctrl.iref.d * 100000.f), (int16_t)(m->ctrl.iref.q * 100000.f)
#else
            m->sensor.rotor.pos, m->ctrl.iref.q, m->sensor.i_dq.q, m->ctrl.voltage.q
#endif
        };
        current_trace.count = i + 1u;
    }
#endif
    if (slot <= MC_SLOT_VELOCITY)
        run_medium_slot(m, slot, mode);
}
