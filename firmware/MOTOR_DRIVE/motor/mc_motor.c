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
    float directed = m->sweep.low_direction < 0 ? -v : v;
    float time = (m->sweep.elapsed += m->motion.dt);
    // Tracking concerns the trajectory. Reject sustained error, not a single
    // sample of periodic speed ripple. Absolute limits still trip immediately.
    if (time > .4f && fabsf(v - m->motion.ref.vel) > 8.f)
        m->sweep.tracking_time += m->motion.dt;
    else
        m->sweep.tracking_time = 0.f;
    if (!isfinite(v) || directed < -2.f || directed > m->sweep.peak + 8.f ||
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
    if (m->sweep.low_direction) {
        float speed = m->sweep.hold_speed;
        if (!speed) speed = time < 1.75f ? 5.f : 10.f;
        m->motion.target_speed = time < 3.5f ? m->sweep.low_direction * speed : 0.f;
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

static void run_medium_slot(tMotorCtrl *m, uint16_t slot, eMotorState mode, float temperature) {
    switch (slot) {
    case MC_SLOT_MOTION:
        if (mode == MOTOR_STARTING || mode == MOTOR_SPEED_MODE ||
            mode == MOTOR_POSITION_MODE || m->value_pending)
            run_motion_slot(m, mode);
        break;
    case MC_SLOT_MEASURE:
        // During startup the next slot would discard this measurement before use.
        if (mode == MOTOR_STARTING)
            ctrl_prepare(&m->ctrl, &m->param, &m->timing, &m->motion.cfg);
        else
            ctrl_measure(&m->ctrl, m->sensor.i_dq);
        break;
    case MC_SLOT_CONFIG:
        if (mode == MOTOR_STARTING) {
            ctrl_configure_mode(&m->ctrl, &m->param, &m->motion.cfg);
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
        if (mode == MOTOR_SPEED_MODE && m->anticog.enabled && (!m->sweep.active || m->sweep.crawl==3)) {
            m->ctrl.ripple_ff=motor_anticog_step(m,m->sensor.rotor.theta,m->motion.ref.vel);
        } else if (mode == MOTOR_SPEED_MODE && m->ripple_slots[20] && !m->sweep.crawl) {
            bool use=(m->ripple_enabled || m->sweep.trial_map) &&
                (!m->sweep.active || m->sweep.low_direction) && !m->motion.cfg.calibration_speed &&
                !m->motion.cfg.flux_calibration && !m->motion.cfg.bypass_ripple;
            m->ctrl.ripple_ff=ripple_direction_step(&m->ripple,&m->ripple_high,m->sensor.rotor.theta,
                use ? m->motion.ref.vel : 0.f,m->ctrl.medium_dt,&m->ctrl.ripple_weight);
        } else if (mode == MOTOR_SPEED_MODE &&
            (m->ripple_enabled || (m->sweep.active && (m->sweep.trial_map || m->sweep.crawl))) &&
            (!m->sweep.active || m->sweep.low_direction) &&
            !m->motion.cfg.flux_calibration && !m->motion.cfg.bypass_ripple)
            m->ctrl.ripple_ff = m->sweep.crawl==2 ?
                ripple_dense_step(&m->sweep.crawl_map,&m->sweep.midpoints,m->sensor.rotor.theta,
                                  m->motion.ref.vel,m->timing.dt*m->timing.medium_div,&m->ctrl.ripple_weight) :
                ripple_blend_step(m->sweep.crawl ? &m->sweep.crawl_map : &m->ripple,
                                            !m->sweep.crawl && m->ripple_slots[0] && m->ripple_slots[0] == m->ripple_slots[10]
                                                ? &m->ripple_high : NULL, m->sensor.rotor.theta,
                                            m->motion.ref.vel, m->timing.dt * m->timing.medium_div,
                                            &m->ctrl.ripple_weight);
        if (mode == MOTOR_SPEED_MODE && !m->motion.cfg.flux_calibration &&
            !m->motion.cfg.calibration_speed &&
            (m->sweep.active ? m->sweep.schedule_kp : m->param.vsched_enable)) {
            ctrl_schedule_velocity(&m->ctrl, &m->param, m->motion.ref.vel);
        }
        if (mode == MOTOR_SPEED_MODE || m->ctrl.cascade_position)
            ctrl_velocity_step(&m->ctrl, motion_reference(&m->motion), &m->sensor.rotor);
        if (mode == MOTOR_SPEED_MODE && m->param.boost_enable &&
            !m->motion.cfg.flux_calibration && (!m->sweep.active || m->sweep.low_direction))
            ctrl_boost(&m->ctrl, &m->param, m->sensor.rotor.vel, temperature);
        break;
    default:
        break;
    }
}

static void reset_control(tMotorCtrl *m) {
    m->ctrl = (tCtrl){0};
    m->motion = (tMcMotion){0};
    sl_reset(&m->sl);
    m->value_pending = false;
}

// Restore the parameter map only at startup or during an idle config change.
// USB trial maps never change the stored coefficients or the parameter switch.
static void restore_ripple(tMotorCtrl *m, const tParameter *p) {
    m->anticog.enabled=false;
    m->anticog.count=0;
    m->sweep.map_blocks=0;
    m->ripple_enabled = false;
    memset(m->ripple_slots,0,sizeof m->ripple_slots);
    if (!p->ripple_order1) return;
    const tRippleTerm terms[] = {
        {p->ripple_order1,p->ripple_cos1*.001f,p->ripple_sin1*.001f},
        {p->ripple_order2,p->ripple_cos2*.001f,p->ripple_sin2*.001f}
    };
    if (!ripple_build(&m->ripple,terms,p->ripple_order2 ? 2 : 1)) return;
    m->ripple_slots[0] = p->ripple_order1;
    m->ripple_slots[5] = p->ripple_order2;
    memcpy(m->ripple_slots+1,&p->ripple_cos1,2);
    memcpy(m->ripple_slots+3,&p->ripple_sin1,2);
    memcpy(m->ripple_slots+6,&p->ripple_cos2,2);
    memcpy(m->ripple_slots+8,&p->ripple_sin2,2);
    m->ripple_enabled = p->ripple_enable;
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
    sensor_init(&m->sensor, p, t->dt);
    restore_ripple(m,p);
    reset_control(m);
}

bool motor_set_ripple(tMotorCtrl *m, const tRippleMap *map) {
    if (map)
        for (unsigned i=0; i<RIPPLE_SIZE; ++i)
            if (map->ma[i] < -RIPPLE_MAX_MA || map->ma[i] > RIPPLE_MAX_MA)
                return false;
    uint32_t token = bsp_critical_enter();
    bool idle = m->mode == MOTOR_IDLE && !m->pwm.enabled && !m->anticog.enabled;
    if (idle) {
        if (map) m->ripple = *map;
        m->ripple_enabled = map != NULL;
        memset(m->ripple_slots, 0, sizeof m->ripple_slots);
    }
    bsp_critical_exit(token);
    return idle;
}

static inline bool mc_enc_is_spi(uint8_t enc) {
    return enc == ENC_MT6816 || enc == ENC_MT6835 || enc == ENC_AS5047;
}

// Serialized USB command handler. Build in foreground, publish only while idle.
bool motor_ripple_request(tMotorCtrl *m, const uint8_t *data, unsigned len) {
    bool pair = len==41 && data[0]==11;
    if (!pair && (len != 21 || data[0] > 4)) return false;
    if (pair && (!mc_enc_is_spi(m->param.rotor_enc) || m->param.fw_enable)) return false;
    bool bands = data[0] == 4;
    bool load = pair || bands || data[0] == 1;
    if (!load) {
        for (unsigned i=1; i<len; ++i) if (data[i]) return false;
        if (!data[0]) return true;
    }
    if (m->mode != MOTOR_IDLE || m->pwm.enabled) return false;
    if (m->anticog.enabled || m->param.ripple_enable) return false; // parameter-owned map, read only
    static tRippleMap scratch, high;
    if (load) {
        tRippleTerm terms[8];
        unsigned n=0;
        for (unsigned i=0; i<(pair ? 8U : 4U); ++i) {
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
        if (bands) {
            if (n != 4 || terms[0].order != terms[2].order || terms[1].order != terms[3].order)
                return false;
            for (unsigned i=0; i<4; i+=2)
                if (hypotf(terms[i].cosine, terms[i].sine) +
                    hypotf(terms[i+1].cosine, terms[i+1].sine) > .200001f) return false;
            if (!ripple_build(&high,terms+2,2)) return false;
        }
        if (pair) {
            float cap=fminf(.6f,.12f*m->param.motor_rated_current);
            if (n!=8 || !ripple_build_trial(&scratch,terms,cap) ||
                !ripple_build_trial(&high,terms+4,cap)) return false;
        } else if (!ripple_build(&scratch,terms,bands ? 2 : n)) return false;
    }
    uint32_t token=bsp_critical_enter();
    bool ok=m->mode==MOTOR_IDLE && !m->pwm.enabled && (data[0]!=2 || m->ripple_slots[0]);
    if (ok) {
        if (load) {
            if (bands || pair) m->ripple_high=high;
            m->ripple=scratch;
            memset(m->ripple_slots,0,sizeof m->ripple_slots);
            memcpy(m->ripple_slots,data+1,len-1);
        }
        m->ripple_enabled=data[0]==2;
    }
    bsp_critical_exit(token);
    return ok;
}

void motor_apply_idle_config(tMotorCtrl *m, const tParameter *p) {
    assert(m->mode == MOTOR_IDLE && !m->pwm.enabled);
    restore_ripple(m,p);
    // Gain/limit edits must not change the mechanical coordinate or PLL history.
    const tParameter *old = &m->param;
    if (old->rotor_enc != p->rotor_enc || old->sensorless != p->sensorless) {
        sensor_init(&m->sensor, p, m->timing.dt);
    } else {
        m->sensor.current_alpha = p->cfalpha;
        m->sensor.polepairs = p->motor_polepairs;
        sensor_apply_encoder(&m->sensor, p, old->positive_dir != p->positive_dir);
    }
    m->param = *p;
    reset_control(m);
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
        m->sweep.map_blocks=0;
        m->pending_config = *cfg;
        m->value_pending = false;
        m->medium_slot = MC_SLOT_MOTION;
        m->mode = MOTOR_STARTING;
    }
    bsp_critical_exit(token);
    return accepted;
}

static bool sweep_start(tMotorCtrl *m, float kt, float current, int profile, unsigned crawl) {
    // Signed profiles: 0 identification, +/-1 two speeds, +/-2 hold 5, +/-3 hold 10, +/-4 two speeds with Kp scheduling.
    // +5 and +6 are forward-only baseline and transient RAM map trials.
    // +/-7..10 hold 1..4 rad/s without commanding a faster plateau.
    if (profile < -10 || profile > 10 || profile == -5 || profile == -6) return false;
    int low_direction = (profile > 0) - (profile < 0);
    int kind = profile * low_direction;
    bool low_speed = low_direction != 0;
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
    bool map_ok = kind < 5 || kind > 6 || (!m->ripple_enabled && (kind == 5 || m->ripple_slots[0]));
    bool ok = (m->anticog.enabled==(crawl==3)) && (!crawl || (!m->ripple_enabled && m->mode==MOTOR_IDLE)) && map_ok && !m->pwm.enabled && fabsf(m->sensor.rotor.vel) <= 1.f && motor_cmd_cfg(m, &cfg);
    if (ok) {
        m->sweep.elapsed = m->sweep.tracking_time = 0.f;
        m->sweep.low_direction = low_direction;
        m->sweep.crawl = crawl;
        m->sweep.trial_map = kind == 6;
        m->sweep.schedule_kp = kind == 4 || (low_speed && p->vsched_enable);
        m->sweep.hold_speed = kind >= 7 ? (float)(kind-6) : kind == 2 ? 5.f : kind == 3 ? 10.f : 0.f;
        m->sweep.acceleration = rate;
        m->sweep.peak = m->sweep.hold_speed > 0.f ? m->sweep.hold_speed : low_speed ? 10.f : .75f * rate;
        m->sweep.result = CAL_ABORTED;
        m->sweep.active = true;
    }
    bsp_critical_exit(token);
    return ok;
}

bool motor_sweep_start(tMotorCtrl *m, float kt, float current, int profile) {
    // Explicit verification of the installed speed-mode path.
    if (profile==11 || profile==12)
        return sweep_start(m,kt,current,profile-4,3);
    return sweep_start(m,kt,current,profile,false);
}

// Sequential little-endian blocks. Roll the checksum over the actual stored bytes.
bool motor_map_block(tMotorCtrl *m, const uint8_t *data, unsigned len) {
    _Static_assert(RIPPLE_SIZE==512,"USB trial table size");
    if (m->anticog.enabled || !data || len!=34 || data[0]!=5 || m->mode!=MOTOR_IDLE || m->pwm.enabled ||
        m->sweep.active || m->ripple_enabled || !mc_enc_is_spi(m->param.rotor_enc)) return false;
    unsigned block=data[1];
    if (!block) {
        m->sweep.map_hash=2166136261u;
        m->sweep.map_blocks=0;
    }
    if (block>=32 || block!=m->sweep.map_blocks) {
        m->sweep.map_blocks=0;
        return false;
    }
    int16_t *dst=m->sweep.crawl_map.ma+16*block;
    memcpy(dst,data+2,32);
    for (unsigned i=0;i<16;++i) {
        if (dst[i]<-600 || dst[i]>600) {
            m->sweep.map_blocks=0;
            return false;
        }
    }
    const uint8_t *bytes=(const uint8_t *)dst;
    for (unsigned i=0;i<32;++i)
        m->sweep.map_hash=(m->sweep.map_hash^bytes[i])*16777619u;
    if (block==31) ripple_midpoints(&m->sweep.midpoints,&m->sweep.crawl_map);
    ++m->sweep.map_blocks;
    return true;
}

// USB staging is serialized with configuration and ordinary commands.
// Only publish a complete, checked pair. Reapplying parameters invalidates it.
bool motor_anticog_request(tMotorCtrl *m,const uint8_t *data,unsigned len) {
    if (!data || !len) return false;
    unsigned action=data[0];
    if (action==10) return len==1;
    if (m->mode!=MOTOR_IDLE || m->pwm.enabled || m->sweep.active) return false;
    if (action==9 && len==1) {
        m->anticog.enabled=false;
        m->anticog.count=m->sweep.map_blocks=0;
        return true;
    }
    if (m->anticog.enabled || m->ripple_enabled || m->param.fw_enable ||
        !mc_enc_is_spi(m->param.rotor_enc) || m->param.ripple_enable) return false;
    if (action==8) {
        if (len!=9 || m->anticog.count!=2 || m->sweep.map_blocks ||
            memcmp(data+1,m->anticog.hash,8)) return false;
        m->anticog.enabled=true;
        return true;
    }
    if ((action!=6 && action!=7) || len!=5 || m->sweep.map_blocks!=32) return false;
    unsigned i=action-6;
    m->sweep.map_blocks=0;
    if (!i) m->anticog.count=0;
    if (i!=m->anticog.count || memcmp(data+1,&m->sweep.map_hash,4)) return false;
    int sum=0, peak=0;
    for (unsigned j=0;j<RIPPLE_SIZE;++j) {
        int v=m->sweep.crawl_map.ma[j], mid=m->sweep.midpoints.ma[j];
        sum+=v;
        if (v<0) v=-v;
        if (mid<0) mid=-mid;
        if (v>peak) peak=v;
        if (mid>peak) peak=mid;
    }
    if (!peak || sum < -256 || sum > 256 || peak>120.f*m->param.motor_rated_current) return false;
    m->anticog.table[i]=m->sweep.crawl_map;
    m->anticog.mid[i]=m->sweep.midpoints;
    m->anticog.hash[i]=m->sweep.map_hash;
    ++m->anticog.count;
    return true;
}

float motor_anticog_step(tMotorCtrl *m,float theta,float ref) {
    float *weight=&m->ctrl.ripple_weight;
    if (!m->anticog.enabled || m->motion.cfg.calibration_speed || m->motion.cfg.flux_calibration ||
        m->motion.cfg.bypass_ripple || m->param.fw_enable || !(ref>0 && isfinite(ref))) {
        *weight=0;
        return 0;
    }
    float dt=m->timing.dt*m->timing.medium_div;
    // Fade only an already active map outside its validated window.
    // Interpolate at the nearest endpoint and reach zero before reversal.
    float drive = ref>=1 && ref<=2 ? ref : 0.f;
    *weight=fminf(*weight,fminf(ref,3.f-ref));
    float other=*weight;
    float a=ripple_dense_step(&m->anticog.table[0],&m->anticog.mid[0],theta,drive,dt,weight);
    float b=ripple_dense_step(&m->anticog.table[1],&m->anticog.mid[1],theta,drive,dt,&other);
    float cap=fminf(.6f,.12f*m->ctrl.imax);
    return MATH_CLAMP(a+MATH_CLAMP(ref-1.f,0.f,1.f)*(b-a),-cap,cap);
}

// USB-only hold test. Never replace the calibrated map or stack two feedforwards.
bool motor_crawl_start(tMotorCtrl *m, float kt, float current, int speed, const uint8_t *slots, unsigned len) {
    unsigned blocks=m->sweep.map_blocks;
    m->sweep.map_blocks=0;
    if (m->anticog.enabled || !slots || (len!=20 && len!=4) || !speed || speed < -5 || speed>5 || m->mode!=MOTOR_IDLE || m->pwm.enabled ||
        m->sweep.active || m->ripple_enabled || !mc_enc_is_spi(m->param.rotor_enc) ||
        !(current>0 && current<=m->param.motor_rated_current && current<=m->param.motor_max_current))
        return false;
    if (len==4) {
        uint32_t hash;
        memcpy(&hash,slots,4);
        if (speed<1 || blocks!=32 || hash!=m->sweep.map_hash || speed>2) return false;
        int sum=0, peak=0;
        for (unsigned i=0; i<RIPPLE_SIZE; ++i) {
            int v=m->sweep.crawl_map.ma[i];
            int mid=m->sweep.midpoints.ma[i];
            mid=mid<0 ? -mid : mid;
            if (mid>peak) peak=mid;
            sum+=v;
            int mag=v<0 ? -v : v;
            if (mag>peak) peak=mag;
        }
        if (sum < -256 || sum > 256 || peak==0 || peak>120.f*current) return false;
        return sweep_start(m,kt,current,6+(int)speed,2);
    }
    tRippleTerm terms[4];
    for (unsigned i=0; i<4; ++i) {
        int16_t ma[2];
        memcpy(ma,slots+5*i+1,sizeof ma);
        terms[i]=(tRippleTerm){slots[5*i],ma[0]*.001f,ma[1]*.001f};
    }
    if (!ripple_build_trial(&m->sweep.crawl_map,terms,fminf(.6f,.12f*current))) return false;
    int magnitude=speed<0 ? -speed : speed;
    int profile=magnitude==5 ? 2 : 6+magnitude;
    return sweep_start(m,kt,current,speed<0 ? -profile : profile,1);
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
    m->sweep.map_blocks=0;
    m->sweep.active = m->sweep.trial_map = false;
    m->sweep.crawl = 0;
    pwm_off(m);
    m->mode = MOTOR_IDLE;
    m->medium_slot = MC_SLOT_MOTION;
    m->enc_current.target = m->enc_current.ramp_step = 0.0f;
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
    m->ctrl.boost_id = 0;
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
        m->anticog.enabled=false;
        m->anticog.count=m->sweep.map_blocks=0;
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
    if ((m->mode == MOTOR_SPEED_MODE && !m->sweep.active && !m->motion.cfg.calibration_speed && fabsf(m->motion.target_speed) >= p->velocity_limit) ||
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

    tMcSample sample;
    mc_clear(&sample, sizeof sample);
    m->port.read_sample(&sample);
    m->vbus = sample.vbus;

    bool active = mc_mode_is_active(mode);
    bool sl_dual = m->param.sensorless == SENSORLESS_HFISMO && m->param.rotor_enc != ENC_NONE && !m->sl.cal_force;
    bool sl_pure = m->param.sensorless == SENSORLESS_HFISMO && (m->param.rotor_enc == ENC_NONE || m->sl.cal_force);
    bool sl_active = active && !sample.startup_hold &&
        m->param.sensorless == SENSORLESS_HFISMO &&
        (sl_dual ? (mode >= MOTOR_CURRENT_MODE) : (mode == MOTOR_SPEED_MODE || mode == MOTOR_CURRENT_MODE));
    /* Zero-tick dual-mode encoder guard: catch unplug/glitch BEFORE sensor_feedback() can corrupt theta_e. */
    if (sl_dual && sl_active && !m->sl.failover && m->sl.stage == 3u && m->sl.fault_code == 0u &&
        (mode == MOTOR_SPEED_MODE || mode == MOTOR_CURRENT_MODE)) {
        bool bad_enc = !sample.angle_valid ||
            (sample.angle_timed && m->param.rotor_enc != ENC_SINCOS && sample.angle_age_us > 2500u) ||
            (m->sensor.seeded && fabsf(MATH_ANGLE_PI(sample.angle - m->sensor.angle_raw)) > 0.15f);
        if (!bad_enc && m->sl.smo_ok) {
            float cand_e = sensor_electrical_angle(&m->sensor, sample.angle,
                                                   sample.angle_timed ? sample.angle_age_us * 1e-6f : 0.0f);
            if (fabsf(sl_wrap_pi(cand_e - m->sl.theta_smo)) > 0.7854f) {
                if (++m->sl.xchk_bad >= 2u) {
                    bad_enc = true;
                    m->sl.obs_fault = 6.0f;
                }
            } else {
                m->sl.xchk_bad = 0u;
            }
        }
        if (bad_enc) {
            m->sl.failover = 1u;
            m->sl.obs_stage = 4.0f;
            m->sl.q_tail = m->sl.q_head;
            if (m->sl.smo_ok) {
                m->sl.theta_hfi = m->sl.theta_blend = m->sl.theta_smo;
                m->sl.omega_hfi = m->sl.omega_blend = m->sl.hfi_int = m->sl.omega_smo;
            } else {
                m->sl.theta_hfi = m->sl.theta_blend = m->sensor.rotor.theta_e;
                m->sl.omega_hfi = m->sl.omega_blend = m->sl.hfi_int = m->sensor.rotor.vel_e;
                m->sl.hfi_on = 1u;
                m->sl.hfi_bad = 0u;
                if (m->sl.tick < 16u)
                    m->sl.tick = 16u;
            }
        }
    }
    if (!m->sl.failover)
        sensor_feedback(&m->sensor, &sample);
    bool sl_use_primary = sl_pure || m->sl.failover != 0u;
    bool sl_hold_zero = false;
    tAb sl_inj = {0.0f, 0.0f};
    if (sl_active) {
        if (sl_dual && !m->sl.failover && m->param.rotor_enc != ENC_ABI && m->sl.stage == 0u) {
            m->sl.stage = 3u;
            m->sl.hfi_on = 1u;
            m->sl.theta_hfi = m->sl.theta_blend = m->sensor.rotor.theta_e;
            m->sl.omega_hfi = m->sl.omega_blend = m->sensor.rotor.vel_e;
            m->sl.hfi_int = m->sensor.rotor.vel_e;
            m->sl.obs_stage = 3.0f;
        }
        float sl_th = 0.0f, sl_we = 0.0f;
        sl_inj = sl_pre(&m->sl, &m->param, m->vbus, &sl_hold_zero, &sl_th, &sl_we);
        if (sl_dual && !m->sl.failover) {
            /* Encoder is primary; hold zero only during ABI cold-start absolute seeding. */
            if (m->param.rotor_enc == ENC_ABI && !m->sl.abi_seeded) {
                if (!sl_hold_zero) {
                    m->sensor.commutation_offset = sl_wrap_pi(sl_th - m->sensor.rotor.theta_e + m->sensor.commutation_offset);
                    m->sensor.rotor.theta_e = sl_th;
                    m->sl.abi_seeded = 1u;
                }
            } else {
                sl_hold_zero = false;
            }
        } else if (sl_use_primary && !sl_hold_zero) {
            m->sensor.rotor.theta_e = sl_th;
            m->sensor.rotor.vel_e = sl_we;
            m->sensor.rotor.vel = sl_we / (float)m->param.motor_polepairs;
        }
    } else if (!active && m->sl.stage != 0u) {
        sl_reset(&m->sl);
    }
    if (active && sample.startup_hold) {
        // The gate already checked the live samples. Do not seed filters,
        // integrate PI, or advance motion/calibration during neutral PWM.
        m->sensor.current_seeded = false;
        if (m->rl.state == MOTOR_RL_RUNNING && !mc_rl_tick(m, &sample))
            return;
        output = (tPwm){.vbus = m->vbus, .enabled = true};
        frame = m->port.prepare_pwm(&output);
    } else if (active) {
        if (mode == MOTOR_OPENLOOP && m->rl.state == MOTOR_RL_RUNNING) {
            sensor_current(&m->sensor, sample.current);
            if (!mc_rl_tick(m, &sample))
                return;
            sensor_set_electrical_angle(&m->sensor, motion_openloop_angle(&m->motion));
        } else {
            float angle = mode == MOTOR_OPENLOOP
                ? motion_openloop_angle(&m->motion)
                : m->sensor.rotor.theta_e;
            if (!pwm_enabled || !m->sensor.current_seeded) {
                m->sensor.current_seeded = false;
                sensor_set_electrical_angle(&m->sensor, angle);
                sensor_current(&m->sensor, sample.current);
            } else {
                // Use the previous PWM frame's angle for the measured current.
                sensor_current(&m->sensor, sample.current);
                sensor_set_electrical_angle(&m->sensor, angle);
            }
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
            if (mode != MOTOR_OPENLOOP || m->enc_current.target > 0.0f) {
                float omega = m->sensor.rotor.vel_e;
                if (mode == MOTOR_OPENLOOP) {
                    m->ctrl.iref.d = fminf(m->enc_current.target,
                                            m->ctrl.iref.d + m->enc_current.ramp_step);
                    m->ctrl.qref = 0.0f;
                    omega = 0.0f;
                }
                if (m->ctrl.phase_r_active)
                    ctrl_phase_voltage(&m->ctrl, m->sensor.is, m->sensor.sin, m->sensor.cos);
                ctrl_step(&m->ctrl, motion_reference(&m->motion), m->sensor.i_dq,
                          base * m->timing.modulation_limit, omega);
            } else {
                // Preserve the host's open-loop convention: 100% = Vbus/sqrt(3).
                m->ctrl.voltage = (tDq){motion_reference(&m->motion)->openloop_duty * base, 0};
            }
            voltage = mc_inv_park(m->ctrl.voltage, m->sensor.sin, m->sensor.cos);
            if (sl_active) {
                if (sl_hold_zero) {
                    voltage = (tAb){0.0f, 0.0f};
                    m->ctrl.id.integral = 0.0f;
                    m->ctrl.iq.integral = 0.0f;
                    m->ctrl.vel.integral = 0.0f;
                }
                m->sl.last_vfund = voltage;
                /* In dual mode with healthy encoder, keep silent (no HFI injection); inject only on failover or ABI boot. */
                if (!sl_dual || m->sl.failover || (m->param.rotor_enc == ENC_ABI && !m->sl.abi_seeded)) {
                    voltage.alpha += sl_inj.alpha;
                    voltage.beta += sl_inj.beta;
                }
            }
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
        if (sample.startup_hold) {
            bsp_critical_exit(token);
            return;
        }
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
        run_medium_slot(m, slot, mode, sample.driver_temp);
    if (sl_active) {
        if (m->sensor.flux_calibration && sl_pure)
            m->sl.cal_force = 1u;
        float ia = sample.current[0];
        float ib = (sample.current[0] + 2.0f * sample.current[1]) * 0.577350269f;
        if (sl_dual && !m->sl.failover && m->param.rotor_enc != ENC_ABI) {
            uint8_t h = m->sl.q_head;
            uint8_t next = (uint8_t)((h + 1u) & 15u);
            if (next != m->sl.q_tail) {
                m->sl.q[h].ia = ia;
                m->sl.q[h].ib = ib;
                m->sl.q[h].va = m->sl.last_vfund.alpha;
                m->sl.q[h].vb = m->sl.last_vfund.beta;
                m->sl.q[h].enc_th = m->sensor.rotor.theta_e;
                m->sl.q_head = next;
            }
        } else {
            if (sl_post(&m->sl, &m->param, ia, ib)) {
                if (sl_use_primary)
                    motor_stop(m);
            }
            if (m->sl.failover)
                m->sl.obs_stage = 4.0f;
        }
    }
}
