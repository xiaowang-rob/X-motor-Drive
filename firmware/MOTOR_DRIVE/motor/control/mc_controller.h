#ifndef MC_CONTROLLER_H
#define MC_CONTROLLER_H

#include "common/pid.h"
#include "common/mit.h"
#include "command/mc_command.h"
#include "core/mc_config.h"

typedef struct {
    tPID pos;
    tPI vel, id, iq, fw;
    tMIT mit;
    eMotorState mode;
    bool cascade_position, fw_enable;
    uint8_t pvc_remaining;
    struct {
        bool active;
        int8_t side;
        uint8_t crossings, reductions;
        float elapsed;
    } flux_speed;
    float medium_dt; /* 中频环共用步长 dt * medium_div */
    float imax, inv_kt, q_limit, velocity_limit;
    float fw_duty_threshold, boost_id;
    float vref, qref;
    float current_fb, voltage_use;
    tDq iref, voltage;
    float voltage_limit;
    float ld, lq, flux;
    bool saturated;
    tDq voltage_compensation;
    float phase_dr[3];
    bool phase_r_active;
    tDq phase_voltage;
    float hfi_voltage_d;
    float ripple_ff, ripple_weight;
    float cruise_ki_dt;
} tCtrl;

// Startup splits these steps across two slots with PWM off. Use the same cfg for both.
void ctrl_prepare(tCtrl *c, const tParameter *p, const tMotorTiming *t, const tCmdCfg *cfg);
void ctrl_configure_mode(tCtrl *c, const tParameter *p, const tCmdCfg *cfg);
static inline void ctrl_configure(tCtrl *c, const tParameter *p, const tMotorTiming *t,
                                  const tCmdCfg *cfg) {
    ctrl_prepare(c, p, t, cfg);
    ctrl_configure_mode(c, p, cfg);
}
void ctrl_boost(tCtrl *c, const tParameter *p, float speed, float temperature);
void ctrl_measure(tCtrl *c, tDq current);
void ctrl_position_step(tCtrl *c, const tRef *ref, const tRotor *rotor);
void ctrl_schedule_velocity(tCtrl *c, const tParameter *p, float reference);
void ctrl_velocity_step(tCtrl *c, const tRef *ref, const tRotor *rotor);
/* Input limit and dq output in volts. */
void ctrl_phase_voltage(tCtrl *c, const float current[3], float sn, float cs);
tDq ctrl_step(tCtrl *c, const tRef *ref, tDq current, float limit, float omega_e);

#endif
