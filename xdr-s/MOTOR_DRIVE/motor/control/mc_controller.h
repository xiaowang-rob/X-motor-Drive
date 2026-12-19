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
    float medium_dt; /* 中频环共用步长 dt * medium_div */
    float imax, inv_kt, q_limit, velocity_limit;
    float fw_duty_threshold;
    float vref, qref;
    float current_fb, voltage_use;
    tDq iref, voltage;
    float voltage_limit;
    float ld, lq, flux;
    bool saturated;
    tDq voltage_compensation;
    float hfi_voltage_d;
    float ripple_ff, ripple_weight;
} tCtrl;

void ctrl_configure(tCtrl *c, const tParameter *p, const tMotorTiming *t,
                    const tCmdCfg *cfg);
void ctrl_measure(tCtrl *c, tDq current);
void ctrl_position_step(tCtrl *c, const tRef *ref, const tRotor *rotor);
void ctrl_velocity_step(tCtrl *c, const tRef *ref, const tRotor *rotor);
/* Input limit and dq output in volts. */
tDq ctrl_step(tCtrl *c, const tRef *ref, tDq current, float limit, float omega_e);

#endif
