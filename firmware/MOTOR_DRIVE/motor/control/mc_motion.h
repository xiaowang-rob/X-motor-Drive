#ifndef MC_MOTION_H
#define MC_MOTION_H

#include "command/mc_command.h"
#include "core/mc_config.h"

typedef struct {
    tCmdCfg cfg;
    tRef ref;
    float target_speed, target_pos, position_residual;
    float dt, inv_dt, speed_limit;
    float accel_step, decel_step, speed_residual;
    float phase, phase_step, pwm_dt;
} tMcMotion;

void motion_begin(tMcMotion *motion, const tCmdCfg *cfg, const tParameter *param,
                  const tRotor *rotor, const tMotorTiming *timing);
void motion_accept(tMcMotion *motion, const tCmdValue *cmd, const tParameter *param);
void motion_step(tMcMotion *motion);

static inline const tRef *motion_reference(const tMcMotion *motion) {
    return &motion->ref;
}

float motion_openloop_angle(tMcMotion *motion);

#endif
