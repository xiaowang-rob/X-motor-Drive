#include "mc_command.h"

tCmdCfg cmd_default(eMotorState mode, const tParameter *p) {
    tCmdCfg cfg = {.mode = mode};
    if (mode == MOTOR_MIT_MODE) {
        cfg.config.mit.kp = p->mit_kp;
        cfg.config.mit.kd = p->mit_kd;
    }
    return cfg;
}

bool cmd_config_valid(const tCmdCfg *cmd, const tParameter *p) {
    if (!mc_mode_is_active(cmd->mode))
        return false;
    if (cmd->mode == MOTOR_OPENLOOP)
        return true;
    if (p->sensorless != SENSORLESS_NONE || p->rotor_enc == ENC_NONE)
        return false;
    if (cmd->mode == MOTOR_MIT_MODE ||
        (cmd->mode == MOTOR_CURRENT_MODE && cmd->config.torque_control))
        return p->motor_ke > 0.0f;
    return true;
}
