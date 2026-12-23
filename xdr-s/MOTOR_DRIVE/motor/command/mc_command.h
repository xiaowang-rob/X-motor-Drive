#ifndef MC_COMMAND_H
#define MC_COMMAND_H

#include "core/mc_types.h"
#include "parameter_list.h"

typedef struct {
    eMotorState mode;
    union {
        bool openloop_speed_control;
        bool torque_control;
        bool pvt_enable;
        struct { float kp, kd; } mit;
    } config;
    // Optional per-run speed mode caps. Zero inherits the configured limits.
    float speed_current_cap, acceleration_cap;
    float calibration_speed; // Internal sweep ceiling (shaft rad/s), never supplied by a user command.
    bool flux_calibration;
    bool bypass_ripple;
} tCmdCfg;

typedef struct {
    eMotorState mode;
    union {
        struct {
            float value; /* 电角度 rad 或电角速度 rad/s，由配置决定 */
            float duty;  /* Vmax 基准，范围 [0, 1] */
        } openloop;
        float current; /* A 或 N·m，由配置决定 */
        float vel;
        struct { float pos; } position;
        struct { float pos, vel, tau_ff; } mit;
    } value;
} tCmdValue;

tCmdCfg cmd_default(eMotorState mode, const tParameter *param);
bool cmd_value_valid(const tCmdValue *cmd);
bool cmd_config_valid(const tCmdCfg *cmd, const tParameter *param);

#endif
