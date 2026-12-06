#ifndef MC_RL_H
#define MC_RL_H

#include "tune_alg.h"
#include "cmd_list.h"

typedef enum {
    MOTOR_RL_IDLE,
    MOTOR_RL_RUNNING,
    MOTOR_RL_DONE,
    MOTOR_RL_FAILED,
} eMotorRlState;

typedef struct {
    float min_voltage;
    float max_voltage;
    float max_current;
} tMotorRlLimits;

typedef struct {
    volatile eMotorRlState state;
    eCalibrationResult result;
    tMotorRlLimits limits;
    tTune_rl_ctx rl_ctx;
    float rl_vbus;
} tMotorRl;

#endif
