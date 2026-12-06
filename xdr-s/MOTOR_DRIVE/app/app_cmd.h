#ifndef APP_CMD_H
#define APP_CMD_H

#include "comm.h"
#include "enc_manager.h"
#include "obsdata.h"
#include "parameters.h"
#include "protection.h"

typedef struct {
    tComm *comm;
    tEncManager *enc;
    tObsDataService *obs;
    tParamService *param;
    tProtectionManager *protection;
    tMotorCtrl *motor;
    const bool *current_zero_ready;
    const bool *motor_ready;
} tAppCmdServices;

void app_cmd_loop_task(const tAppCmdServices *services);

#endif
