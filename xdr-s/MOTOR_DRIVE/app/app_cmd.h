#ifndef APP_CMD_H
#define APP_CMD_H

#include "comm.h"
#include "enc_manager.h"
#include "obsdata.h"
#include "parameters.h"
#include "gate_drv.h"
#include "mc_motor.h"

typedef struct {
    tComm *comm;
    tEncManager *enc;
    tObsDataService *obs;
    tParamService *param;
    tGateDrv *gate;
    tMotorCtrl *motor;
} tAppCmdServices;

void app_cmd_loop_task(const tAppCmdServices *services);

#endif
