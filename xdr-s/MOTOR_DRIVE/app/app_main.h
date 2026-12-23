#ifndef __APP_MAIN_H
#define __APP_MAIN_H

#include <stdbool.h>
#include "devices.h"
#include "cmd_list.h"
#include "parameter_list.h"
// 固件版本号
#define FW_VERSION_MAJOR 0
#define FW_VERSION_MINOR 3
#define FW_VERSION_PATCH 27

// 支持的硬件
#define HW_BOARD_NAME "XDr-S"
#define HW_VERSION_MAJOR_MIN 0
#define HW_VERSION_MINOR_MIN 0
#define HW_VERSION_PATCH_MIN 0

#define HW_VERSION_MAJOR_MAX 1
#define HW_VERSION_MINOR_MAX 0
#define HW_VERSION_PATCH_MAX 0


bool app_main_init(void);

bool app_store_parameters(bool restore_defaults);
typedef enum {
    APPLY_OK = 0, APPLY_BUSY = 1, APPLY_CURRENT_PI = 2, APPLY_LIMITS = 3,
    APPLY_ENCODER = 4, APPLY_CAN = 5, APPLY_MOTOR = 6,
    APPLY_MIT_KP = 7, APPLY_MIT_KD = 8, APPLY_EMPTY = 9, APPLY_RIPPLE = 10
} eApplyResult;
eApplyResult app_main_config(uint8_t port);


void app_main_start(void);

#endif
