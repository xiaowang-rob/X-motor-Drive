#ifndef __APP_MAIN_H
#define __APP_MAIN_H

#include <stdbool.h>
#include "devices.h"
#include "cmd_list.h"
#include "parameter_list.h"
// 固件版本号
#define FW_VERSION_MAJOR 0
#define FW_VERSION_MINOR 3
#define FW_VERSION_PATCH 1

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
bool app_main_config(void);

#if XDR_PSIF_LIVE
typedef struct {
    uint32_t frames, missed, tick;
    uint8_t mode, state, stage, windows, reason;
    float psi, iq_request, speed, peak_current, sample_vdc, id_feedback, iq_feedback, start_angle;
} tAppPsifStatus;
bool app_psif_busy(void);
eCalibrationResult app_psif_begin(bool dry_run, int direction, bool sweep, bool apply);
void app_psif_stop(void);
void app_psif_status(tAppPsifStatus *out);
#endif

void app_main_start(void);

#endif
