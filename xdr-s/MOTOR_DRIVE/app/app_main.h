#ifndef __APP_MAIN_H
#define __APP_MAIN_H

#include <stdbool.h>
#include "devices.h"
#include "cmd_list.h"
// 固件版本号
#define FW_VERSION_MAJOR 0
#define FW_VERSION_MINOR 1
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

bool app_main_config(void);

eCalibrationResult app_observer_cal_start(float current, float velocity);
void app_enc_cal_abort(eCalibrationResult result);
bool app_enc_cal_finished(eCalibrationResult *result);
bool app_enc_cal_apply(void);

#if XDR_PSIF_BENCH
typedef struct {
    uint32_t frames, missed, tick;
    uint8_t mode, state, stage, windows, reason;
    float psi, iq_request, speed, peak_current, sample_vdc, id_feedback, iq_feedback, start_angle;
} tAppPsifStatus;
bool app_psif_busy(void);
eCalibrationResult app_psif_begin(bool dry_run, int direction);
void app_psif_stop(void);
void app_psif_status(tAppPsifStatus *out);
#endif

void app_main_start(void);

#endif
