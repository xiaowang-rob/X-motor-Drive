#pragma once
#include "enc_manager.h"
#include "cmd_list.h"

#if XDR_PSIF_LIVE
typedef struct {
    uint32_t frames, missed, tick;
    uint8_t mode, state, stage, windows, reason;
    float psi, iq_request, speed, peak_current, sample_vdc, id_feedback, iq_feedback, start_angle;
} tPsifStatus;
bool psif_busy(void);
eCalibrationResult psif_begin(bool dry_run, int direction, bool sweep, bool apply);
void psif_stop(void);
void psif_status(tPsifStatus *out);
void psif_bind(tEncManager *encoder);
bool psif_read_input(tMcSample *out);
void psif_capture(void);
void psif_process_frame(void);
void psif_tick(void);
#endif
