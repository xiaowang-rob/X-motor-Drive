#ifndef MC_PSIF_LIVE_H
#define MC_PSIF_LIVE_H
#include "mc_psif_sample.h"
#include "mc_psif_replay.h"

typedef enum {
    PSIF_LIVE_RUNNING, PSIF_LIVE_CANDIDATE, PSIF_LIVE_CONFIG,
    PSIF_LIVE_PROTECTION, PSIF_LIVE_FEEDBACK, PSIF_LIVE_TIMEOUT, PSIF_LIVE_FIT,
    PSIF_LIVE_ABORTED
} ePsifLiveState;

typedef struct {
    tPsifSampleConfig measurement;
    uint32_t dwt_hz;
    float current_limit, iq_max, overspeed_e, min_vdc, max_vdc, max_acceleration;
    uint16_t stage_timeout_ms;
    int8_t direction;
} tPsifLiveConfig;

typedef struct {
    tPsifLiveConfig cfg;
    tPsifReplay replay;
    ePsifLiveState state;
    float iq_request, last_speed, acceleration, mean_speed, mean_q, hold_iq, speed_reference;
    uint32_t last_dwt, elapsed_us, stage_us, stable_us, window_us, count, last_frame;
    uint16_t chain;
    uint8_t stage, windows;
    uint32_t release_us;
    bool started_moving;
    bool seeded;
} tPsifLive;

/* Feed synchronized samples at a fixed 1 kHz producer cadence.
 * A caller dispatches iq_request only while RUNNING and releases PWM on exit. */
void psif_live_init(tPsifLive *c, const tPsifLiveConfig *cfg);
void psif_live_abort(tPsifLive *c);
ePsifLiveState psif_live_update(tPsifLive *c, const tPsifSample *s,
                              bool permit, float peak_phase_current);
#endif



