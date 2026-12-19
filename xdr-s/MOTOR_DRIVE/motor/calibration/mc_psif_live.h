#ifndef MC_PSIF_LIVE_H
#define MC_PSIF_LIVE_H
#include "mc_psif_sample.h"
#include "parameter_list.h"
#include "mc_psif_replay.h"

static inline float psif_stage_target_e(bool sweep, unsigned stage) {
#ifdef XDR_PSIF_MID_SPEED
    if (!sweep) {
        static const float targets[] = {150, 250, 285, 315};
        return targets[stage];
    }
#else
    (void)sweep;
#endif
    return 75.f * (1U + stage);
}

typedef enum {
    PSIF_LIVE_RUNNING, PSIF_LIVE_CANDIDATE, PSIF_LIVE_CONFIG,
    PSIF_LIVE_PROTECTION, PSIF_LIVE_FEEDBACK, PSIF_LIVE_TIMEOUT, PSIF_LIVE_FIT,
    PSIF_LIVE_ABORTED, PSIF_LIVE_SWEEP_DONE, PSIF_LIVE_APPLIED
} ePsifLiveState;

typedef struct {
    tPsifSampleConfig measurement;
    uint32_t dwt_hz;
    float current_limit, overspeed_e, min_vdc, max_vdc;
    uint8_t pole_pairs;
    uint16_t stage_timeout_ms;
    int8_t direction;
    bool speed_sweep;
} tPsifLiveConfig;

typedef struct {
    tPsifLiveConfig cfg;
    tPsifReplay replay;
    ePsifLiveState state;
    tPsifReplay stage_start;
    float last_angle, last_q, last_iq, last_abs_id, mean_speed;
    float travel, seconds, volt_seconds, abs_id_seconds, iq_start;
    uint32_t last_dwt, stage_us, count, last_frame;
    uint8_t stage, windows;
    bool seeded;
} tPsifLive;

#if defined(XDR_PSIF_MID_SPEED)
typedef struct { float omega, voltage; } tPsifPoint;
bool psif_fit_triplet(tPsifReplay *r, const volatile tPsifPoint points[9]);
#endif

tPsifLiveConfig psif_live_config(const tParameter *p, uint32_t clock_hz, int direction,
                                 float min_vdc, float max_vdc, float max_current);

// Signed electrical rad/s. The normal speed controller accepts mechanical rad/s.
float psif_target_e(const tPsifLive *c);
// Feed one synchronized sample per 20 ADC completions. Release PWM on exit.
void psif_live_init(tPsifLive *c, const tPsifLiveConfig *cfg);
void psif_live_abort(tPsifLive *c);
ePsifLiveState psif_live_update(tPsifLive *c, const tPsifSample *s,
                              bool permit, float peak_phase_current);
#endif
