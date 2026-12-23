#ifndef MC_PSIF_LIVE_H
#define MC_PSIF_LIVE_H
#include "mc_psif_sample.h"
#include "parameter_list.h"
#include "mc_psif_replay.h"

// Scale acceleration with pole count, keeping the first ramp under 1 s.
static inline float psif_speed_scale(unsigned poles) {
    return poles >= 14U ? 1.f : (float)poles / 14.f;
}

static inline float psif_stage_target_e(bool sweep, unsigned stage, unsigned poles) {
#ifdef XDR_PSIF_MID_SPEED
    if (!sweep) {
        // Mechanical rad/s, capped per stage to keep electrical headroom.
        static const float shaft[] = {75.f/7, 125.f/7, 25.f, 200.f/7};
        static const float ceiling[] = {150, 250, 285, 315};
        float target = shaft[stage] * poles;
        return target < ceiling[stage] ? target : ceiling[stage];
    }
#else
    (void)sweep;
#endif
    return 75.f * (1U + stage) * (sweep ? 1.f : psif_speed_scale(poles));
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
    float iq_cap;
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

bool psif_motor_valid(const tParameter *p, bool apply);
tPsifLiveConfig psif_live_config(const tParameter *p, uint32_t clock_hz, int direction,
                                 float min_vdc, float max_vdc, float max_current);

// Signed electrical rad/s. The normal speed controller accepts mechanical rad/s.
float psif_target_e(const tPsifLive *c);
// Feed one synchronized sample per 20 ADC completions. Release PWM on exit.
void psif_live_init(tPsifLive *c, const tPsifLiveConfig *cfg);
// Call after PWM release, only for an explicit calibration request.
void psif_live_apply(tPsifLive *c, tParameter *active, tParameter *settings);
void psif_live_abort(tPsifLive *c);
ePsifLiveState psif_live_update(tPsifLive *c, const tPsifSample *s,
                              bool permit, float peak_phase_current);
#endif
