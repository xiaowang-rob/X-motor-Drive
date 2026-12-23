#ifndef MC_PSIF_REPLAY_H
#define MC_PSIF_REPLAY_H
#include "tune_common.h"

typedef enum {
    PSIF_REPLAY_WAIT, PSIF_REPLAY_CANDIDATE, PSIF_REPLAY_BAD_INPUT,
    PSIF_REPLAY_UNTRUSTED, PSIF_REPLAY_WINDOW_ORDER, PSIF_REPLAY_SPEED,
    PSIF_REPLAY_FIT, PSIF_REPLAY_INCOMPLETE
} tPsifReplayStatus;

typedef struct {
    tLS1D fit;
    uint32_t last_end_us;
    uint16_t chain;
    int8_t direction;
    uint8_t count;
    tPsifReplayStatus status;
    float psi_wb, intercept_v, mse_v2;
} tPsifReplay;

// Shared fit for validated windows, normalized to the positive direction.
void psif_fit_add(tPsifReplay *ctx, float speed, float voltage);

/* Transport accepts SIMULATED window summaries. No plant or parameter writes. */
void psif_replay_reset(tPsifReplay *ctx, int direction);
void psif_replay_window(tPsifReplay *ctx, uint8_t stage, uint8_t ordinal,
                        uint16_t chain, uint32_t end_us, bool source_valid,
                        float omega_e, float q_voltage_corrected);
void psif_replay_finish(tPsifReplay *ctx);
#endif
