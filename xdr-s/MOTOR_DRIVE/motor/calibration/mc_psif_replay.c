#include "mc_psif_replay.h"

void psif_replay_reset(tPsifReplay *ctx, int direction) {
    *ctx = (tPsifReplay){0};
    if (direction != 1 && direction != -1) {
        ctx->status = PSIF_REPLAY_BAD_INPUT;
        return;
    }
    ctx->direction = (int8_t)direction;
}

void psif_replay_window(tPsifReplay *ctx, uint8_t stage, uint8_t ordinal,
                        uint16_t chain, uint32_t end_us, bool source_valid,
                        float omega_e, float q_voltage_corrected) {
    static const float targets[] = {75.0f, 150.0f, 225.0f, 300.0f};
    if (ctx->status != PSIF_REPLAY_WAIT)
        return;
    if (!ctx->direction || !isfinite(omega_e) || !isfinite(q_voltage_corrected)) {
        ctx->status = PSIF_REPLAY_BAD_INPUT;
        return;
    }
    if (!source_valid) {
        ctx->status = PSIF_REPLAY_UNTRUSTED;
        return;
    }
    uint8_t expected_stage = ctx->count / 3U;
    uint8_t expected_ordinal = 1U + ctx->count % 3U;
    uint32_t elapsed = end_us - ctx->last_end_us;
    if (stage != expected_stage + 1U || ordinal != expected_ordinal ||
        (ctx->count && (end_us <= ctx->last_end_us || elapsed < 199000U)) ||
        (ordinal != 1U && (chain != ctx->chain || elapsed > 202000U))) {
        ctx->status = PSIF_REPLAY_WINDOW_ORDER;
        return;
    }

    float speed = ctx->direction * omega_e;
    float target = targets[expected_stage];
    if (fabsf(speed - target) > .05f * target) {
        ctx->status = PSIF_REPLAY_SPEED;
        return;
    }
    ctx->last_end_us = end_us;
    ctx->chain = chain;
    psif_fit_add(ctx, speed, ctx->direction * q_voltage_corrected);
}

void psif_fit_add(tPsifReplay *ctx, float speed, float voltage) {
    if (ctx->status != PSIF_REPLAY_WAIT)
        return;
    ls1d_accum(&ctx->fit, speed, voltage);
    if (++ctx->count == 12U) {
        float psi, b, mse;
        if (!ls1d_fit(&ctx->fit, &psi, &b, &mse) ||
            !tune_positive(psi) || psi > 1.0f || mse > .0025f) {
            ctx->status = PSIF_REPLAY_FIT;
            return;
        }
        ctx->psi_wb = psi;
        ctx->intercept_v = b;
        ctx->mse_v2 = mse;
        ctx->status = PSIF_REPLAY_CANDIDATE;
    }
}

void psif_replay_finish(tPsifReplay *ctx) {
    if (ctx->status == PSIF_REPLAY_WAIT)
        ctx->status = PSIF_REPLAY_INCOMPLETE;
}
