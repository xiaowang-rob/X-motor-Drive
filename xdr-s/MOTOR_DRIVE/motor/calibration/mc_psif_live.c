#include "mc_psif_live.h"

static const float targets[] = {75, 150, 225, 300};

static float clip(float v, float lo, float hi) {
    return fminf(hi, fmaxf(lo, v));
}

static ePsifLiveState stop(tPsifLive *c, ePsifLiveState state) {
    c->iq_request = 0;
    c->state = state;
    return state;
}

void psif_live_init(tPsifLive *c, const tPsifLiveConfig *cfg) {
    *c = (tPsifLive){.cfg = *cfg};
    psif_replay_reset(&c->replay, cfg->direction);
    if (c->replay.status != PSIF_REPLAY_WAIT || cfg->dwt_hz < 1000000U ||
        cfg->dwt_hz % 1000000U || cfg->stage_timeout_ms < 1000U ||
        !tune_positive(cfg->current_limit) || !tune_positive(cfg->iq_max) ||
        cfg->iq_max > cfg->current_limit || !isfinite(cfg->overspeed_e) ||
        cfg->overspeed_e <= 315 || !tune_positive(cfg->min_vdc) ||
        !isfinite(cfg->max_vdc) || cfg->max_vdc <= cfg->min_vdc ||
        !tune_positive(cfg->max_acceleration))
        stop(c, PSIF_LIVE_CONFIG);
}

void psif_live_abort(tPsifLive *c) {
    if (c->state == PSIF_LIVE_RUNNING)
        stop(c, PSIF_LIVE_ABORTED);
}

static void clear_window(tPsifLive *c) {
    c->window_us = c->count = 0;
    c->mean_speed = c->mean_q = 0;
}

ePsifLiveState psif_live_update(tPsifLive *c, const tPsifSample *s,
                              bool permit, float peak_phase_current) {
    if (c->state != PSIF_LIVE_RUNNING)
        return c->state;
    if (!permit || !isfinite(peak_phase_current) || peak_phase_current < 0 ||
        peak_phase_current > c->cfg.current_limit ||
        !isfinite(s->electrical_speed) || fabsf(s->electrical_speed) > c->cfg.overspeed_e ||
        !isfinite(s->vdc) || s->vdc < c->cfg.min_vdc || s->vdc > c->cfg.max_vdc)
        return stop(c, PSIF_LIVE_PROTECTION);

    float q;
    ePsifSampleStatus sample = psif_sample_evaluate(&c->cfg.measurement, s, &q);
    if (sample != PSIF_SAMPLE_VALID && sample != PSIF_SAMPLE_UNSTEADY)
        return stop(c, PSIF_LIVE_FEEDBACK);
    if (!c->seeded) {
        c->seeded = true;
        c->last_dwt = s->current_dwt;
        c->last_frame = s->current_frame;
        c->last_speed = c->cfg.direction * s->electrical_speed;
        return c->state;
    }

    uint32_t dt_us = (s->current_dwt - c->last_dwt) / (c->cfg.dwt_hz / 1000000U);
    if (dt_us < 900U || dt_us > 1100U || s->current_frame == c->last_frame)
        return stop(c, PSIF_LIVE_FEEDBACK);
    c->last_frame = s->current_frame;
    c->last_dwt = s->current_dwt;
    c->elapsed_us += dt_us;
    c->stage_us += dt_us;
    if (c->stage_us >= (uint32_t)c->cfg.stage_timeout_ms * 1000U)
        return stop(c, PSIF_LIVE_TIMEOUT);

    float speed = c->cfg.direction * s->electrical_speed;
    float target = targets[c->stage];
    c->acceleration += .025f * ((speed - c->last_speed)*(1000000.f / (float)dt_us) - c->acceleration);
    c->last_speed = speed;
    /* Speed PI uses electrical rad/s and is limited independently of the
     * motor's rated current. Ramp the reference at each measuring point. */
    const float dt = (float)dt_us * .000001f;
    c->speed_reference = fminf(target, c->speed_reference + 180.f * dt);
    const float error = c->speed_reference - speed;
    const float lower = -fminf(.3f * c->cfg.iq_max, 1.f);
    float previous_command = c->cfg.direction * c->iq_request;
    if (!c->started_moving && speed > 5.f) {
        c->started_moving = true;
        if (previous_command > .25f) {

            c->release_us = 15000U;
            c->hold_iq = 0.f;
        }
    }
    const float down_rate = c->release_us ? 220.f + 950.f*fmaxf(0.f, previous_command - 1.5f) : 80.f;
    float wanted;
    if (c->release_us) {
        wanted = speed + .003f*fmaxf(0.f, c->acceleration) > target
               ? 0.f : fminf(.25f*c->cfg.iq_max,.25f);
        c->release_us -= c->release_us > dt_us ? dt_us : c->release_us;
        if (!c->release_us)
            c->hold_iq = fminf(previous_command, .06f);
    } else {
        const float kp = .003f;
        const float ki = .025f;
        const float up_rate = c->started_moving ? 6.f : .75f;
        const float hi = fminf(c->cfg.iq_max, previous_command + up_rate*dt);
        const float lo = fmaxf(lower, previous_command - down_rate*dt);
        const float travel = kp * error;
        const float trial = clip(c->hold_iq + ki*dt*error, lower, c->cfg.iq_max);
        const float unsaturated = travel + trial;
        if (!((unsaturated > hi && error > 0.f) || (unsaturated < lo && error < 0.f)))
            c->hold_iq = trial;
        else if (unsaturated > hi && error > 0.f)
            c->hold_iq = fmaxf(c->hold_iq, hi - travel);
        wanted = clip(travel + c->hold_iq, lo, hi);
        /* While stationary the proportional term can be smaller than breakaway
         * torque; once the slew limit is free the integral is allowed to build. */
    }
    const float command = clip(previous_command + clip(wanted-previous_command, -down_rate*dt, 6.f*dt),
                               lower, c->cfg.iq_max);
    c->iq_request = c->cfg.direction * command;

    bool steady = sample == PSIF_SAMPLE_VALID && fabsf(speed-target) <= .05f*target &&
                  fabsf(c->acceleration) <= c->cfg.max_acceleration;
    if (!steady) {
        c->stable_us = 0;
        clear_window(c);
        /* The previous completed windows cannot survive a broken chain. */
        if (c->windows)
            return stop(c, PSIF_LIVE_FEEDBACK);
        return c->state;
    }
    if (c->stable_us < 100000U) {
        c->stable_us += dt_us;
        return c->state;
    }
    c->window_us += dt_us;
    c->count++;
    c->mean_speed += (s->electrical_speed-c->mean_speed) / (float)c->count;
    c->mean_q += (q-c->mean_q) / (float)c->count;
    if (c->window_us < 200000U)
        return c->state;

    psif_replay_window(&c->replay, c->stage+1U, ++c->windows, c->chain,
                       c->elapsed_us, true, c->mean_speed, c->mean_q);
    clear_window(c);
    if (c->replay.status == PSIF_REPLAY_CANDIDATE)
        return stop(c, PSIF_LIVE_CANDIDATE);
    if (c->replay.status != PSIF_REPLAY_WAIT)
        return stop(c, PSIF_LIVE_FIT);
    if (c->windows == 3U) {
        c->stage++;
        c->chain++;
        c->windows = 0;
        c->stage_us = c->stable_us = 0;
    }
    return c->state;
}



















