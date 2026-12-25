#include "mc_psif_live.h"

void psif_live_apply(tPsifLive *c, tParameter *active, tParameter *settings) {
    if (c->state != PSIF_LIVE_CANDIDATE || c->cfg.speed_sweep) return;
    const float psi = c->replay.psi_wb;
    // Phase-peak dq convention. The historical motor_ke field stores Kt in N m/A.
    const float kt = 1.5f * c->cfg.pole_pairs * psi;
    if (!tune_positive(psi) || !tune_positive(kt) ||
        c->cfg.pole_pairs != active->motor_polepairs ||
        c->cfg.pole_pairs != settings->motor_polepairs) {
        c->state = PSIF_LIVE_FIT;
        return;
    }
    active->motor_psif = settings->motor_psif = psi;
    active->motor_ke = settings->motor_ke = kt;
    c->state = PSIF_LIVE_APPLIED;
}

bool psif_motor_valid(const tParameter *p, bool apply) {
    return (p->rotor_enc != ENC_NONE || p->sensorless == SENSORLESS_HFISMO) &&
        p->motor_polepairs && tune_positive(p->motor_rated_current) &&
        tune_positive(p->motor_rs) && tune_positive(p->motor_ld) && tune_positive(p->motor_lq) &&
        (apply || p->vlkp > 0 || p->vlki > 0) &&
        tune_positive(p->dclkp) && tune_positive(p->dclki) &&
        tune_positive(p->qclkp) && tune_positive(p->qclki);
}

tPsifLiveConfig psif_live_config(const tParameter *p, uint32_t clock_hz, int direction,
                                 float min_vdc, float max_vdc, float max_current) {
    // Three mechanical turns plus settling margin at the first electrical plateau.
    float window_ms = p->motor_polepairs ?
        20000.f * p->motor_polepairs / psif_stage_target_e(false, 0, p->motor_polepairs) : 0.f;
    return (tPsifLiveConfig) {
        .measurement = {
            .rs=p->motor_rs, .ld=p->motor_ld, .lq=p->motor_lq,
            .max_id=.12f, .max_diq_dt=8.f,
            .max_vdc_age=clock_hz/160U,
            .max_angle_age=clock_hz/500U,
        },
        .dwt_hz=clock_hz, .current_limit=max_current,
        .iq_cap=fminf(2.f, fminf(max_current,p->motor_rated_current)),
        .overspeed_e=375.f, .min_vdc=min_vdc, .max_vdc=max_vdc,
        .pole_pairs=p->motor_polepairs,
        .stage_timeout_ms=window_ms <= 27000.f ? (uint16_t)fmaxf(8000.f,3000.f+window_ms) : 0,
        .direction=(int8_t)direction,
    };
}

#if defined(XDR_PSIF_MID_SPEED)
static volatile tPsifPoint flux_points[12];

// Bench thresholds: residual relative to fitted rise, plus a curvature guard.
bool psif_fit_triplet(tPsifReplay *r, const volatile tPsifPoint points[9]) {
    tLS1D fit = {0};
    const float max_relative_rms = .015f, max_slope_gap = .12f;
    float first_x = 0, prev_x = 0, prev_y = 0, prev_k = 0;
    for (unsigned start = 0; start < 9; start += 3) {
        float x = 0, y = 0;
        for (unsigned i = start; i < start + 3; ++i) {
            float w = points[i].omega, v = points[i].voltage;
            if (!tune_positive(w) || !isfinite(v)) return false;
            ls1d_accum(&fit, w, v);
            x += w;
            y += v;
        }
        if (!start) first_x = x;
        else {
            if (x <= prev_x) return false;
            float k = (y - prev_y) / (x - prev_x);
            if (!tune_positive(k) || (start == 6 &&
                fabsf(k - prev_k) > max_slope_gap * .5f * (k + prev_k))) return false;
            prev_k = k;
        }
        prev_x = x;
        prev_y = y;
    }
    // ls1d_fit requires ten samples. This diagnostic has exactly nine.
    if (!tune_positive(fit.sxx) || !isfinite(fit.syy)) return false;
    float psi = fit.sxy / fit.sxx;
    float b = fit.mean_y - psi * fit.mean_x;
    float mse = (fit.syy - psi * fit.sxy) / fit.n;
    if (!tune_positive(psi) || psi > 1.f || !isfinite(b) ||
        !isfinite(mse) || mse > .0025f) return false;
    // Stage x values are sums of three turns.
    float max_rms = max_relative_rms * psi * (prev_x - first_x) / 3.f;
    if (mse > max_rms * max_rms) return false;
    r->fit = fit;
    r->psi_wb = psi;
    r->intercept_v = b;
    r->mse_v2 = fmaxf(0.f, mse);
    return true;
}
#elif XDR_PSIF_BENCH
// Signed-normalized speed and corrected q voltage for independent fit checks.
static volatile struct { float omega, voltage; } flux_points[12];
#endif

float psif_target_e(const tPsifLive *c) {
    return c->state == PSIF_LIVE_RUNNING ? c->cfg.direction *
        psif_stage_target_e(c->cfg.speed_sweep, c->stage, c->cfg.pole_pairs) : 0.f;
}

static ePsifLiveState stop(tPsifLive *c, ePsifLiveState state) {
    c->state = state;
    return state;
}

void psif_live_init(tPsifLive *c, const tPsifLiveConfig *cfg) {
    *c = (tPsifLive){.cfg = *cfg};
    psif_replay_reset(&c->replay, cfg->direction);
    c->stage_start = c->replay;
    if (c->replay.status != PSIF_REPLAY_WAIT || cfg->dwt_hz < 1000000U ||
        cfg->dwt_hz % 1000000U || cfg->stage_timeout_ms < 1000U ||
        !tune_positive(cfg->current_limit) || !isfinite(cfg->overspeed_e) ||
        cfg->overspeed_e <= 1.05f * psif_stage_target_e(cfg->speed_sweep, 3U, cfg->pole_pairs) || !tune_positive(cfg->min_vdc) ||
        !isfinite(cfg->max_vdc) || cfg->max_vdc <= cfg->min_vdc ||
        !cfg->pole_pairs)
        stop(c, PSIF_LIVE_CONFIG);
}

void psif_live_abort(tPsifLive *c) {
    if (c->state == PSIF_LIVE_RUNNING)
        stop(c, PSIF_LIVE_ABORTED);
}

static void clear_window(tPsifLive *c) {
    c->count = 0;
    c->mean_speed = c->travel = c->seconds = 0.f;
    c->volt_seconds = c->abs_id_seconds = 0.f;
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
    ePsifSampleStatus sample = psif_sample_voltage(&c->cfg.measurement, s, &q);
    if (sample != PSIF_SAMPLE_VALID || !isfinite(s->mechanical_angle))
        return stop(c, PSIF_LIVE_FEEDBACK);
    if (!c->seeded) {
        c->seeded = true;
        c->last_dwt = s->current_dwt;
        c->last_frame = s->current_frame;
        return c->state;
    }

    uint32_t cycles = s->current_dwt - c->last_dwt;
    uint32_t per_us = c->cfg.dwt_hz / 1000000U;
    uint32_t dt_us = (cycles + per_us/2U) / per_us;
    if (dt_us < 900U || dt_us > 1100U || s->current_frame - c->last_frame != 20U)
        return stop(c, PSIF_LIVE_FEEDBACK);
    c->last_frame = s->current_frame;
    c->last_dwt = s->current_dwt;
    c->stage_us += dt_us;
    if (c->stage_us >= (uint32_t)c->cfg.stage_timeout_ms * 1000U)
        return stop(c, PSIF_LIVE_TIMEOUT);

    float speed = c->cfg.direction * s->electrical_speed;
    float target = psif_stage_target_e(c->cfg.speed_sweep, c->stage, c->cfg.pole_pairs);
    if (speed < -50.f)
        return stop(c, PSIF_LIVE_PROTECTION);

    // Diagnostic sweep only. Require tracking over the last two seconds
    // before advancing. No flux fit or parameter changes on this path.
    if (c->cfg.speed_sweep) {
        if (c->stage_us > 2000000U)
            c->mean_speed += (speed - c->mean_speed) / (float)++c->count;
        if (c->stage_us >= 4000000U) {
            if (!c->count || fabsf(c->mean_speed - target) > .15f * target)
                return stop(c, PSIF_LIVE_FEEDBACK);
            if (c->stage == 3U)
                return stop(c, PSIF_LIVE_SWEEP_DONE);
            ++c->stage;
            c->stage_us = 0;
            clear_window(c);
        }
        return c->state;
    }

    // Skip acceleration, then split the crossing sample at one full mechanical turn.
    float delta = s->mechanical_angle - c->last_angle;
    const float half = 3.14159265f, turn = 2.f * half;
    if (delta > half) delta -= turn;
    if (delta < -half) delta += turn;
    delta *= c->cfg.direction;
    const float q0 = c->last_q, i0 = c->last_iq, d0 = c->last_abs_id;
    c->last_angle = s->mechanical_angle;
    c->last_q = q;
    c->last_iq = s->iq;
    c->last_abs_id = fabsf(s->id);
    if (c->stage_us < 1500000U) {
        c->iq_start = s->iq;
        return c->state;
    }
    const float dt = (float)cycles / c->cfg.dwt_hz;
    if (fabsf(delta) * c->cfg.pole_pairs > 2.f * c->cfg.overspeed_e * dt)
        return stop(c, PSIF_LIVE_FEEDBACK);
    bool crossing = c->travel + delta >= turn && delta > 0.f;
    float fraction = crossing ? fminf(1.f, (turn - c->travel) / delta) : 1.f;
    float q1 = q0 + fraction * (q - q0);
    float d1 = d0 + fraction * (c->last_abs_id - d0);
    c->seconds += dt * fraction;
    c->volt_seconds += .5f * (q0 + q1) * dt * fraction;
    c->abs_id_seconds += .5f * (d0 + d1) * dt * fraction;
    c->travel += delta;
    if (!crossing)
        return c->state;

    float iq_end = i0 + fraction * (s->iq - i0);
    float omega = turn * c->cfg.pole_pairs / c->seconds;
    float voltage = (c->volt_seconds - c->cfg.measurement.lq * (iq_end - c->iq_start))
                    * c->cfg.direction / c->seconds;
    if (fabsf(omega - target) > .05f * target ||
        c->abs_id_seconds > c->cfg.measurement.max_id * c->seconds) {
        c->replay = c->stage_start;
        c->windows = 0;
    } else {
#if XDR_PSIF_BENCH || defined(XDR_PSIF_MID_SPEED)
        flux_points[c->replay.count].omega = omega;
        flux_points[c->replay.count].voltage = voltage;
#endif
#if defined(XDR_PSIF_MID_SPEED)
        unsigned n = ++c->replay.count;
        if (n == 9U || n == 12U) {
            if (psif_fit_triplet(&c->replay, &flux_points[n - 9U]))
                c->replay.status = PSIF_REPLAY_CANDIDATE;
            else if (n == 12U)
                c->replay.status = PSIF_REPLAY_FIT;
        }
#else
        psif_fit_add(&c->replay, omega, voltage);
#endif
        if (c->replay.status == PSIF_REPLAY_CANDIDATE)
            return stop(c, PSIF_LIVE_CANDIDATE);
        if (c->replay.status != PSIF_REPLAY_WAIT)
            return stop(c, PSIF_LIVE_FIT);
        if (++c->windows == 3U) {
            c->stage_start = c->replay;
            ++c->stage;
            c->stage_us = c->windows = 0;
            clear_window(c);
            return c->state;
        }
    }
    c->travel -= turn;
    c->seconds = dt * (1.f - fraction);
    c->volt_seconds = .5f * (q1 + q) * c->seconds;
    c->abs_id_seconds = .5f * (d1 + c->last_abs_id) * c->seconds;
    c->iq_start = iq_end;
    return c->state;
}
