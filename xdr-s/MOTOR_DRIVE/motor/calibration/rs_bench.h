#pragma once

// Single drive, 20 kHz. Both directions use fixed-compare windows.
typedef struct {
    unsigned tick;
    float u, i, i2, first;
} tRsDrive;
volatile tRsTrace rs_trace;
volatile tRsFit rs_fit;
static tRsDrive rs_drive;
#if XDR_RS_BENCH
volatile tRsWindow rs_windows[2];
_Static_assert(sizeof(tRsWindow) == 32012, "SWD window layout");

// Preserve ascending step 6. Reuse the other slot for each subsequent measurement.
static void rs_record(const tMcSample *s) {
    unsigned tick = rs_drive.tick;
    if (tick < 4400 || tick >= 5200) return;
    unsigned step = rs_trace.count + 1, k = tick - 4400;
    volatile tRsWindow *w = &rs_windows[step == 6];
    if (!k) {
        w->count = 0;
        w->step = step;
        w->period = s->pwm_period;
    }
    w->frames[k] = (tRsFrame){
        s->adc_sequence, s->adc_word, {s->current[0], s->current[1], s->current[2]},
        s->vbus, s->angle, s->angle_valid ? s->angle_age_us : UINT32_MAX,
        {s->pwm_compare[0], s->pwm_compare[1], s->pwm_compare[2]},
        s->adc_pair, s->sampled_sector
    };
    w->count = k + 1;
}

#endif

// Foreground only, with excitation paused. Fit both directions with one common intercept.
static bool rs_window(unsigned start, unsigned end, tRsFit *out) {
    float mi[2] = {0}, mu[2] = {0}, xx[2] = {0}, xy[2] = {0};
    float lo = INFINITY, hi = 0;
    unsigned n = end - start;
    for (unsigned k = start; k < end; ++k) {
        float di = 0, du = 0;
        for (unsigned d = 0; d < 2; ++d) {
            unsigned j = d ? 13-k : k;
            tRsPoint p = rs_trace.points[j];
            mi[d] += p.i / n;
            mu[d] += p.u / n;
            if (k > start) {
                tRsPoint prev = rs_trace.points[d ? j+1 : j-1];
                if (!(p.i > prev.i)) return false;
                di += p.i - prev.i;
                du += p.u - prev.u;
            }
        }
        if (k > start) {
            lo = fminf(lo, du/di);
            hi = fmaxf(hi, du/di);
        }
    }
    float x = (mi[0]+mi[1])*0.5f, y = (mu[0]+mu[1])*0.5f;
    float sxx = 0, sxy = 0;
    for (unsigned d = 0; d < 2; ++d) {
        for (unsigned k = start; k < end; ++k) {
            tRsPoint p = rs_trace.points[d ? 13-k : k];
            xx[d] += (p.i-mi[d])*(p.i-mi[d]);
            xy[d] += (p.i-mi[d])*(p.u-mu[d]);
            sxx += (p.i-x)*(p.i-x);
            sxy += (p.i-x)*(p.u-y);
        }
    }
    if (!(sxx > 0 && xx[0] > 0 && xx[1] > 0 && sxy > 0)) return false;
    float r = sxy/sxx, sum = 0;
    for (unsigned k = start; k < end; ++k) {
        for (unsigned d = 0; d < 2; ++d) {
            tRsPoint p = rs_trace.points[d ? 13-k : k];
            float e = (p.u-y) - r*(p.i-x);
            sum += e*e;
        }
    }
    *out = (tRsFit){start+1, end, r, sqrtf(sum/(2*n)),
                   fabsf(xy[0]/xx[0]-xy[1]/xx[1])/r, (hi-lo)/r};
    // Same quality gates as v449_windows.py.
    return out->rms_v <= 0.002f && out->direction <= 0.06f && out->spread <= 0.15f;
}

bool rs_bench_fit(void) {
    rs_fit = (tRsFit){0};
    if (rs_trace.count != 14 || !(rs_trace.limit >= 3 && rs_trace.limit <= 5 &&
        rs_trace.peak > 0 && rs_trace.peak < rs_trace.limit))
        return false;
    for (unsigned k = 0; k < 14; ++k) {
        tRsPoint p = rs_trace.points[k];
        if (!(p.u > 0 && p.u < 0.7f && p.i > 0 && p.i < rs_trace.limit &&
              fabsf(p.i-p.target) <= 0.15f && fabsf(p.drift) <= 0.08f &&
              p.ripple >= 0 && p.ripple <= 0.15f))
            return false;
    }
    for (unsigned n = 7; n >= 4; --n) {
        tRsFit best = {0};
        for (unsigned k = 0; k+n <= 7; ++k) {
            tRsFit candidate;
            if (rs_window(k, k+n, &candidate) && (!best.first || candidate.rms_v < best.rms_v))
                best = candidate;
        }
        if (best.first) {
            rs_fit = best;
            return true;
        }
    }
    return false;
}

static bool rs_tick(float u, float i, float *command, bool low) {
    unsigned n = rs_trace.count;
    if (n >= 14 || !isfinite(u) || !isfinite(i))
        return false;
    unsigned level = n < 7 ? n : 13 - n;
    static const float levels[] = {.1f,.2f,.3f,.4f,.5f,.75f,1.f};
    float target = low ? levels[level] : rs_trace.limit * (0.15f + 0.10f * level);
    tRsDrive *s = &rs_drive;
    // Approach for 200 ms with 3 V/s slew and a 0.65 V ceiling.
    if (++s->tick <= 4000) {
        float step = fminf(0.00015f, fmaxf(-0.00015f, (target-i)*0.001f));
        *command = fminf(0.65f, fmaxf(0, *command + step));
        return true;
    }
    if (s->tick <= 4400)
        return true;
    // After 20 ms settling, average 40 ms and compare the two halves.
    s->u += u;
    s->i += i;
    s->i2 += i*i;
    if (s->tick == 4800)
        s->first = s->i;
    if (s->tick < 5200)
        return true;
    float avg = s->i / 800;
    float drift = (s->i - 2*s->first) / 400;
    float ripple = sqrtf(fmaxf(0, s->i2 / 800 - avg*avg));
    rs_trace.points[n] = (tRsPoint){target, s->u/800, avg, ripple, drift};
    if (!(fabsf(avg-target) <= 0.15f && fabsf(drift) <= 0.08f && ripple <= 0.15f))
        return false;
    *s = (tRsDrive){0};
    rs_trace.count = n+1;
    return n+1 < 14;
}
