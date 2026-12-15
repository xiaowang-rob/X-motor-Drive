// ============================================================
// sample.c — 采样业务对象实现
// ============================================================

#include "sample.h"
#include <math.h>

bool sample_init(tSample *s, const tSampleDevHandle *handle) {
    if (!s || !handle || !handle->ops || !handle->dev)
        return false;
    *s = (tSample){.handle = handle};

    if (!handle->ops->open || !handle->ops->arm || !handle->ops->get_vt)
        return false;
    s->dstate = DEV_OFFLINE;
    // 启动采样前端
    if (!s->handle->ops->open(s->handle->dev))
        return false;

    s->dstate = DEV_ONLINE;
    return true;
}

void sample_update(tSample *s) {
    s->dstate = s->handle->ops->get_vt(s->handle->dev, &s->vbus, &s->temperature)
                    ? DEV_RUNNING : DEV_RUN_ERROR;
}

#define ZERO_SAMPLES 32U

#define ZERO_SETTLE_TICKS 200U  // 10 ms at 20 kHz after release
#define ZERO_NOISE_MAX 32U      // ADC counts, peak-to-peak
#define ZERO_TRACK_MAX 8.0f     // do not learn persistent phase current

static bool track_zero(tSample *s, unsigned i, unsigned raw) {
    if (!s->count[i]) {
        s->low[i] = s->high[i] = raw;
        s->sum[i] = 0;
    }
    if (raw < s->low[i]) s->low[i] = raw;
    if (raw > s->high[i]) s->high[i] = raw;
    s->sum[i] += raw;
    if (++s->count[i] < ZERO_SAMPLES)
        return true;

    s->count[i] = 0;
    s->noise[i] = s->high[i] - s->low[i];
    float mean = (float)s->sum[i] / ZERO_SAMPLES;
    bool stable = s->noise[i] <= ZERO_NOISE_MAX && mean >= 1536 && mean <= 2560;
    if (!(s->zero_mask & (1U << i))) {
        if (!stable) return false;
        s->zero[i] = mean;
        s->zero_mask |= 1U << i;
    } else if (stable && fabsf(mean - s->zero[i]) <= ZERO_TRACK_MAX) {
        s->zero[i] += (mean - s->zero[i]) * 0.0625f;
    }
    return true;
}

tFrameStatus sample_arm(tSample *s, tCurrentPair next) {
    tFrameStatus status = s->handle->ops->arm(s->handle->dev, next);
    if (status == FRAME_VALID)
        s->scheduled = next;
    return status;
}

tFrameStatus sample_capture(tSample *s, tCurrentFrame frame, bool idle) {
    uint32_t word = frame.word;
    tCurrentPair pair = frame.pair;
    tFrameStatus status = frame.status;
    if (!idle && s->was_idle) {
        s->idle_ticks = 0;
        for (unsigned i = 0; i < 4; ++i) s->count[i] = 0;
    }
    bool calibrate = idle && s->was_idle &&
                     (!s->zero_ready || s->idle_ticks >= ZERO_SETTLE_TICKS);
    s->was_idle = idle;
    tCurrentPair expected = s->scheduled;
    if (status != FRAME_VALID) {
        ++s->errors;
        s->reason = status;
        bool transient = status == FRAME_MISSING || (idle && status == FRAME_LATE);
        if (!transient || ++s->misses >= 2U) {
            s->valid = false;
            s->misses = 2U;
            return FRAME_ERROR;
        }
        return FRAME_MISSING;
    }
    s->misses = 0;
    s->reason = FRAME_VALID;
    // Never train offset on a switching transient. Still expose the frame
    // to feedback and protection once calibration has completed.
    calibrate = calibrate && s->sequence && pair == s->pair;
    s->raw = word;
    s->pair = pair;
    if (pair != expected || pair > PAIR_UV) {
        ++s->errors;
        s->reason = FRAME_PAIR;
        s->valid = false;
        return FRAME_ERROR;
    }
    unsigned a = pair == PAIR_UV ? 1U : 0U;
    unsigned b = pair == PAIR_VW ? 3U : 2U;
    unsigned lo = word & 0xffffU, hi = word >> 16;
    if (lo >= 4095U || hi >= 4095U || !lo || !hi) {
        ++s->errors;
        s->reason = FRAME_RAIL;
        s->valid = false;
        return FRAME_ERROR;
    }
    ++s->sequence;
    if (idle && s->idle_ticks < ZERO_SETTLE_TICKS) ++s->idle_ticks;
    if (calibrate) {
        bool ok_a = track_zero(s, a, lo);
        bool ok_b = track_zero(s, b, hi);
        if (!ok_a || !ok_b) {
            ++s->errors;
            s->reason = FRAME_ZERO;
            s->valid = false;
            return FRAME_ERROR;
        }
        s->zero_ready = s->zero_mask == 0x0fU;
    }
    if (!s->zero_ready)
        return FRAME_MISSING;
    unsigned first = pair == PAIR_UV ? 1U : 2U;
    unsigned second = pair == PAIR_VW ? 1U : 0U;
    float x = (s->zero[a] - lo) * s->amps_per_count;
    float y = (s->zero[b] - hi) * s->amps_per_count;
    s->cur[first] = x;
    s->cur[second] = y;
    s->cur[3U - first - second] = -(x + y);
    s->valid = true;
    return FRAME_VALID;
}
