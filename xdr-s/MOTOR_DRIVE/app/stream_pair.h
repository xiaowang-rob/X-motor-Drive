#ifndef XDR_STREAM_PAIR_H
#define XDR_STREAM_PAIR_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

// Current observation fields are u8 or f32. Two timed records fit one FS packet.
#define STREAM_PAIR_HZ 2000U
#define STREAM_RECORD_SIZE (1U + 3U * 4U + 8U)

typedef struct {
    uint32_t last, period;
    uint8_t used;
    bool retry, can_retry;
    uint8_t bytes[2U * STREAM_RECORD_SIZE];
} tStreamPair;

static inline void stream_pair_reset(tStreamPair *pair, uint32_t now, uint32_t clock_hz) {
    pair->last = now;
    pair->period = clock_hz / STREAM_PAIR_HZ;
    pair->retry = pair->can_retry = false;
    pair->used = 0U;
}

// Unsigned DWT arithmetic survives wrap. Drop late slots, never replay old data.
static inline bool stream_pair_due(tStreamPair *pair, uint32_t now, uint32_t *seq) {
    uint32_t elapsed = now - pair->last;
    if (elapsed < pair->period) {
        if (!pair->retry)
            return false;
        pair->retry = false;
        if (elapsed > pair->period / 2U)
            return false;
        pair->can_retry = false;
        --*seq; // Retry the same slot once, after the other foreground tasks.
        return true;
    }
    pair->retry = false;
    pair->can_retry = true;
    uint32_t slots = elapsed / pair->period;
    *seq += slots - 1U;
    pair->last += slots * pair->period;
    // Avoid two near-coincident observations after a long main-loop stall.
    if (now - pair->last > pair->period / 2U)
        pair->last = now;
    return true;
}

static inline uint8_t stream_pair_append(tStreamPair *pair, const uint8_t *record, uint8_t len) {
    if (len > STREAM_RECORD_SIZE || (pair->used && pair->used != len)) {
        pair->used = 0U;
        return 0U;
    }
    memcpy(pair->bytes + pair->used, record, len);
    if (!pair->used) {
        pair->used = len;
        return 0U;
    }
    pair->used = 0U;
    return 2U * len;
}

#endif
