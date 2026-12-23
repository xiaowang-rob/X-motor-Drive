#include "sample.h"
#include <assert.h>
#include <stdio.h>

static tCurrentPair armed;
static tFrameStatus status = FRAME_VALID;
static int u, v, w;
static bool rail;

static tFrameStatus arm(void *dev, tCurrentPair next) {
    (void)dev;
    armed = next;
    return FRAME_VALID;
}

static tFrameStatus capture(tSample *s, tCurrentPair next, bool idle) {
    unsigned lo = armed == PAIR_UV ? 2050 - v : 2040 - w;
    unsigned hi = armed == PAIR_VW ? 2010 - v : 2020 - u;
    tCurrentFrame frame = {status, armed, (hi << 16) | (rail ? 4095U : lo)};
    tFrameStatus result = sample_capture(s, frame, idle);
    if (status == FRAME_VALID || status == FRAME_MISSING)
        assert(sample_arm(s, next) == FRAME_VALID);
    return result;
}

int main(void) {
    tSampleOps ops = {.arm = arm};
    tSampleDevHandle handle = {.ops = &ops};
    tSample s = {.handle = &handle, .amps_per_count = 1};
    const tCurrentPair map[] = {PAIR_UW, PAIR_VW, PAIR_UW, PAIR_UW,
                                PAIR_UV, PAIR_UV, PAIR_VW, PAIR_UW};
    for (unsigned i = 0; i < 8; ++i) assert(sample_pair(i) == map[i]);
    for (unsigned i = 0; i < 100; ++i) {
        capture(&s, (tCurrentPair)(((i + 1U) / 33U) % 3U), true);
        if (i < 98) assert(!s.zero_ready);
    }
    assert(s.zero_ready && s.valid);
    assert(s.zero[0] == 2040 && s.zero[1] == 2050 && s.zero[2] == 2020 && s.zero[3] == 2010);
    // A first-frame excursion must remain visible without training the zero.
    assert(capture(&s, PAIR_VW, true) == FRAME_VALID);
    v = 256; w = 256;
    assert(capture(&s, PAIR_VW, true) == FRAME_VALID);
    assert(s.zero[0] == 2040 && s.zero[3] == 2010);
    assert(s.cur[0] == -512 && s.cur[1] == 256 && s.cur[2] == 256);
    for (int i = -100; i <= 100; ++i) {
        u = i; v = 2*i; w = -3*i;
        tCurrentPair previous = armed;
        assert(capture(&s, sample_pair((unsigned)i % 8), false) == FRAME_VALID);
        assert(s.pair == previous && s.cur[0] == u && s.cur[1] == v && s.cur[2] == w);
    }
    uint32_t seq = s.sequence;
    status = FRAME_MISSING;
    assert(capture(&s, PAIR_UV, false) == FRAME_MISSING && s.valid);
    assert(s.sequence == seq && s.cur[0] == u);
    assert(capture(&s, PAIR_UW, false) == FRAME_ERROR && !s.valid);
    status = FRAME_VALID;
    assert(capture(&s, PAIR_UV, false) == FRAME_VALID && !s.misses);
    rail = true;
    assert(capture(&s, PAIR_UV, false) == FRAME_ERROR && !s.valid);
    rail = false;
    assert(s.reason == FRAME_RAIL);
    status = FRAME_LATE;
    assert(capture(&s, PAIR_VW, true) == FRAME_MISSING);
    assert(s.scheduled == armed && s.misses == 1);
    status = FRAME_VALID;
    assert(capture(&s, PAIR_UW, true) == FRAME_VALID && !s.misses);
    status = FRAME_LATE;
    assert(capture(&s, PAIR_VW, true) == FRAME_MISSING);
    assert(capture(&s, PAIR_VW, true) == FRAME_ERROR && s.reason == FRAME_LATE);
    status = FRAME_VALID;
    assert(capture(&s, PAIR_UW, false) == FRAME_VALID);
    status = FRAME_LATE;
    assert(capture(&s, PAIR_UV, false) == FRAME_ERROR && !s.valid);
    status = FRAME_OVR2;
    assert(capture(&s, PAIR_UV, true) == FRAME_ERROR && s.reason == FRAME_OVR2);
    assert(sample_arm(&s, PAIR_UV) == FRAME_VALID);
    assert(sample_capture(&s, (tCurrentFrame){FRAME_VALID, PAIR_UW, 0}, false) == FRAME_ERROR);
    assert(s.reason == FRAME_PAIR);
    status = FRAME_ERROR;
    assert(capture(&s, PAIR_VW, false) == FRAME_ERROR && !s.valid);
    assert(s.errors >= 7);
    // Release, residual current, a noisy idle batch, then slow thermal drift.
    status = FRAME_VALID;
    u = w = 4;
    v = -8;
    assert(capture(&s, PAIR_UW, false) == FRAME_VALID);
    for (unsigned i=0; i<200; ++i) capture(&s, PAIR_UW, true);
    assert(s.zero[0] == 2040 && s.zero[2] == 2020);
    for (unsigned i=0; i<32; ++i) {
        w = i & 1 ? 30 : -30;
        capture(&s, PAIR_UW, true);
    }
    assert(s.noise[0] == 60 && s.zero[0] == 2040);
    w = 4;
    for (unsigned i=0; i<32; ++i) capture(&s, PAIR_UW, true);
    assert(s.zero[0] < 2040 && s.zero[0] > 2036);
    float zero = s.zero[0];
    for (unsigned i=0; i<100; ++i) capture(&s, PAIR_UW, false);
    assert(s.zero[0] == zero);
    tSample bad = {.handle=&handle};
    w = 1000;
    for (unsigned i=0; i<33; ++i) capture(&bad, PAIR_UW, true);
    assert(!bad.zero_ready && bad.reason==FRAME_ZERO && bad.errors==1);
    puts("dual ADC sample regression passed");
}
