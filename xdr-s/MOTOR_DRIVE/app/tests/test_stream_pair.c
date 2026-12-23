#include "../stream_pair.h"
#include <assert.h>

static void test_rate_and_cycle_wrap(void) {
    tStreamPair pair;
    uint32_t now = UINT32_MAX - 75000U, seq = 0U, packets = 0U;
    stream_pair_reset(&pair, now, 170000000U);
    assert(pair.period == 85000U);
    for (unsigned i = 1; i <= 10000; ++i) {
        now += 17000U;
        if (!stream_pair_due(&pair, now, &seq))
            continue;
        uint8_t record[STREAM_RECORD_SIZE] = {3U, (uint8_t)seq};
        uint8_t len = stream_pair_append(&pair, record, sizeof(record));
        if (len) {
            assert(len == 42U);
            assert(pair.bytes[1] == (uint8_t)(seq - 1U));
            assert(pair.bytes[1 + sizeof(record)] == (uint8_t)seq);
            ++packets;
        }
        ++seq;
    }
    assert(seq == 2000U && packets == 1000U);
}

static void test_busy_and_resubscribe(void) {
    tStreamPair pair;
    uint32_t seq = 0U;
    stream_pair_reset(&pair, 0U, 1000000U);
    assert(stream_pair_due(&pair, 1500U, &seq) && seq == 2U);
    pair.retry = pair.can_retry;
    ++seq;
    assert(stream_pair_due(&pair, 1510U, &seq) && seq == 2U);
    pair.retry = pair.can_retry;
    ++seq;
    assert(!stream_pair_due(&pair, 1520U, &seq));
    assert(stream_pair_due(&pair, 2000U, &seq) && seq == 3U);
    ++seq;
    assert(!stream_pair_due(&pair, 2001U, &seq));
    const uint8_t old[] = {1U, 2U}, current[] = {1U, 3U};
    assert(!stream_pair_append(&pair, old, sizeof(old)));
    stream_pair_reset(&pair, 2300U, 1000000U);
    assert(!stream_pair_append(&pair, current, sizeof(current)));
    assert(stream_pair_append(&pair, current, sizeof(current)) == 4U);
    assert(pair.bytes[1] == 3U);
}

static void test_retry_deadline_and_sequence_wrap(void) {
    tStreamPair pair;
    uint32_t seq = UINT32_MAX;
    stream_pair_reset(&pair, 0U, 1000000U);
    assert(stream_pair_due(&pair, 500U, &seq));
    pair.retry = pair.can_retry;
    ++seq;
    // Retrying at the half-period boundary preserves even the last sequence.
    assert(stream_pair_due(&pair, 750U, &seq) && seq == UINT32_MAX);
    assert(!pair.can_retry);
    ++seq;
    assert(stream_pair_due(&pair, 1000U, &seq) && seq == 0U);
    pair.retry = pair.can_retry;
    ++seq;
    assert(!stream_pair_due(&pair, 1251U, &seq) && !pair.retry);
    assert(stream_pair_due(&pair, 1500U, &seq) && seq == 1U);
    pair.retry = pair.can_retry;
    ++seq;
    // A new slot supersedes the pending retry. Leave the skipped slot visible.
    assert(stream_pair_due(&pair, 2500U, &seq) && seq == 3U);
    assert(pair.can_retry && !pair.retry);
}

int main(void) {
    test_rate_and_cycle_wrap();
    test_busy_and_resubscribe();
    test_retry_deadline_and_sequence_wrap();
    return 0;
}
