#include "fault_log.h"
#include "bsp_critical.h"
#include "bsp_led.h"
#include "led.h"
#include <math.h>
#include <stdint.h>

static tLed led;
static tFaultEvent latest;
static volatile uint32_t published;
static uint32_t sent, sending;

bool fault_log_init(void) {
    return led_init(&led, Get_Gpio_LEDHandle());
}

void fault_log_led(eFault fault, bool enabled) {
    eIndicator_state next = fault != FAULT_NONE ? INDICATOR_STATE_FAULT :
                            enabled ? INDICATOR_STATE_RUNNING0 : INDICATOR_STATE_IDLE;
    led_set_state(&led, next);
    led_task(&led);
}

// Called once per latch under the trip critical section. No I/O in this path.
void fault_log_capture(tFaultEvent event) {
    latest = event;
    ++published;
}

static int milli(float value) {
    return isfinite(value) && fabsf(value) < 10000.0f ? (int)(value * 1000.0f) : INT32_MIN;
}

typedef struct {
    char *dst;
    size_t len;
    size_t cap;
    bool ovf;
} tFmtBuf;

static void fmt_ch(tFmtBuf *b, char c) {
    if (b->len + 1u < b->cap) {
        b->dst[b->len++] = c;
    } else {
        b->ovf = true;
    }
}

static void fmt_str(tFmtBuf *b, const char *s) {
    while (*s)
        fmt_ch(b, *s++);
}

static void fmt_u32(tFmtBuf *b, uint32_t v) {
    char tmp[10];
    size_t n = 0;
    do {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v);
    while (n)
        fmt_ch(b, tmp[--n]);
}

static void fmt_i32(tFmtBuf *b, int32_t v) {
    uint32_t u = (uint32_t)v;
    if (v < 0) {
        fmt_ch(b, '-');
        u = 0u - u;
    }
    fmt_u32(b, u);
}

static void fmt_kv_u32(tFmtBuf *b, const char *k, uint32_t v) {
    fmt_str(b, k);
    fmt_u32(b, v);
}

static void fmt_kv_i32(tFmtBuf *b, const char *k, int32_t v) {
    fmt_str(b, k);
    fmt_i32(b, v);
}

static void fmt_kv_str(tFmtBuf *b, const char *k, const char *v) {
    fmt_str(b, k);
    fmt_str(b, v);
}

static void fmt_kv_hex8(tFmtBuf *b, const char *k, uint32_t v) {
    static const char hex[] = "0123456789ABCDEF";
    fmt_str(b, k);
    for (int shift = 28; shift >= 0; shift -= 4)
        fmt_ch(b, hex[(v >> shift) & 0xFu]);
}

size_t fault_log_text(char *buf, size_t capacity) {
    if (sent == published || !buf || capacity == 0u)
        return 0;
    uint32_t key = bsp_critical_enter();
    tFaultEvent e = latest;
    sending = published;
    bsp_critical_exit(key);

    tFmtBuf b = {buf, 0u, capacity, false};
    fmt_kv_u32(&b, "FAULT=", (uint32_t)e.code);
    fmt_kv_u32(&b, " t_ms=", e.tick);
    fmt_kv_u32(&b, " mode=", (uint32_t)e.mode);

    if (e.code == FAULT_OBS_RUN) {
        if (e.sc_dt_us && e.obs_cause) {
            fmt_kv_str(&b, " cause=", e.obs_cause);
            fmt_kv_u32(&b, " dt_us=", e.sc_dt_us);
            fmt_kv_i32(&b, " d_mrad=", milli(e.sc_delta));
            fmt_kv_u32(&b, " age_us=", e.age_us);
            fmt_kv_u32(&b, " sin=", (uint32_t)e.sin_raw);
            fmt_kv_u32(&b, " cos=", (uint32_t)e.cos_raw);
        } else {
            fmt_kv_str(&b, " cause=", e.obs_cause ? e.obs_cause : "PWM_INVALID");
            fmt_kv_u32(&b, " age_us=", e.age_us);
            fmt_kv_u32(&b, " sin=", (uint32_t)e.sin_raw);
            fmt_kv_u32(&b, " cos=", (uint32_t)e.cos_raw);
            fmt_kv_i32(&b, " Vbus_mV=", milli(e.bus));
            fmt_kv_i32(&b, " I_mA=", milli(e.current));
        }
    } else if (e.code == FAULT_CURRENT_SAMPLE && (e.reason == FRAME_LATE || e.reason == FRAME_PWM_LATE)) {
        fmt_kv_str(&b, " cause=", e.reason == FRAME_PWM_LATE ? "PWM_LATE" : "LATE");
        fmt_kv_str(&b, " at=", e.at_peak ? "PEAK" : "ARM");
        fmt_kv_u32(&b, " peak=", (uint32_t)e.peak_delay);
        fmt_kv_u32(&b, " ctrl=", e.control_cycles);
        fmt_kv_u32(&b, " valley=", (uint32_t)e.valley_delay);
        fmt_kv_u32(&b, " cnt=", (uint32_t)e.check_count);
        fmt_kv_u32(&b, " sw=", (uint32_t)e.switching);
        fmt_kv_u32(&b, " down=", (uint32_t)e.down);
    } else if (e.code == FAULT_CURRENT_SAMPLE) {
        static const char *const reasons[] = {
            [FRAME_MISSING]="MISS", [FRAME_VALID]="OK", [FRAME_ERROR]="ERROR",
            [FRAME_LATE]="LATE", [FRAME_DMA]="DMA", [FRAME_OVR1]="OVR1",
            [FRAME_OVR2]="OVR2", [FRAME_STOPPED]="STOPPED", [FRAME_TIMEOUT]="TIMEOUT",
            [FRAME_PAIR]="PAIR", [FRAME_RAIL]="RAIL", [FRAME_WINDOW]="WINDOW", [FRAME_PWM_LATE]="PWM_LATE",
            [FRAME_ZERO]="ZERO"
        };
        const char *reason = (unsigned)e.reason <= FRAME_ZERO ? reasons[e.reason] : "UNKNOWN";
        fmt_kv_i32(&b, " Vbus_mV=", milli(e.bus));
        fmt_kv_i32(&b, " I_mA=", milli(e.current));
        fmt_kv_str(&b, " cause=", reason);
        fmt_kv_str(&b, " last=", e.pair == PAIR_UV ? "UV" : e.pair == PAIR_VW ? "VW" : "UW");
        fmt_kv_hex8(&b, " raw=", e.raw);
    } else {
        fmt_kv_i32(&b, " Vbus_mV=", milli(e.bus));
        fmt_kv_i32(&b, " I_mA=", milli(e.current));
        fmt_kv_i32(&b, " limit_mA=", milli(e.limit));
        fmt_kv_i32(&b, " T_mC=", milli(e.temperature));
    }

    b.dst[b.len] = '\0';
    return b.ovf ? 0u : b.len;
}

void fault_log_sent(void) {
    sent = sending;
}
