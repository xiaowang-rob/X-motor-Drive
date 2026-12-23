#include "fault_log.h"
#include "bsp_critical.h"
#include "bsp_led.h"
#include "led.h"
#include <math.h>
#include <stdio.h>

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

size_t fault_log_text(char *buf, size_t capacity) {
    if (sent == published)
        return 0;
    uint32_t key = bsp_critical_enter();
    tFaultEvent e = latest;
    sending = published;
    bsp_critical_exit(key);
    if (e.code == FAULT_OBS_RUN) {
        if (e.sc_dt_us && e.obs_cause) {
            int n = snprintf(buf, capacity,
                "FAULT=18 t_ms=%lu mode=%u cause=%s dt_us=%lu d_mrad=%d age_us=%lu sin=%u cos=%u",
                (unsigned long)e.tick, (unsigned)e.mode, e.obs_cause, (unsigned long)e.sc_dt_us,
                milli(e.sc_delta), (unsigned long)e.age_us, (unsigned)e.sin_raw, (unsigned)e.cos_raw);
            return n > 0 && (size_t)n < capacity ? (size_t)n : 0;
        }
        int n = snprintf(buf, capacity,
            "FAULT=18 t_ms=%lu mode=%u cause=%s age_us=%lu sin=%u cos=%u Vbus_mV=%d I_mA=%d",
            (unsigned long)e.tick, (unsigned)e.mode, e.obs_cause ? e.obs_cause : "PWM_INVALID",
            (unsigned long)e.age_us, (unsigned)e.sin_raw, (unsigned)e.cos_raw, milli(e.bus), milli(e.current));
        return n > 0 && (size_t)n < capacity ? (size_t)n : 0;
    }
    if (e.code == FAULT_CURRENT_SAMPLE && (e.reason == FRAME_LATE || e.reason == FRAME_PWM_LATE)) {
        int n = snprintf(buf, capacity,
            "FAULT=19 t_ms=%lu mode=%u cause=%s at=%s peak=%u ctrl=%lu valley=%u cnt=%u sw=%u down=%u",
            (unsigned long)e.tick, (unsigned)e.mode,
            e.reason == FRAME_PWM_LATE ? "PWM_LATE" : "LATE",
            e.at_peak ? "PEAK" : "ARM", (unsigned)e.peak_delay,
            (unsigned long)e.control_cycles, (unsigned)e.valley_delay, (unsigned)e.check_count,
            (unsigned)e.switching, (unsigned)e.down);
        return n > 0 && (size_t)n < capacity ? (size_t)n : 0;
    }
    if (e.code == FAULT_CURRENT_SAMPLE) {
        static const char *const reasons[] = {
            [FRAME_MISSING]="MISS", [FRAME_VALID]="OK", [FRAME_ERROR]="ERROR",
            [FRAME_LATE]="LATE", [FRAME_DMA]="DMA", [FRAME_OVR1]="OVR1",
            [FRAME_OVR2]="OVR2", [FRAME_STOPPED]="STOPPED", [FRAME_TIMEOUT]="TIMEOUT",
            [FRAME_PAIR]="PAIR", [FRAME_RAIL]="RAIL", [FRAME_WINDOW]="WINDOW", [FRAME_PWM_LATE]="PWM_LATE",
            [FRAME_ZERO]="ZERO"
        };
        const char *reason = (unsigned)e.reason <= FRAME_ZERO ? reasons[e.reason] : "UNKNOWN";
        int n = snprintf(buf, capacity,
            "FAULT=19 t_ms=%lu mode=%u Vbus_mV=%d I_mA=%d cause=%s last=%s raw=%08lX",
            (unsigned long)e.tick, (unsigned)e.mode, milli(e.bus), milli(e.current),
            reason, e.pair == PAIR_UV ? "UV" : e.pair == PAIR_VW ? "VW" : "UW",
            (unsigned long)e.raw);
        return n > 0 && (size_t)n < capacity ? (size_t)n : 0;
    }
    int n = snprintf(buf, capacity,
        "FAULT=%u t_ms=%lu mode=%u Vbus_mV=%d I_mA=%d limit_mA=%d T_mC=%d",
        (unsigned)e.code, (unsigned long)e.tick, (unsigned)e.mode,
        milli(e.bus), milli(e.current), milli(e.limit), milli(e.temperature));
    return n > 0 && (size_t)n < capacity ? (size_t)n : 0;
}

void fault_log_sent(void) {
    sent = sending;
}
