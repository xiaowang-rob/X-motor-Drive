#ifndef XDR_FAULT_LOG_H
#define XDR_FAULT_LOG_H

#include "data_list.h"
#include "sample.h"
#include <stdbool.h>
#include <stddef.h>

typedef struct {
    eFault code;
    const char *obs_cause;
    uint32_t age_us;
    uint16_t sin_raw, cos_raw;
    float sc_delta;
    uint32_t sc_dt_us;
    tFrameStatus reason;
    uint32_t raw;
    uint8_t pair;
    uint32_t control_cycles;
    uint16_t peak_delay, valley_delay, check_count;
    uint8_t switching, down, at_peak;
    uint32_t tick;
    eMotorState mode;
    float bus, current, temperature, limit;
} tFaultEvent;

bool fault_log_init(void);
void fault_log_capture(tFaultEvent event);
void fault_log_led(eFault fault, bool enabled);
size_t fault_log_text(char *buf, size_t capacity);
void fault_log_sent(void);

#endif
