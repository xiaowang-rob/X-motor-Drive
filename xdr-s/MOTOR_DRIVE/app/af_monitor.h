#pragma once
#include "sensor/observer/mc_active_flux.h"

typedef struct {
    tAfSample sample;
    tAfConfig config;
    float encoder_angle; // NAN if no time-aligned independent reference
} tAfPacket;

typedef struct {
    uint32_t version, sequence, current_tick, processed, dropped, losses;
    tAfResult result;
    float encoder_error;
} tAfTelemetry;

// SWD diagnostic only. Read version before and after, require equal even values,
// a fresh current_tick and AF_TRACKING. Never feed this into motor control.
extern volatile tAfTelemetry af_telemetry;
void af_monitor_submit(const tAfPacket *p); // TIM1 valley, single producer
void af_monitor_poll(void);                // foreground, single consumer
