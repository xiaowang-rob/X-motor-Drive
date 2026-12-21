#pragma once
#include "sensor/observer/mc_sliding.h"
#include "control/mc_boost.h"
#include "gd_dpwm.h"

typedef struct {
    tAfSample sample;
    tAfConfig config;
    tBoostInput boost;
    unsigned margin;
    float encoder_angle; // NAN if no time-aligned independent reference
} tAfPacket;

typedef struct {
    uint32_t version, sequence, current_tick, processed, dropped, losses;
    tAfResult result;
    float encoder_error;
    tSlidingResult sliding;
    float sliding_error, flux_minus_sliding;
    uint32_t sliding_losses, paired;
    float candidate_id;
    tDpCandidate candidate_pwm;
    uint32_t modes[6], clamped[3];
} tAfTelemetry;

// SWD diagnostic only. Read version before and after, require equal even values,
// a fresh current_tick and AF_TRACKING. Never feed this into motor control.
extern volatile tAfTelemetry af_telemetry;
void af_monitor_submit(const tAfPacket *p); // TIM1 valley, single producer
void af_monitor_poll(void);                // foreground, single consumer
