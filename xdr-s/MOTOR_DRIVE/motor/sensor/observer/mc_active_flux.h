#pragma once
#include "core/mc_types.h"

// Diagnostic observer only. Uniform 20 kHz samples, SI units, electrical radians.
enum { AF_WINDOW = 40, AF_WARMUP = 8000, AF_ACQUIRE = 400 };
typedef enum {
    AF_BAD_CONFIG, AF_BAD_SAMPLE, AF_GAP, AF_WARMING, AF_SPEED,
    AF_MAGNITUDE, AF_INCONSISTENT, AF_ACQUIRING, AF_TRACKING
} eAfStatus;

typedef struct {
    float rs, lq, psif;
    uint32_t max_bus_age_ticks; // same timebase as current_tick
} tAfConfig;

typedef struct {
    uint32_t sequence, pwm_sequence, current_tick, bus_tick;
    uint16_t compare[3], period;
    float bus;
    tAb current, correction; // signed additive inverter correction in volts
    bool valid; // caller verified ADC, applied CCRs and active output
} tAfSample;

typedef struct {
    eAfStatus status;
    tAb flux; // filtered active flux before phase correction, Wb
    float magnitude, speed, angle, confidence;
    bool lost; // one update on leaving AF_TRACKING
} tAfResult;

typedef struct {
    tAfConfig cfg;
    tAb emf, current, integral, flux, sum, block;
    struct { tAb flux, delta; } history[AF_WINDOW];
    uint32_t last_sequence, last_tick;
    uint16_t age, good, index;
    bool configured, primed, tracking;
} tActiveFlux;

bool af_init(tActiveFlux *o, const tAfConfig *cfg);
void af_reset(tActiveFlux *o);
// Only AF_TRACKING reports an angle. Confidence is acquisition progress, not probability.
tAfResult af_update(tActiveFlux *o, const tAfSample *s);
// Compare against a time-aligned encoder independently of the observer.
float af_encoder_error(const tAfResult *result, float electrical_angle);
