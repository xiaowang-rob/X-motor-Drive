#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { RIPPLE_SIZE = 512, RIPPLE_MAX_MA = 200 };
typedef struct {
    uint16_t order;
    float cosine, sine; // A, relative to signed single-turn encoder angle
} tRippleTerm;
typedef struct { int16_t ma[RIPPLE_SIZE]; } tRippleMap;

// Caller supplies scratch storage. Build outside the control interrupt.
bool ripple_build(tRippleMap *out, const tRippleTerm *terms, unsigned count);
// Called at the speed-loop rate. Reset weight on controller restart.
float ripple_step(const tRippleMap *map, float theta, float reference, float dt, float *weight);
float ripple_current(const tRippleMap *map, float theta, float reference);
