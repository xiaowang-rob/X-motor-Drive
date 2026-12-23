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
bool ripple_build_trial(tRippleMap *out, const tRippleTerm terms[4], float limit);
// Called at the speed-loop rate. Reset weight on controller restart.
float ripple_direction_step(const tRippleMap *forward, const tRippleMap *reverse, float theta, float ref, float dt, float *weight);
float ripple_blend_step(const tRippleMap *map, const tRippleMap *high, float theta, float reference, float dt, float *weight);
void ripple_midpoints(tRippleMap *mid, const tRippleMap *map);
float ripple_dense_step(const tRippleMap *map, const tRippleMap *mid, float theta, float reference, float dt, float *weight);
float ripple_step(const tRippleMap *map, float theta, float reference, float dt, float *weight);
float ripple_current(const tRippleMap *map, float theta, float reference);
