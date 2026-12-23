#pragma once
#include "enc.h"

enum { SC_FIT_POINTS = 512, SC_VERIFY_BINS = 32 };
typedef enum { SC_COLLECT, SC_SOLVE, SC_VERIFY, SC_READY } eScStage;
typedef struct {
    eScStage stage;
    uint16_t last_a, last_b, count, lo[2], hi[2];
    uint16_t points[SC_FIT_POINTS][2];
    float normal[5][6];
    uint32_t sectors;
    float error2, rms;
    tSinCosEncCfg candidate;
} tScCal;

// Zero-initialize for each run. Only SC_READY publishes a new calibration.
eScStage sc_cal_step(tScCal *s, uint16_t a, uint16_t b, tSinCosEncCfg *out);
