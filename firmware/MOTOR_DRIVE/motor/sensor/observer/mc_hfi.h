#pragma once
#include "core/mc_types.h"

// Diagnostic only. A frame is one 50 us voltage interval and its measured
// current increment. Only an explicitly paired applied pulse is admissible.
typedef struct {
    uint32_t seq;
    tAb pulse, delta_i;
    float noise_a, ld, lq;
    bool paired;
} tInjectionFrame;

typedef struct {
    tAb response[4];
    float voltage, noise, ld, lq;
    unsigned count;
    uint32_t last;
} tInjection;

typedef struct { float axis, contrast, snr; bool valid; } tHfiAxis;
typedef enum { SOURCE_NONE, SOURCE_HFI, SOURCE_SMO } eAngleSource;
typedef struct {
    eAngleSource source, pending;
    unsigned dwell;
    float offset,angle;
    uint32_t last;
    bool seeded;
} tAngleChoice;

// Balanced +/- alpha, +/- beta. Reject a sample without reserve. Discard incomplete cycles.
bool hfi_candidate(uint32_t seq,tAb fundamental,float limit,float amplitude,tAb *pulse);
tHfiAxis hfi_axis(tInjection *h,tInjectionFrame f);
// Saturation response must have a known sign for this motor and pulse pair.
float hfi_polarity(tHfiAxis axis,float positive,float negative,float noise,int sign);
eAngleSource angle_choice(tAngleChoice *s,uint32_t seq,float low,float high,
                          float speed,bool stalled);
