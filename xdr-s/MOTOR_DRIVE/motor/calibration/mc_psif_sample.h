#ifndef MC_PSIF_SAMPLE_H
#define MC_PSIF_SAMPLE_H

#include <stdint.h>

typedef enum {
    PSIF_SAMPLE_VALID, PSIF_SAMPLE_IDENTITY, PSIF_SAMPLE_STALE,
    PSIF_SAMPLE_INVALID, PSIF_SAMPLE_UNSTEADY
} ePsifSampleStatus;

typedef struct {
    uint32_t current_frame, paired_frame, current_pwm_epoch, voltage_pwm_epoch;
    uint32_t current_dwt, vdc_dwt, angle_dwt;
    uint16_t ccr[3], pwm_period;
    float vdc, electrical_angle, electrical_speed;
    float id, iq, diq_dt;
    /* Signed additive q-voltage correction supplied by a validated model. */
    float inverter_q_correction;
} tPsifSample;

typedef struct {
    float rs, ld, lq, max_id, max_diq_dt;
    uint32_t max_vdc_age, max_angle_age;
} tPsifSampleConfig;

/* Timestamps use the same DWT clock. A zero frame/epoch means unverified.
 * The caller must provide physical CCR/frame association and time-aligned dq. */
ePsifSampleStatus psif_sample_evaluate(const tPsifSampleConfig *cfg,
                                       const tPsifSample *s, float *q_equation);

#endif

