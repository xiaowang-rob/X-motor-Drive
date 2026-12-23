#ifndef MC_PSIF_SAMPLE_H
#define MC_PSIF_SAMPLE_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    PSIF_SAMPLE_VALID, PSIF_SAMPLE_IDENTITY, PSIF_SAMPLE_STALE,
    PSIF_SAMPLE_INVALID, PSIF_SAMPLE_UNSTEADY
} ePsifSampleStatus;

typedef struct {
    uint32_t current_frame, paired_frame, peak_to_valley_ticks;
    uint32_t current_dwt, vdc_dwt, angle_dwt;
    uint16_t ccr[3], pwm_period;
    float vdc, electrical_angle, electrical_speed, mechanical_angle;
    float id, iq, diq_dt;
    /* Signed additive q-voltage correction supplied by a validated model. */
    float inverter_q_correction;
} tPsifSample;

typedef struct {
    float rs, ld, lq, max_id, max_diq_dt;
    uint32_t max_vdc_age, max_angle_age;
} tPsifSampleConfig;

bool psif_sample_paired(const tPsifSample *s);

// Integral path handles Lq * delta Iq at window boundaries.
ePsifSampleStatus psif_sample_voltage(const tPsifSampleConfig *cfg,
                                      const tPsifSample *s, float *voltage);

/* Timestamps use the same DWT clock. The PWM timer and DWT run at the same rate.
 * The caller must provide physical CCR/frame association and time-aligned dq. */
ePsifSampleStatus psif_sample_evaluate(const tPsifSampleConfig *cfg,
                                       const tPsifSample *s, float *q_equation);

#endif
