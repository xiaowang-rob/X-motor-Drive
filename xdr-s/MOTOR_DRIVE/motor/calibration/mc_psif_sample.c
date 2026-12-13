#include "mc_psif_sample.h"

#include <math.h>

ePsifSampleStatus psif_sample_evaluate(const tPsifSampleConfig *cfg,
                                       const tPsifSample *s, float *q_equation) {
    *q_equation = NAN;
    if (!s->current_frame || s->current_frame != s->paired_frame ||
        !s->current_pwm_epoch || s->current_pwm_epoch != s->voltage_pwm_epoch)
        return PSIF_SAMPLE_IDENTITY;
    /* Unsigned subtraction handles DWT wrap and makes a future timestamp stale. */
    if (!cfg->max_vdc_age || cfg->max_vdc_age >= UINT32_C(0x80000000) ||
        !cfg->max_angle_age || cfg->max_angle_age >= UINT32_C(0x80000000) ||
        s->current_dwt - s->vdc_dwt > cfg->max_vdc_age ||
        s->current_dwt - s->angle_dwt > cfg->max_angle_age)
        return PSIF_SAMPLE_STALE;
    if (!s->pwm_period || s->ccr[0] > s->pwm_period ||
        s->ccr[1] > s->pwm_period || s->ccr[2] > s->pwm_period ||
        !isfinite(s->vdc) || s->vdc <= 0.0f ||
        !isfinite(s->electrical_angle) || !isfinite(s->electrical_speed) ||
        !isfinite(s->id) || !isfinite(s->iq) || !isfinite(s->diq_dt) ||
        !isfinite(s->inverter_q_correction) ||
        !isfinite(cfg->rs) || cfg->rs <= 0.0f ||
        !isfinite(cfg->ld) || cfg->ld <= 0.0f ||
        !isfinite(cfg->lq) || cfg->lq <= 0.0f ||
        !isfinite(cfg->max_id) || cfg->max_id <= 0.0f ||
        !isfinite(cfg->max_diq_dt) || cfg->max_diq_dt <= 0.0f)
        return PSIF_SAMPLE_INVALID;
    if (fabsf(s->id) > cfg->max_id || fabsf(s->diq_dt) > cfg->max_diq_dt)
        return PSIF_SAMPLE_UNSTEADY;

    float scale = s->vdc / (float)s->pwm_period;
    float alpha = (2.0f * s->ccr[0] - s->ccr[1] - s->ccr[2]) * (scale / 3.0f);
    float beta = ((float)s->ccr[1] - s->ccr[2]) * (scale * 0.57735026919f);
    float uq = beta * cosf(s->electrical_angle) - alpha * sinf(s->electrical_angle);
    float result = uq + s->inverter_q_correction - cfg->rs * s->iq -
                   cfg->lq * s->diq_dt - s->electrical_speed * cfg->ld * s->id;
    if (!isfinite(result))
        return PSIF_SAMPLE_INVALID;
    *q_equation = result;
    return PSIF_SAMPLE_VALID;
}

