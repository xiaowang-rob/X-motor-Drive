/**
 * xmotor_calib.h  -  XDr-S PMSM R/L calibration (firmware port)
 *
 * Derived from the validated XMotor-Sim algorithms (stages 8-9):
 *   Rs   : low-frequency single-axis pulsating alpha injection,
 *          alpha lock-in, electrical validity gate.
 *   L    : true rotating vector at two frequencies (750/1000 Hz),
 *          full alpha-beta inductance-matrix fit, eigenvalues,
 *          saliency / axis observability decision.
 *
 * The module ONLY produces the alpha-beta voltage command and analyses the
 * measured currents.  It does not touch the PWM timer or the ADC driver.
 *
 * Call pattern (20 kHz ADC trigger):
 *     isr:   xmc_isr_sample(&cal, adc_codes);         // accumulate
 *            xmc_get_voltage(&cal, &v_alpha, &v_beta); // next PWM command
 *     main:  xmc_poll(&cal);                           // phase transitions
 *     done:  xmc_get_result(&cal, &res);
 *
 * IMPORTANT: i_lsb must be the MEASURED current scale.  The two candidates
 * from the hardware audit are 40.283 mA and 80.566 mA per LSB; using the wrong
 * one scales Rs and L0 by 2x.  Zero codes must be calibrated before start.
 */

#ifndef XMOTOR_CALIB_H
#define XMOTOR_CALIB_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- status ---------------- */
typedef enum {
    XMC_OK = 0,
    XMC_BUSY,
    XMC_R_SIGNAL_INSUFFICIENT,
    XMC_R_MOTION_SUSPECTED,
    XMC_R_FIT_INVALID,
    XMC_L_SIGNAL_INSUFFICIENT,
    XMC_L_MATRIX_RANK_DEFICIENT,
    XMC_SALIENCY_INSUFFICIENT,
    XMC_AXIS_UNOBSERVABLE,
    XMC_TIMEOUT,
    XMC_BAD_CONFIG,
    XMC_L_FREQUENCY_MISMATCH
} xmc_status_t;

/* ---------------- configuration ---------------- */
typedef struct {
    /* user / system */
    float i_cal;            /* target calibration current, A               */
    float vdc;              /* measured DC link, V                         */
    float i_lsb;            /* A per ADC LSB (MEASURED: 0.040283 or 0.080566) */
    float fs;               /* sample / PWM rate, Hz (20000)               */
    uint16_t zero[3];       /* calibrated zero-current ADC codes           */
    float rs_est;           /* initial Rs estimate, ohm (probe)            */
    float l_est;            /* initial apparent L estimate, H (probe)      */
    float f_r;              /* R-stage frequency, Hz (fc/10 .. 2..15)      */
    float r_bias_fraction;  /* DC share of R-stage peak, 0..1 */
    bool r_two_levels;      /* report incremental DC resistance */
    float r_ac_min;         /* minimum R AC current, A */
    float n_r_cycles;       /* R window in excitation cycles (>=3)         */
    float i_cal_l;          /* optional independent L target, A */
    float f_l;              /* L-stage frequency 1, Hz (750)               */
    float f_l2;             /* L-stage frequency 2, Hz (1000; 0 = skip)    */
    float t_l;              /* L window duration, s (0.020)                */
    float t_l_settle;      /* optional L excitation ramp/settle time, s */
    float t_settle;         /* settle time, s (0.25)                       */
    float t_max;            /* total timeout, s (5.0)                      */
    /* validity thresholds */
    float s_min;            /* saliency threshold (0.20 recommended)       */
    float cond_max;         /* conditioning limit (10)                     */
    float consist_max;      /* half-window R consistency (0.05)            */
    float resid_max;        /* relative residual (0.30)                    */
    float i_min_frac;       /* min measured current / i_cal (0.30)         */
} xmc_cfg_t;

/* ---------------- result ---------------- */
typedef struct {
    float Rs;               /* ohm                                         */
    float L0;               /* H, average inductance                       */
    float Ld, Lq;           /* H, only if saliency_valid                    */
    float axis_rad;         /* q-axis angle in alpha-beta, only if axis_valid */
    float saliency;         /* 2d/Lc                                       */
    float r_consistency;    /* |R1-R2|/R                                   */
    float l_cond;           /* conditioning proxy                          */
    float r_resid;          /* relative residual at f_r                    */
    float l_resid;          /* relative residual at f_l                    */
    uint8_t r_valid;
    uint8_t l0_valid;
    uint8_t saliency_valid;
    uint8_t axis_valid;
    xmc_status_t status;     /* overall (L stage / final)                  */
    xmc_status_t r_status;   /* why the R stage failed, if it did          */
} xmc_result_t;

/* ---------------- state ---------------- */
typedef enum {
    XMC_IDLE = 0,
    XMC_R_SETTLE,
    XMC_R_MEASURE,
    XMC_L_SETTLE,
    XMC_L750,
    XMC_L1000,
    XMC_FINISHED,
    XMC_FAULT
} xmc_phase_t;

typedef struct {
    float frequency_hz, gain;
    float u_dc_v, u_ac_peak_v;
    float i_dc_a, i_ac_peak_a, iq_rms_a;
    float i_alpha_min_a;
    uint32_t samples, i_alpha_nonpositive_samples;
    float rs_ohm, rs_first_half_ohm, rs_second_half_ohm;
    float residual, consistency;
    xmc_status_t status;
    bool evaluated;
} xmc_debug_r_t;

typedef struct {
    float gain, u_ac_peak_v, i_ac_peak_a, l0_h, condition;
    xmc_status_t status;
    bool evaluated;
} xmc_debug_l_t;

typedef struct {
    float requested_limit_a, peak_phase_a, vbus_v, l_reference_limit_a;
    float r_delta_u_v, r_delta_i_a, r_incremental_ohm, r_offset_v;
    xmc_phase_t last_stage;
    uint8_t r_attempts;
    uint32_t paired_frames, missed_frames;
    uint16_t last_sample_compare[3];
    uint8_t last_sample_sector;
    xmc_debug_r_t r_low, r; /* r is the high point in two-level mode */
    xmc_debug_l_t l750, l1000;
    xmc_result_t result;
} xmc_debug_t;

typedef struct {
    xmc_phase_t phase;
    const xmc_cfg_t *cfg;
    uint32_t n;             /* samples in current phase                    */
    uint32_t n_end;         /* phase length in samples                    */
    uint32_t n_skip;         /* high-frequency settling samples */
    uint32_t n_half;        /* half-window boundary                       */
    uint64_t tick;          /* total samples (time base)                  */
    float theta_r, theta_l, theta_l2;
    float step_r, step_l, step_l2;
    float drive_sin, drive_cos; // reference used to generate the preceding voltage
    float v_alpha, v_beta;
    float v_r, v_l, v_l2;   /* excitation amplitudes [V]                  */
    /* accumulators: real/imag sums for Ua,Ub,Ia,Ib at the active frequency */
    float su_a_r, su_a_i, su_b_r, su_b_i;
    float si_a_r, si_a_i, si_b_r, si_b_i;
    float r_i_alpha_min;
    uint32_t r_i_alpha_nonpositive;
    float sum_u_alpha, sum_i_alpha, sum_i_beta2, si2;              /* sum i_alpha^2                              */
    /* first half-window sums for R consistency */
    float hu_a_r, hu_a_i, hi_a_r, hi_a_i;
    /* intermediate results */
    float R_r, R_half, r_consist, r_resid;
    float L11, L12, L22, L1, L2, L_theta, L_cond, L_sal, L_resid;
    float S1, S2, theta1, theta2, L0_second;
    uint8_t have_l750, have_l1000, r_retried;
    bool r_high, r_keep_bias;
    float r_handoff_gain;
    xmc_result_t res;
    xmc_debug_t debug; /* 本次运行快照，结束后保留供调试 */
} xmc_t;

/* ---------------- API ---------------- */

/* Fill cfg with the recommended defaults (i_lsb is NOT defaulted). */
void xmc_default_config(xmc_cfg_t *cfg);

/* Validate config; returns XMC_OK or XMC_BAD_CONFIG. */
xmc_status_t xmc_init(xmc_t *cal, const xmc_cfg_t *cfg);

/* Zero-current calibration helper: average raw ADC codes, no excitation. */
void xmc_calibrate_zero(xmc_cfg_t *cfg, const uint16_t *samples, uint32_t n);

/* Start the calibration sequence (enters the R settle phase). */
void xmc_start(xmc_t *cal);
void xmc_start_l(xmc_t *cal, float rs, float relative_residual, float consistency);

/* 20 kHz ADC-trigger ISR hook.  adc[3] = raw codes U,V,W (IN1..IN3). */
void xmc_isr_sample(xmc_t *cal, const uint16_t adc[3]);

/* 校正后的电流 A 和对应上一 PWM 周期的电压 V。 */
void xmc_sample_paired(xmc_t *cal, float ialpha, float ibeta, float va, float vb,
                       float ref_sin, float ref_cos);
void xmc_sample_ab(xmc_t *cal, float ialpha, float ibeta, float ua, float ub);

/* Alpha-beta voltage command for the next PWM period. */
void xmc_get_voltage(const xmc_t *cal, float *v_alpha, float *v_beta);

/* Main-loop poll: performs phase transitions and the end-of-window math. */
void xmc_poll(xmc_t *cal);

/* 1 when the sequence finished (OK or fault). */
int xmc_finished(const xmc_t *cal);

/* Copy the latest result. */
void xmc_get_result(const xmc_t *cal, xmc_result_t *res);

#ifdef __cplusplus
}
#endif
#endif /* XMOTOR_CALIB_H */
