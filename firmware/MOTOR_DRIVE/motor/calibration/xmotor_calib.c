/**
 * xmotor_calib.c  -  XDr-S PMSM R/L calibration
 *
 * Port of the validated MATLAB pipeline:
 *   - Rs : single-axis pulsating alpha, low frequency, alpha lock-in,
 *          half-window consistency + residual + amplitude gate.
 *   - L  : true rotating vector at 750/1000 Hz, full alpha-beta matrix,
 *          eigenvalues, dual-frequency saliency consistency, axis gate.
 *
 * Host builds use C99 + math.h. STM32 uses the board math backend.  The caller owns the
 * ADC/DMA and the SVPWM; this module only returns (v_alpha, v_beta).
 */

#include "xmotor_calib.h"
#include <math.h>
#include <string.h>
#if defined(STM32G474xx)
#include "bsp_math.h"
#endif

static inline void drive_basis(xmc_t *cal, float angle)
{
#if defined(STM32G474xx)
    MATH_SIN_COS(angle, &cal->drive_sin, &cal->drive_cos);
#else
    cal->drive_sin = sinf(angle);
    cal->drive_cos = cosf(angle);
#endif
}

#define XMC_PI      3.14159265358979323846f
#define XMC_2PI     6.28318530717958647692f
#define XMC_DEG2RAD 0.017453292519943295f
#define XMC_R_LOW_GAIN 0.55f

/* ------------------------------------------------------------------ */
static float advance_phase(float angle, float step)
{
    angle += step;
    return angle >= XMC_2PI ? angle - XMC_2PI : angle;
}

/* Re(U/I) and Im(U/I) from complex U, I -------------------------------- */
static void imp_ratio(float Ur, float Ui, float Ir, float Ii,
                      float *re, float *im)
{
    float d = Ir * Ir + Ii * Ii;
    if (d < 1e-12f) { if (re) *re = 0.0f; if (im) *im = 0.0f; return; }
    if (re) *re = (Ur * Ir + Ui * Ii) / d;
    if (im) *im = (Ui * Ir - Ur * Ii) / d;
}

/* 4x4 solve with column scaling and partial pivoting -------------------- */
static int solve4(float A[4][4], const float b[4],
                  float x[4], float *cond_proxy)
{
    float M[4][5];
    float colmax[4];
    int i, j, k;

    for (j = 0; j < 4; j++) {
        colmax[j] = 1e-12f;
        for (i = 0; i < 4; i++) {
            float a = fabsf(A[i][j]);
            if (a > colmax[j]) colmax[j] = a;
        }
    }
    for (i = 0; i < 4; i++) {
        for (j = 0; j < 4; j++) M[i][j] = A[i][j] / colmax[j];
        M[i][4] = b[i];
    }

    {
        float pmax = 0.0f, pmin = 1e30f;
        for (k = 0; k < 4; k++) {
            int p = k;
            float best = fabsf(M[k][k]);
            for (i = k + 1; i < 4; i++) {
                float a = fabsf(M[i][k]);
                if (a > best) { best = a; p = i; }
            }
            if (best < 1e-9f) return 0;             /* rank deficient */
            if (p != k) {
                for (j = k; j < 5; j++) {
                    float t = M[k][j]; M[k][j] = M[p][j]; M[p][j] = t;
                }
            }
            {
                float piv = fabsf(M[k][k]);
                if (piv > pmax) pmax = piv;
                if (piv < pmin) pmin = piv;
            }
            for (i = k + 1; i < 4; i++) {
                float f = M[i][k] / M[k][k];
                if (f == 0.0f) continue;
                for (j = k; j < 5; j++) M[i][j] -= f * M[k][j];
            }
        }
        *cond_proxy = (pmin > 0.0f) ? (pmax / pmin) : 1e30f;
    }

    for (i = 3; i >= 0; i--) {
        float s = M[i][4];
        for (j = i + 1; j < 4; j++) s -= M[i][j] * x[j];
        x[i] = s / M[i][i];
    }
    for (j = 0; j < 4; j++) x[j] /= colmax[j];
    return 1;
}

/* ------------------------------------------------------------------ */
void xmc_default_config(xmc_cfg_t *cfg)
{
    if (!cfg) return;
    memset(cfg, 0, sizeof(*cfg));
    cfg->i_cal        = 0.10f;
    cfg->vdc          = 24.0f;
    cfg->i_lsb        = 0.0f;          /* MUST be set by the caller */
    cfg->fs           = 20000.0f;
    cfg->rs_est       = 0.10f;
    cfg->l_est        = 1.0e-3f;
    cfg->f_r          = 2.0f;
    cfg->n_r_cycles   = 3.0f;
    cfg->f_l          = 750.0f;
    cfg->f_l2         = 1000.0f;
    cfg->t_l          = 0.020f;
    cfg->t_settle     = 0.25f;
    cfg->t_max        = 5.0f;
    cfg->s_min        = 0.20f;
    cfg->cond_max     = 10.0f;
    cfg->consist_max  = 0.05f;
    cfg->resid_max    = 0.30f;
    cfg->i_min_frac   = 0.30f;
}

xmc_status_t xmc_init(xmc_t *cal, const xmc_cfg_t *cfg)
{
    if (!cal || !cfg) return XMC_BAD_CONFIG;
    if (!(cfg->fs > 0.0f && isfinite(cfg->fs) && cfg->i_cal > 0.0f &&
          cfg->f_r > 0.0f && cfg->f_r < cfg->fs / 2.0f &&
          cfg->f_l > 0.0f && cfg->f_l < cfg->fs / 2.0f &&
          cfg->f_l2 >= 0.0f && cfg->f_l2 < cfg->fs / 2.0f &&
          cfg->n_r_cycles >= 2.0f && cfg->t_l > 0.0f &&
          cfg->rs_est > 0.0f && cfg->l_est > 0.0f && cfg->t_max > 0.0f))
        return XMC_BAD_CONFIG;

    memset(cal, 0, sizeof(*cal));
    cal->cfg = cfg;
    cal->phase = XMC_IDLE;
    cal->res.status = XMC_BUSY;
    return XMC_OK;
}

void xmc_calibrate_zero(xmc_cfg_t *cfg, const uint16_t *samples, uint32_t n)
{
    uint32_t i;
    uint32_t acc[3] = {0, 0, 0};
    if (!cfg || !samples || n == 0) return;
    for (i = 0; i < n; i++) {
        acc[0] += samples[i * 3 + 0];
        acc[1] += samples[i * 3 + 1];
        acc[2] += samples[i * 3 + 2];
    }
    cfg->zero[0] = (uint16_t)(acc[0] / n);
    cfg->zero[1] = (uint16_t)(acc[1] / n);
    cfg->zero[2] = (uint16_t)(acc[2] / n);
}

static void reset_acc(xmc_t *cal)
{
    cal->su_a_r = cal->su_a_i = cal->su_b_r = cal->su_b_i = 0.0f;
    cal->si_a_r = cal->si_a_i = cal->si_b_r = cal->si_b_i = 0.0f;
    cal->sum_u_alpha = cal->sum_i_alpha = cal->sum_i_beta2 = cal->si2 = 0.0f;
    cal->r_i_alpha_min = INFINITY;
    cal->r_i_alpha_nonpositive = 0U;
    cal->hu_a_r = cal->hu_a_i = cal->hi_a_r = cal->hi_a_i = 0.0f;
}

static void enter_phase(xmc_t *cal, xmc_phase_t ph, float seconds)
{
    cal->phase = ph;
    cal->n = 0;
    cal->n_end = (uint32_t)(cal->cfg->fs * seconds + 0.5f);
    cal->n_skip = 0U;
    if (ph == XMC_L750 || ph == XMC_L1000) {
        float frequency = ph == XMC_L750 ? cal->cfg->f_l : cal->cfg->f_l2;
        cal->n_skip = (uint32_t)ceilf(fmaxf(3.0f / frequency, cal->cfg->t_l_settle) * cal->cfg->fs);
    }
    cal->n_half = cal->n_end / 2;
    cal->n_end += cal->n_skip;
    cal->v_alpha = cal->v_beta = 0.0f;
    reset_acc(cal);
}

void xmc_start(xmc_t *cal)
{
    const xmc_cfg_t *c;
    if (!cal || !cal->cfg) return;
    c = cal->cfg;
    cal->theta_r = cal->theta_l = cal->theta_l2 = 0.0f;
    cal->step_r = XMC_2PI * c->f_r / c->fs;
    cal->step_l = XMC_2PI * c->f_l / c->fs;
    cal->step_l2 = XMC_2PI * c->f_l2 / c->fs;
    cal->drive_sin = 0.0f;
    cal->drive_cos = 1.0f;
    cal->tick = 0;
    cal->have_l750 = cal->have_l1000 = cal->r_retried = 0;
    cal->r_high = cal->r_keep_bias = false;
    memset(&cal->res, 0, sizeof(cal->res));
    cal->debug = (xmc_debug_t){.r_attempts = 1U};
    cal->res.status = XMC_BUSY;
    cal->v_r  = c->i_cal * hypotf(c->rs_est, XMC_2PI * c->f_r * c->l_est);
    float l_current = c->i_cal_l > 0.0f ? c->i_cal_l : c->i_cal;
    cal->v_l  = l_current * hypotf(c->rs_est, XMC_2PI * c->f_l * c->l_est);
    cal->v_l2 = l_current * hypotf(c->rs_est, XMC_2PI * c->f_l2 * c->l_est);
    enter_phase(cal, XMC_R_SETTLE, c->t_settle);
}

void xmc_start_l(xmc_t *cal, float rs, float relative_residual, float consistency)
{
    cal->res.Rs = rs;
    cal->res.r_valid = 1;
    cal->res.r_status = XMC_OK;
    cal->res.r_resid = relative_residual;
    cal->res.r_consistency = consistency;
    cal->debug.r_incremental_ohm = rs;
    enter_phase(cal, XMC_L_SETTLE, cal->cfg->t_settle);
}

void xmc_get_voltage(const xmc_t *cal, float *v_alpha, float *v_beta)
{
    if (!cal) { if (v_alpha) *v_alpha = 0.0f; if (v_beta) *v_beta = 0.0f; return; }
    if (v_alpha) *v_alpha = cal->v_alpha;
    if (v_beta)  *v_beta  = cal->v_beta;
}

void xmc_isr_sample(xmc_t *cal, const uint16_t adc[3])
{
    if (!cal || !cal->cfg || !adc || !(cal->cfg->i_lsb > 0.0f)) return;
    const xmc_cfg_t *c = cal->cfg;
    float ia = ((float)adc[0] - (float)c->zero[0]) * c->i_lsb;
    float ib = ((float)adc[1] - (float)c->zero[1]) * c->i_lsb;
    float ic = ((float)adc[2] - (float)c->zero[2]) * c->i_lsb;
    xmc_sample_ab(cal, (2.0f / 3.0f) * (ia - 0.5f * ib - 0.5f * ic),
                  (ib - ic) / 1.7320508075688772f, cal->v_alpha, cal->v_beta);
}

static float resistance_excitation(xmc_t *cal)
{
    float bias = cal->cfg->r_bias_fraction;
    float gain = cal->cfg->r_two_levels && !cal->r_high ? XMC_R_LOW_GAIN : 1.0f;
    drive_basis(cal, cal->theta_r);
    return gain * cal->v_r * (bias + (1.0f - bias) * cal->drive_sin);
}

void xmc_sample_ab(xmc_t *cal, float ialpha, float ibeta, float va, float vb)
{
    if (cal)
        xmc_sample_paired(cal, ialpha, ibeta, va, vb, cal->drive_sin, cal->drive_cos);
}

void xmc_sample_paired(xmc_t *cal, float ialpha, float ibeta, float va, float vb,
                       float ref_sin, float ref_cos)
{
    if (!cal || !cal->cfg || cal->phase == XMC_IDLE || xmc_finished(cal)) return;
    int measuring;

    measuring = (cal->phase == XMC_R_MEASURE ||
                 cal->phase == XMC_L750 ||
                 cal->phase == XMC_L1000);

    if (measuring && cal->n >= cal->n_skip && cal->n < cal->n_end) {
        // Demodulate with the exact basis used for the preceding drive.
        float ur = ref_cos;
        float ui = -ref_sin;
        cal->su_a_r += va * ur;  cal->su_a_i += va * ui;
        cal->su_b_r += vb * ur;  cal->su_b_i += vb * ui;
        cal->si_a_r += ialpha * ur; cal->si_a_i += ialpha * ui;
        cal->si_b_r += ibeta  * ur; cal->si_b_i += ibeta  * ui;
        if (cal->phase == XMC_R_MEASURE) {
            cal->r_i_alpha_min = fminf(cal->r_i_alpha_min, ialpha);
            cal->r_i_alpha_nonpositive += (uint32_t)(ialpha <= 0.0f);
            cal->sum_u_alpha += va;
            cal->sum_i_alpha += ialpha;
            cal->sum_i_beta2 += ibeta * ibeta;
            cal->si2 += ialpha * ialpha;
        }
        if (cal->phase == XMC_R_MEASURE && cal->n < cal->n_half) {
            cal->hu_a_r += va * ur;  cal->hu_a_i += va * ui;
            cal->hi_a_r += ialpha * ur; cal->hi_a_i += ialpha * ui;
        }
    }

    cal->n++;
    cal->tick++;

    /* generate the voltage for the NEXT PWM period */
    if (cal->phase == XMC_R_SETTLE || (cal->phase == XMC_R_MEASURE && cal->n < cal->n_end)) {
        cal->theta_r = advance_phase(cal->theta_r, cal->step_r);
        float ramp = cal->phase == XMC_R_SETTLE && !cal->r_keep_bias ?
            fminf(1.0f, 2.0f * cal->n / cal->n_end) : 1.0f;
        cal->v_alpha = ramp * resistance_excitation(cal);
        cal->v_beta  = 0.0f;
    } else if ((cal->phase == XMC_L750) && cal->n < cal->n_end) {
        cal->theta_l = advance_phase(cal->theta_l, cal->step_l);
        drive_basis(cal, cal->theta_l);
        cal->v_alpha = cal->v_l * cal->drive_cos;
        cal->v_beta  = cal->v_l * cal->drive_sin;
    } else if ((cal->phase == XMC_L1000) && cal->n < cal->n_end) {
        cal->theta_l2 = advance_phase(cal->theta_l2, cal->step_l2);
        drive_basis(cal, cal->theta_l2);
        cal->v_alpha = cal->v_l2 * cal->drive_cos;
        cal->v_beta  = cal->v_l2 * cal->drive_sin;
    } else {
        cal->v_alpha = cal->v_beta = 0.0f;
    }
}

/* ------------------------------------------------------------------ */
// The measurement solvers run from motor_rl_poll, outside the TIM1 path.
#if defined(__GNUC__) && !defined(__clang__) && defined(__arm__)
#pragma GCC push_options
#pragma GCC optimize ("Os")
#endif
static xmc_status_t eval_R(xmc_t *cal, xmc_debug_r_t *debug)
{
    const xmc_cfg_t *c = cal->cfg;
    float N  = (float)cal->n_end;
    float Nh = (float)cal->n_half;
    float Ur = cal->su_a_r / N, Ui = cal->su_a_i / N;
    float Ir = cal->si_a_r / N, Ii = cal->si_a_i / N;
    float R, R1, R2, amp, rms2, fund2, rel;
    xmc_status_t st = XMC_OK;

    debug->frequency_hz = c->f_r;
    debug->u_dc_v = cal->sum_u_alpha / N;
    debug->u_ac_peak_v = 2.0f * hypotf(Ur, Ui);
    debug->i_dc_a = cal->sum_i_alpha / N;
    debug->i_ac_peak_a = 2.0f * hypotf(Ir, Ii);
    debug->iq_rms_a = sqrtf(cal->sum_i_beta2 / N);
    debug->i_alpha_min_a = cal->r_i_alpha_min;
    debug->samples = cal->n_end;
    debug->i_alpha_nonpositive_samples = cal->r_i_alpha_nonpositive;
    if (Ir == 0.0f && Ii == 0.0f) {
        cal->res.r_status = XMC_R_SIGNAL_INSUFFICIENT;
        return XMC_R_SIGNAL_INSUFFICIENT;
    }

    imp_ratio(Ur, Ui, Ir, Ii, &R, NULL);
    imp_ratio(cal->hu_a_r / Nh, cal->hu_a_i / Nh,
              cal->hi_a_r / Nh, cal->hi_a_i / Nh, &R1, NULL);
    imp_ratio(cal->su_a_r - cal->hu_a_r, cal->su_a_i - cal->hu_a_i,
              cal->si_a_r - cal->hi_a_r, cal->si_a_i - cal->hi_a_i, &R2, NULL);

    amp  = 2.0f * sqrtf(Ir * Ir + Ii * Ii);
    const float mean_i = cal->sum_i_alpha / N;
    rms2 = fmaxf(0.0f, cal->si2 / N - mean_i * mean_i);
    fund2 = 2.0f * (Ir * Ir + Ii * Ii);
    rel = (rms2 > 1e-12f)
        ? sqrtf((rms2 > fund2 ? rms2 - fund2 : 0.0f) / rms2) : 0.0f;

    cal->R_r = R;
    cal->R_half = R1;
    cal->r_consist = (R > 1e-9f) ? fabsf(R1 - R2) / R : 1e30f;
    cal->r_resid = rel;
    cal->res.Rs = R;
    cal->res.r_consistency = cal->r_consist;
    cal->res.r_resid = rel;
    debug->rs_ohm = R;
    debug->rs_first_half_ohm = R1;
    debug->rs_second_half_ohm = R2;
    debug->residual = rel;
    debug->consistency = cal->r_consist;

    cal->res.r_valid = 0;
    float min_amp = fmaxf(c->r_ac_min, c->i_min_frac * c->i_cal * (1.0f - c->r_bias_fraction));
    if (amp < min_amp) {
        st = XMC_R_SIGNAL_INSUFFICIENT;
    } else if (!(R > 0.0f) || R > 10.0f) {
        st = XMC_R_FIT_INVALID;
    } else if (cal->r_consist > c->consist_max) {
        st = XMC_R_MOTION_SUSPECTED;
    } else if (rel > c->resid_max) {
        st = XMC_R_FIT_INVALID;
    } else {
        cal->res.r_valid = 1;
    }
    cal->res.r_status = st;
    return st;
}

static xmc_status_t eval_R_incremental(xmc_t *cal)
{
    xmc_debug_t *debug = &cal->debug;
    const xmc_debug_r_t *lo = &debug->r_low, *hi = &debug->r;
    debug->r_delta_u_v = hi->u_dc_v - lo->u_dc_v;
    debug->r_delta_i_a = hi->i_dc_a - lo->i_dc_a;
    cal->res.Rs = 0.0f;
    cal->res.r_valid = 0;
    cal->res.r_resid = fmaxf(lo->residual, hi->residual);
    cal->res.r_consistency = fmaxf(lo->consistency, hi->consistency);
    if (lo->status != XMC_OK) return lo->status;
    if (hi->status != XMC_OK) return hi->status;
    if (lo->i_alpha_nonpositive_samples || hi->i_alpha_nonpositive_samples)
        return XMC_R_FIT_INVALID;
    if (debug->r_delta_i_a < fmaxf(0.15f, 0.10f * cal->cfg->i_cal))
        return XMC_R_SIGNAL_INSUFFICIENT;

    float r = debug->r_delta_u_v / debug->r_delta_i_a;
    debug->r_incremental_ohm = r;
    debug->r_offset_v = lo->u_dc_v - r * lo->i_dc_a;
    if (!(r > 0.0f && r <= 10.0f)) return XMC_R_FIT_INVALID;
    cal->res.Rs = r;
    cal->res.r_valid = 1;
    return XMC_OK;
}

static xmc_status_t eval_L(xmc_t *cal, int second)
{
    const xmc_cfg_t *c = cal->cfg;
    float N = (float)(cal->n_end - cal->n_skip);
    float f = second ? c->f_l2 : c->f_l;
    float w = XMC_2PI * f;
    float Ua_r = cal->su_a_r / N, Ua_i = cal->su_a_i / N;
    float Ub_r = cal->su_b_r / N, Ub_i = cal->su_b_i / N;
    float Ia_r = cal->si_a_r / N, Ia_i = cal->si_a_i / N;
    float Ib_r = cal->si_b_r / N, Ib_i = cal->si_b_i / N;
    float A[4][4], b[4], x[4], cond = 1e30f;
    float amp, Lc, d;

    xmc_debug_l_t *debug = second ? &cal->debug.l1000 : &cal->debug.l750;
    debug->u_ac_peak_v = 2.0f * sqrtf(Ua_r * Ua_r + Ua_i * Ua_i + Ub_r * Ub_r + Ub_i * Ub_i);
    amp = 2.0f * sqrtf(Ia_r * Ia_r + Ia_i * Ia_i + Ib_r * Ib_r + Ib_i * Ib_i);
    debug->i_ac_peak_a = amp;
    float l_current = c->i_cal_l > 0.0f ? c->i_cal_l : c->i_cal;
    if (amp < c->i_min_frac * l_current) return XMC_L_SIGNAL_INSUFFICIENT;

    A[0][0] = Ia_r; A[0][1] = -w * Ia_i; A[0][2] = -w * Ib_i; A[0][3] = 0.0f;
    A[1][0] = Ia_i; A[1][1] =  w * Ia_r; A[1][2] =  w * Ib_r; A[1][3] = 0.0f;
    A[2][0] = Ib_r; A[2][1] = 0.0f;      A[2][2] = -w * Ia_i; A[2][3] = -w * Ib_i;
    A[3][0] = Ib_i; A[3][1] = 0.0f;      A[3][2] =  w * Ia_r; A[3][3] =  w * Ib_r;
    b[0] = Ua_r; b[1] = Ua_i; b[2] = Ub_r; b[3] = Ub_i;

    if (!solve4(A, b, x, &cond)) return XMC_L_MATRIX_RANK_DEFICIENT;
    if (!(x[1] > 0.0f) || !(x[3] > 0.0f)) return XMC_L_MATRIX_RANK_DEFICIENT;

    Lc = 0.5f * (x[1] + x[3]);
    d  = sqrtf(0.25f * (x[1] - x[3]) * (x[1] - x[3]) + x[2] * x[2]);

    debug->l0_h = Lc;
    debug->condition = cond;
    if (!(Lc > d) || !(cond <= c->cond_max))
        return XMC_L_MATRIX_RANK_DEFICIENT;

    if (second) {
        cal->L0_second = Lc;
        cal->S2 = 2.0f * d / Lc;
        cal->theta2 = 0.5f * atan2f(2.0f * x[2], x[1] - x[3]);
        cal->have_l1000 = 1;
    } else {
        cal->L11 = x[1]; cal->L12 = x[2]; cal->L22 = x[3];
        cal->L1 = Lc - d; cal->L2 = Lc + d;
        cal->L_theta = 0.5f * atan2f(2.0f * x[2], x[1] - x[3]);
        cal->L_cond = cond;
        cal->L_sal = 2.0f * d / Lc;
        cal->S1 = cal->L_sal; cal->theta1 = cal->L_theta;
        cal->have_l750 = 1;
    }
    return XMC_OK;
}

static void finish_L(xmc_t *cal)
{
    const xmc_cfg_t *c = cal->cfg;
    xmc_status_t st = XMC_OK;
    int freq_ok = 1;

    cal->res.L0 = 0.5f * (cal->L1 + cal->L2);
    cal->res.saliency = cal->S1;
    cal->res.l_cond = cal->L_cond;

    if (!(cal->res.L0 > 0.0f)) {
        cal->res.l0_valid = 0;
        cal->res.status = XMC_L_MATRIX_RANK_DEFICIENT;
        return;
    }
    cal->res.l0_valid = 1;

    if (c->f_l2 > 0.0f && cal->have_l1000) {
        float ds = fabsf(cal->S1 - cal->S2);
        float lim = (0.30f * cal->S1 > 0.02f) ? 0.30f * cal->S1 : 0.02f;
        if (fabsf(cal->L0_second - cal->res.L0) > 0.15f * cal->res.L0) {
            cal->res.l0_valid = 0;
            cal->res.status = XMC_L_FREQUENCY_MISMATCH;
            return;
        }
        freq_ok = (ds <= lim);
        // Both axes are half atan2 angles. Their distance is periodic over pi.
        float diff = fabsf(cal->theta1 - cal->theta2);
        if (diff > 0.5f * XMC_PI) diff = XMC_PI - diff;
        if (diff > 10.0f * XMC_DEG2RAD)
            st = XMC_AXIS_UNOBSERVABLE;
    }

    cal->res.saliency_valid = (cal->S1 >= c->s_min) &&
                              (cal->L_cond <= c->cond_max) && freq_ok;
    if (!cal->res.saliency_valid) {
        if (st == XMC_OK) st = XMC_SALIENCY_INSUFFICIENT;
        cal->res.axis_valid = 0;
        cal->res.status = st;
        return;
    }

    cal->res.Ld = cal->L1;
    cal->res.Lq = cal->L2;
    cal->res.axis_rad = cal->L_theta;

    if (st == XMC_AXIS_UNOBSERVABLE || cal->L_cond > 0.5f * c->cond_max) {
        cal->res.axis_valid = 0;
        cal->res.status = XMC_AXIS_UNOBSERVABLE;
    } else {
        cal->res.axis_valid = 1;
        cal->res.status = XMC_OK;
    }
}

#if defined(__GNUC__) && !defined(__clang__) && defined(__arm__)
#pragma GCC pop_options
#endif

void xmc_poll(xmc_t *cal)
{
    const xmc_cfg_t *c;
    xmc_status_t st;
    if (!cal || !cal->cfg) return;
    if (cal->phase == XMC_IDLE || cal->phase == XMC_FINISHED ||
        cal->phase == XMC_FAULT) return;
    c = cal->cfg;

    if ((float)cal->tick > c->t_max * c->fs) {
        cal->res.status = XMC_TIMEOUT;
        cal->phase = XMC_FAULT;
        cal->debug.result = cal->res;
        return;
    }
    if (cal->n < cal->n_end) return;

    switch (cal->phase) {
    case XMC_R_SETTLE:
        enter_phase(cal, XMC_R_MEASURE, c->n_r_cycles / c->f_r);
        cal->v_alpha = resistance_excitation(cal);
        break;

    case XMC_R_MEASURE: {
        bool low = c->r_two_levels && !cal->r_high;
        xmc_debug_r_t *debug = low ? &cal->debug.r_low : &cal->debug.r;
        *debug = (xmc_debug_r_t){.gain = debug->gain};
        st = eval_R(cal, debug);
        debug->status = st;
        debug->evaluated = true;
        if (st == XMC_R_SIGNAL_INSUFFICIENT && !cal->r_retried) {
            cal->r_retried = 1;
            ++cal->debug.r_attempts;
            cal->v_r *= 1.5f;
            cal->r_keep_bias = false;
            cal->theta_r = 0.0f;
            enter_phase(cal, XMC_R_SETTLE, c->t_settle);
            break;
        }
        if (low) {
            cal->r_high = true;
            cal->r_retried = 0;
            ++cal->debug.r_attempts;
            float previous_peak = XMC_R_LOW_GAIN * cal->v_r;
            cal->v_r = c->i_cal * hypotf(c->rs_est, XMC_2PI * c->f_r * c->l_est);
            cal->r_handoff_gain = previous_peak / cal->v_r;
            cal->r_keep_bias = true;
            enter_phase(cal, XMC_R_SETTLE, c->t_settle);
            cal->v_alpha = resistance_excitation(cal);
            break;
        }
        if (c->r_two_levels)
            st = eval_R_incremental(cal);
        cal->res.r_status = st;
        cal->res.status = st == XMC_OK ? XMC_BUSY : st;
        enter_phase(cal, XMC_L_SETTLE, c->t_settle);
        break;
    }

    case XMC_L_SETTLE:
        enter_phase(cal, XMC_L750, c->t_l);
        break;

    case XMC_L750:
        st = eval_L(cal, 0);
        cal->debug.l750.status = st;
        cal->debug.l750.evaluated = true;
        if (st != XMC_OK) {
            cal->res.status = st;
            cal->res.l0_valid = 0;
            cal->phase = XMC_FINISHED;
            break;
        }
        if (c->f_l2 > 0.0f) enter_phase(cal, XMC_L1000, c->t_l);
        else { finish_L(cal); cal->phase = XMC_FINISHED; }
        break;

    case XMC_L1000:
        st = eval_L(cal, 1);
        cal->debug.l1000.status = st;
        cal->debug.l1000.evaluated = true;
        if (st != XMC_OK) {
            cal->res.status = st;
            cal->res.l0_valid = 0;
            cal->phase = XMC_FINISHED;
            break;
        }
        finish_L(cal);
        cal->phase = XMC_FINISHED;
        break;

    default:
        break;
    }
    cal->debug.result = cal->res;
}

int xmc_finished(const xmc_t *cal)
{
    return cal && (cal->phase == XMC_FINISHED || cal->phase == XMC_FAULT);
}

void xmc_get_result(const xmc_t *cal, xmc_result_t *res)
{
    if (cal && res) *res = cal->res;
}
