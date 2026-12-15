/**
 * test_xmotor_calib.c  -  Closed-loop bench for xmotor_calib on a PC.
 *
 *   Plant : 2x2 stationary-frame inductance + scalar Rs, Euler at 20 kHz.
 *   ADC   : zero code 1986, i_lsb = 40.283 mA (no noise by default).
 *
 * Build:  gcc -std=c99 -O2 -o test test_xmotor_calib.c xmotor_calib.c -lm
 * Run:    ./test
 *
 * Expected (case 1, IPMSM-like at 30 deg, R=1.0, Ld=2m, Lq=6m):
 *   Rs ~ 1.0, L0 ~ 4m, saliency ~ 1.0, axis ~ 30 deg, status OK.
 * Expected (case 2, SPMSM, R=0.05, Ld=Lq=0.12m):
 *   Rs ~ 0.05 (may be rejected), L0 ~ 0.12m, axis NOT valid.
 */

#include <assert.h>
#include <stdio.h>
#include <math.h>
#include "xmotor_calib.h"

#define FS 20000.0f

static void run_case(const char *name, float R, float L11, float L12,
                     float L22, float Ld, float Lq)
{
    xmc_cfg_t cfg;
    xmc_t cal;
    float ia = 0.0f, ib = 0.0f;
    float dt = 1.0f / FS;
    float det = L11 * L22 - L12 * L12;
    uint32_t max_n = (uint32_t)(8.0f * FS);
    uint32_t k;
    xmc_result_t res;

    xmc_default_config(&cfg);
    cfg.i_lsb = 0.040283f;          /* measured value goes here */
    cfg.fs = FS;
    cfg.i_cal = 0.10f;
    cfg.rs_est = R;
    cfg.l_est = 0.5f * (L11 + L22);
    cfg.f_r = 2.0f;
    cfg.n_r_cycles = 3.0f;
    cfg.f_l = 750.0f;
    cfg.f_l2 = 1000.0f;
    cfg.t_l = 0.020f;
    cfg.t_settle = 0.05f;
    cfg.t_max = 8.0f;
    cfg.zero[0] = cfg.zero[1] = cfg.zero[2] = 1986;

    assert(xmc_init(&cal, &cfg) == XMC_OK);
    xmc_start(&cal);

    for (k = 0; k < max_n && !xmc_finished(&cal); k++) {
        uint16_t adc[3];
        float va, vb, da, db;
        float i_alpha = ia, i_beta = ib;
        float ia_p = i_alpha;
        float ib_p = -0.5f * i_alpha + 0.8660254f * i_beta;
        float ic_p = -0.5f * i_alpha - 0.8660254f * i_beta;

        adc[0] = (uint16_t)(1986.0f + ia_p / cfg.i_lsb + 0.5f);
        adc[1] = (uint16_t)(1986.0f + ib_p / cfg.i_lsb + 0.5f);
        adc[2] = (uint16_t)(1986.0f + ic_p / cfg.i_lsb + 0.5f);

        if (cal.phase == XMC_R_MEASURE)
            assert(fabsf(cal.drive_sin - sinf(cal.theta_r)) < 1e-6f);
        if ((cal.phase == XMC_L750 || cal.phase == XMC_L1000) && cal.n >= cal.n_skip) {
            float theta = cal.phase == XMC_L750 ? cal.theta_l : cal.theta_l2;
            assert(fabsf(cal.drive_sin - sinf(theta)) < 1e-6f);
            assert(fabsf(cal.drive_cos - cosf(theta)) < 1e-6f);
        }
        xmc_isr_sample(&cal, adc);
        xmc_poll(&cal);
        xmc_get_voltage(&cal, &va, &vb);

        /* plant: L di/dt = v - R i */
        da = (va - R * ia);
        db = (vb - R * ib);
        ia += dt * (L22 * da - L12 * db) / det;
        ib += dt * (-L12 * da + L11 * db) / det;
    }

    assert(xmc_finished(&cal));
    xmc_get_result(&cal, &res);
    assert(res.r_valid && fabsf(res.Rs - R) < 0.10f * R);
    const float expected_l0 = 0.5f * (Ld + Lq);
    assert(res.l0_valid && fabsf(res.L0 - expected_l0) < 0.06f * expected_l0);
    assert(res.axis_valid == (Ld != Lq));
    printf("\n%s\n", name);
    printf("  status=%d  r_status=%d  r_valid=%u l0_valid=%u sal=%u axis=%u\n",
           (int)res.status, (int)res.r_status, res.r_valid, res.l0_valid,
           res.saliency_valid, res.axis_valid);
    printf("  Rs=%.4f (true %.4f)  consistency=%.4f resid=%.4f\n",
           res.Rs, R, res.r_consistency, res.r_resid);
    printf("  L0=%.5f mH (true %.5f)  Ld=%.5f Lq=%.5f mH  S=%.3f  axis=%.1f deg\n",
           res.L0 * 1e3f, 0.5f * (Ld + Lq) * 1e3f, res.Ld * 1e3f, res.Lq * 1e3f,
           res.saliency, res.axis_rad * 57.29578f);
    printf("  cond_proxy=%.2f  samples=%u\n", res.l_cond, (unsigned)cal.tick);
}

int main(void)
{
    /* IPMSM-like at 30 deg: L0=4m, dL=2m -> L11=5m, L12=1.732m, L22=3m */
    run_case("IPMSM 30deg", 1.0f, 5.0e-3f, 1.732e-3f, 3.0e-3f, 2.0e-3f, 6.0e-3f);
    /* SPMSM: scalar 0.12 mH */
    run_case("SPMSM", 0.05f, 0.12e-3f, 0.0f, 0.12e-3f, 0.12e-3f, 0.12e-3f);
    return 0;
}