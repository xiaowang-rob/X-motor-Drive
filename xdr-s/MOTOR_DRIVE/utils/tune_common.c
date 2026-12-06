#include "tune_common.h"

#include <float.h>

/* 一维最小二乘模型 y=k*x+b。
 * Welford 中心化递推 Sxx/Sxy/Syy，避免 sum(x²)-sum(x)²/n 大数相消。
 * k=Sxy/Sxx，b=mean_y-k*mean_x，MSE=(Syy-k*Sxy)/n。
 */
void ls1d_accum(tLS1D *a, float x, float y) {
    float dx = x - a->mean_x, dy = y - a->mean_y;
    a->n++;
    a->mean_x += dx / (float) a->n;
    a->mean_y += dy / (float) a->n;
    a->sxx += dx * (x - a->mean_x);
    a->sxy += dx * (y - a->mean_y);
    a->syy += dy * (y - a->mean_y);
}

bool ls1d_fit(const tLS1D *a, float *k, float *b, float *mse) {
    *k = *b = 0.0f;
    *mse = FLT_MAX;
    if (a->n < 10 || !tune_positive(a->sxx))
        return false;
    *k = a->sxy / a->sxx;
    *b = a->mean_y - *k * a->mean_x;
    *mse = fmaxf(0.0f, (a->syy - *k * a->sxy) / (float) a->n);
    return isfinite(*k) && isfinite(*b) && isfinite(a->syy) && isfinite(*mse);
}

/* 双变量带截距模型 y=k1*x1+k2*x2+k3。
 * 中心化后解 2x2 协方差方程；1-rho² 检查回归量共线性，
 * 避免直接对不同量纲的 3x3 正规方程采用绝对主元阈值。
 */
void ls3d_accum(tLS3D *a, float x1, float x2, float y) {
    float d1 = x1 - a->mean_x1, d2 = x2 - a->mean_x2;
    float dy = y - a->mean_y;
    a->n++;
    a->mean_x1 += d1 / (float) a->n;
    a->mean_x2 += d2 / (float) a->n;
    a->mean_y += dy / (float) a->n;
    a->s11 += d1 * (x1 - a->mean_x1);
    a->s12 += d1 * (x2 - a->mean_x2);
    a->s22 += d2 * (x2 - a->mean_x2);
    a->s1y += d1 * (y - a->mean_y);
    a->s2y += d2 * (y - a->mean_y);
    a->syy += dy * (y - a->mean_y);
}

bool ls3d_fit(const tLS3D *a, float *k1, float *k2, float *k3) {
    *k1 = *k2 = *k3 = 0.0f;
    if (a->n < 10 || !tune_positive(a->s11) || !tune_positive(a->s22))
        return false;
    float scale = sqrtf(a->s11) * sqrtf(a->s22);
    float rho = a->s12 / scale, den = 1.0f - rho * rho;
    if (!isfinite(den) || den < 1e-4f)
        return false;
    *k1 = (a->s1y / a->s11 - rho * a->s2y / scale) / den;
    *k2 = (a->s2y / a->s22 - rho * a->s1y / scale) / den;
    *k3 = a->mean_y - *k1 * a->mean_x1 - *k2 * a->mean_x2;
    return isfinite(*k1) && isfinite(*k2) && isfinite(*k3);
}
