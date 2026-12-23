#ifndef TUNE_COMMON_H
#define TUNE_COMMON_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

// 所有 update: 先采集上一拍指令产生的反馈，再调用，最后施加新的 cmd。
// 终态保持到重新 init；终态指令清零。外部仍须独立执行过流/超速保护。
typedef enum {
    TO_RUNNING,
    TO_DONE,
    TO_DATA_NOISE,
    TO_DATA_INVALID,
    TO_DATA_IMBALANCE,
    TO_TIMEOUT,
    TO_RS_CROSS_CURRENT,
    TO_RS_FIT_RESIDUAL,
    TO_LS_WEAK_SIGNAL,
} eTuneOneState;

/* 中心化在线最小二乘；n 使用 uint32_t，避免高频长窗口溢出。 */
typedef struct {
    float mean_x, mean_y, sxx, sxy, syy;
    uint32_t n;
} tLS1D;
void ls1d_accum(tLS1D *a, float x, float y);
bool ls1d_fit(const tLS1D *a, float *k, float *b, float *mse);

typedef struct {
    float mean_x1, mean_x2, mean_y;
    float s11, s12, s22, s1y, s2y, syy;
    uint32_t n;
} tLS3D;

void ls3d_accum(tLS3D *a, float x1, float x2, float y);
bool ls3d_fit(const tLS3D *a, float *k1, float *k2, float *k3);

static inline bool tune_positive(float x) { return isfinite(x) && x > 0.0f; }

#endif
