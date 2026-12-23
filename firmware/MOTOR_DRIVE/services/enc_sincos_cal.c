#include "enc_sincos_cal.h"
#include <math.h>

// Solve A u² + 2B uv + C v² + D u + E v = 1 in the bounding box.
// u is PA6, v is PA7. Complete the square and keep PA7 as the x reference.
static bool solve(tScCal *s) {
    float (*m)[6] = s->normal;
    for (int i = 0; i < 5; ++i) {
        int p = i;
        for (int j = i + 1; j < 5; ++j)
            if (fabsf(m[j][i]) > fabsf(m[p][i])) p = j;
        if (fabsf(m[p][i]) < 0.01f) return false;
        for (int k = i; k < 6; ++k) {
            float tmp = m[i][k];
            m[i][k] = m[p][k];
            m[p][k] = tmp;
        }
        float scale = 1.0f / m[i][i];
        for (int k = i; k < 6; ++k) m[i][k] *= scale;
        for (int j = 0; j < 5; ++j) {
            if (j == i) continue;
            float f = m[j][i];
            for (int k = i; k < 6; ++k) m[j][k] -= f * m[i][k];
        }
    }
    float A = m[0][5], B = m[1][5], C = m[2][5], D = m[3][5], E = m[4][5];
    float det = A*C - B*B;
    if (!(A > 0 && C > 0 && det > 0.5f*A*C)) return false;
    float u = (B*E-C*D)/(2*det), v = (B*D-A*E)/(2*det);
    float k = 1 - 0.5f*(D*u + E*v);
    if (!(fabsf(u) < 0.2f && fabsf(v) < 0.2f && k > 0)) return false;
    float da = 0.5f*(s->hi[0]-s->lo[0]), db = 0.5f*(s->hi[1]-s->lo[1]);
    s->candidate = (tSinCosEncCfg){
        .sin_offset = s->lo[0] + da*(1+u), .cos_offset = s->lo[1] + db*(1+v),
        .sin_gain = sqrtf(A/k)/da, .cos_gain = sqrtf(det/(A*k))/db,
        .cross = B/sqrtf(det)
    };
    return true;
}

static eScStage restart(tScCal *s) {
    s->count = 0;
    return s->stage = SC_COLLECT;
}

eScStage sc_cal_step(tScCal *s, uint16_t a, uint16_t b, tSinCosEncCfg *out) {
    if (s->stage == SC_READY) return SC_READY;
    if (!a || !b || a >= 4095 || b >= 4095) return restart(s);
    if (s->stage == SC_SOLVE) {
        // Bound the work in each recorder tick. Never run in the PWM ISR.
        for (int j = 0; j < 16; ++j) {
            uint16_t *p = s->points[s->count++];
            float u = 2.0f*(p[0]-s->lo[0])/(s->hi[0]-s->lo[0])-1;
            float v = 2.0f*(p[1]-s->lo[1])/(s->hi[1]-s->lo[1])-1;
            float row[] = {u*u, 2*u*v, v*v, u, v, 1};
            for (int h = 0; h < 5; ++h)
                for (int k = 0; k < 6; ++k) s->normal[h][k] += row[h]*row[k];
        }
        if (s->count == SC_FIT_POINTS) {
            if (!solve(s)) return restart(s);
            s->count = s->sectors = 0;
            s->error2 = 0;
            s->stage = SC_VERIFY;
        }
        return s->stage;
    }
    // Do not let a stationary shaft or pauses dominate the fit.
    int da = a-s->last_a, db = b-s->last_b;
    if (s->count && da*da + db*db < 32*32) return s->stage;
    s->last_a = a;
    s->last_b = b;
    if (s->stage == SC_COLLECT) {
        uint16_t *p = s->points[s->count];
        p[0] = a;
        p[1] = b;
        for (int i = 0; i < 2; ++i) {
            if (!s->count || p[i] < s->lo[i]) s->lo[i] = p[i];
            if (!s->count || p[i] > s->hi[i]) s->hi[i] = p[i];
        }
        if (++s->count == SC_FIT_POINTS) {
            for (int i = 0; i < 2; ++i)
                if (s->hi[i]-s->lo[i] < 2*SC_MIN_AMPLITUDE) return restart(s);
            memset(s->normal, 0, sizeof(s->normal));
            s->count = 0;
            s->stage = SC_SOLVE;
        }
        return s->stage;
    }
    float x, y;
    if (!enc_sincos_vector(&s->candidate, a, b, &x, &y)) return restart(s);
    float err = sqrtf(x*x + y*y)-1;
    s->error2 += err*err;
    unsigned bin = (unsigned)((atan2f(y,x)+3.1415927f)*(SC_VERIFY_BINS/6.2831854f));
    s->sectors |= 1U << (bin % SC_VERIFY_BINS);
    ++s->count;
    if (s->count >= 256 && s->sectors == UINT32_MAX) {
        s->rms = sqrtf(s->error2/s->count);
        if (!(s->rms < 0.08f)) return restart(s);
        *out = s->candidate;
        return s->stage = SC_READY;
    }
    if (s->count >= 1024) return restart(s);
    return s->stage;
}
