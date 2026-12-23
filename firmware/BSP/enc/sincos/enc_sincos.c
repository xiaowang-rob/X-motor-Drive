#include "enc_sincos.h"

#include "bsp_enc_adc.h"
#include "bsp_mcu.h"
#include "bsp_math.h"

static bool sincos_init(void *dev);
static bool sincos_open(void *dev, void *cfg);
static bool sincos_close(void *dev);
static bool sincos_read(void *dev, tEncSample *sample);

typedef struct SINCOS_ENCODER_DEVICE {
    tSinCosEncCfg cfg;
    float angle;
} tSinCosEncDev;

static tSinCosEncDev sincos_enc;

static const tEncoderOps enc_sincos_ops = {
    .init = sincos_init,
    .open = sincos_open,
    .read = sincos_read,
    .close = sincos_close,
};

static const tEncDevHandle s_sincos_handle = {
    .dev = &sincos_enc,
    .ops = &enc_sincos_ops,
};

const tEncDevHandle *Get_EncSinCosHandle(void) { return &s_sincos_handle; }

static bool sincos_init(void *dev) {
    (void)dev;
    // 初始化 adc 硬件链路
    return true;
}

static bool sincos_open(void *dev, void *cfg) {
    if (!dev || !cfg)
        return false;
    tSinCosEncDev *enc = (tSinCosEncDev *)dev;
    tSinCosEncCfg *_cfg = (tSinCosEncCfg *)cfg;
    memcpy(&enc->cfg, _cfg, sizeof(tSinCosEncCfg));

    if (!bsp_enc_adc_sincos_open())
        return false;

    return true;
}

static bool sincos_close(void *dev) {
    if (!dev)
        return false;
    (void)dev;
    return true;
}

static bool sincos_read(void *dev, tEncSample *sample) {
    tSinCosEncDev *enc = (tSinCosEncDev *)dev;

    uint16_t sin_raw, cos_raw;
    if (!bsp_enc_adc_sincos_read(&sin_raw, &cos_raw))
        return false;

    float x, y;
    if (!enc_sincos_vector(&enc->cfg, sin_raw, cos_raw, &x, &y))
        return false;

    enc->angle = MATH_ATAN2(y, x);
    enc->angle = MATH_ANGLE_2PI(enc->angle);

    tEncSample next = {
        .ts_us = bsp_time_us(),
        .raw = ((uint32_t)sin_raw << 16) | cos_raw,
        .angle_kind = BSP_ANGLE_SIGNAL,
        .angle_rad = enc->angle,
    };
    *sample = next;
    return true;
}
