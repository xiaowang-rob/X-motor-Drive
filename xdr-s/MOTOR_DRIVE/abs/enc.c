// ============================================================
// encoder.c — 编码器业务对象（abs，纯逻辑）
//
// 硬件动作经 ops + handle 直达驱动：enc->ops->read(enc->handle->dev, ...)。
// 型号、外设与 CS 引脚等板级事实不在本层出现。
// ============================================================

#include "enc.h"
#include "string.h"

bool enc_init(tEncoder *enc, const tEncDevHandle *handle, void *cfg) {
    if (!enc || !handle)
        return false;

    enc->handle = handle;

    // 只重置业务字段；ops / handle 是装配结果，不在本层改动
    enc->dstate = DEV_OFFLINE;
    memset(&enc->sample, 0U, sizeof(enc->sample));
    enc->valid_counter = 0U;

    if (!enc->handle->ops->init(enc->handle->dev)) {
        return false;
    }

    if (!enc->handle->ops->open(enc->handle->dev, cfg)) {
        enc->dstate = DEV_RUN_ERROR;
        return false;
    }

    enc->dstate = DEV_ONLINE;
    return true;
}

bool enc_task(tEncoder *enc) {
    tEncSample next = {0};
    bool valid = enc->handle->ops->read(enc->handle->dev, &next);
    // SPI errors count completed failures, never foreground polls while DMA is busy.
    uint32_t failures = next.errors - enc->sample.errors;
    enc->sample.errors = next.errors;
    if (failures) {
        uint32_t score = enc->valid_counter + (failures > 11U ? 11U : failures) * 10U;
        enc->valid_counter = score > ENCODER_VALID_COUNT_MAX ? ENCODER_VALID_COUNT_MAX : score;
        if (enc->valid_counter > ENCODER_ERR_VALID_LIMIT)
            enc->dstate = DEV_RUN_ERROR;
    }
    if (!valid || (enc->sample.referenced && next.ts_us == enc->sample.ts_us))
        return false;
    enc->sample = next;
    if (enc->valid_counter)
        --enc->valid_counter;
    if (enc->valid_counter <= ENCODER_ERR_VALID_LIMIT)
        enc->dstate = DEV_RUNNING;
    return true;
}
