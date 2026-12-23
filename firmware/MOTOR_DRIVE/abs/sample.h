#ifndef __SAMPLE_H
#define __SAMPLE_H

#include "device_status.h"

// Low/high halves are W/U, W/V or V/U. SinCos packs both from ADC1.
typedef enum { PAIR_UW, PAIR_VW, PAIR_UV } tCurrentPair;
typedef enum {
    FRAME_MISSING, FRAME_VALID, FRAME_ERROR, FRAME_LATE, FRAME_DMA,
    FRAME_OVR1, FRAME_OVR2, FRAME_STOPPED, FRAME_TIMEOUT, FRAME_PAIR,
    FRAME_RAIL, FRAME_WINDOW, FRAME_PWM_LATE, FRAME_ZERO
} tFrameStatus;

typedef struct { tFrameStatus status; tCurrentPair pair; uint32_t word; } tCurrentFrame;

static inline tCurrentPair sample_pair(uint8_t sector) {
    if (sector == 1 || sector == 6) return PAIR_VW;
    if (sector == 4 || sector == 5) return PAIR_UV;
    return PAIR_UW;
}

typedef struct {
    bool (*open)(void *handle); // 启动采样前端
    tFrameStatus (*arm)(void *dev, tCurrentPair next);
    bool (*get_vt)(void *handle, float *vbus, uint8_t *temp); // 取 Vbus/温度
} tSampleOps;

// BSP 导出的类型化句柄：操作表 + 驱动实例。
typedef struct {
    const tSampleOps *ops;
    void *dev;
} tSampleDevHandle;

typedef struct {
    const tSampleDevHandle *handle; // 驱动句柄，由 init 注入
    eDeviceStatus dstate;           // 设备状态
    float zero[4]; // First slot W,V and second slot U,V in counts
    uint8_t count[4], zero_mask;
    uint16_t low[4], high[4], noise[4], idle_ticks;
    uint32_t sum[4], errors;
    volatile bool zero_ready;
    volatile bool valid;
    uint8_t misses;
    uint32_t sequence;
    uint32_t raw;
    tCurrentPair pair, scheduled;
    tFrameStatus reason;
    bool was_idle;
    float amps_per_count;

    // 结果缓存（供 FOC 中断读取）
    float cur[3];        // A
    float vbus;          // V
    uint8_t temperature; // 驱动板温度，℃

} tSample;


// 启动对象：显式传入 BSP 导出的类型化句柄；缓冲由调用方提供。
bool sample_init(tSample *s, const tSampleDevHandle *handle);

void sample_update(tSample *s);
tFrameStatus sample_arm(tSample *s, tCurrentPair next);
tFrameStatus sample_capture(tSample *s, tCurrentFrame frame, bool idle);

#endif
