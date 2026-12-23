#ifndef __BUS_COM_H
#define __BUS_COM_H

#include "device_status.h"
#include <stdbool.h>
#include <stdint.h>

#define BUS_RX_SLOTS 16U

typedef struct {
    uint32_t id;
    uint32_t received_ms;
    uint8_t data_len;
    uint8_t data[8];
} tBus_Frame;

typedef enum { BUS_FIFO, BUS_LATEST, BUS_RELEASE } eBusPolicy;

// 收帧回调：驱动在中断上下文调用；ctx 为注册时传入的实例指针
typedef void (*bus_rx_frame_cb)(void *ctx, uint32_t id, const uint8_t *data,
                                uint8_t len);

typedef struct {
    uint32_t bus_off, tx_drop, tx_cancel, rx_lost, timeout;
    volatile uint32_t rx_full; // ISR writer
} tBusStats;

// 驱动接口（板级实现）；handle 为驱动实例
typedef struct {
    bool (*open)(void *dev, uint32_t std_id, uint32_t bitrate); // 配置过滤器并启动总线
    bool (*send)(void *dev, uint32_t id, const uint8_t *data,
                 uint16_t len); // 发送一帧（忙则 false）
    bool (*poll)(void *dev, tBusStats *stats); // true when the controller is online
    void (*set_rx_cb)(void *dev, bus_rx_frame_cb cb,
                      void *ctx); // 注册收帧回调
} tBusOps;
// 驱动句柄：驱动实例 + ops（装配时挂）
typedef struct {
    const tBusOps *ops; // 驱动 ops（装配时挂）
    void *dev;          // 驱动实例（装配时挂）
} tBusDevHandle;

typedef struct {
    const tBusDevHandle *handle; // 驱动句柄
    uint32_t device_id;          // 设备 id
    eDeviceStatus dstate;        // 设备状态
    eDeviceStatus tstate;        // 发送状态
    eDeviceStatus rstate;        // 接收状态
    tBusStats stats;
    volatile bool recovering;
    tBus_Frame rx[BUS_RX_SLOTS];
    volatile uint8_t head, count;
    volatile bool releasing;
} tBusDriver;

bool bus_init(tBusDriver *bus, const tBusDevHandle *handle,
              bus_rx_frame_cb receive, void *context);

// Single ISR producer. The main loop consumes one frame per critical section.
bool bus_push(tBusDriver *bus, const tBus_Frame *frame, eBusPolicy policy);

// 以设备 ID 启动总线（内部调用 ops->open）
bool bus_start(tBusDriver *bus, uint32_t device_id, uint32_t bitrate);

void bus_poll(tBusDriver *bus);

// 发送一帧
bool bus_send(tBusDriver *bus, const tBus_Frame *frame);

// 持续从队列中提取数据帧并返回；没有数据帧则返回false。
bool bus_process_frame(tBusDriver *bus, tBus_Frame *frame);

#endif // __BUS_COM_H
