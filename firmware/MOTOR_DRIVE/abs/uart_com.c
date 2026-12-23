#include "uart_com.h"
#include "cmd_list.h"
#include <string.h>

#include "crc.h"

// ============================================================
// uart_com.c — 串行式通信业务对象（abs，纯逻辑）
//
// 驱动只负责"收到字节块就回调"，本层把字节入队并做帧解析：
//   帧格式：[head][id][len][payload...][crc][tail]
//   crc = crc8(id, len, payload...)
// 硬件动作经 ops + handle（装配时挂）直达驱动。
// 帧解析 / 发送缓冲均由调用方提供（见 tUartBuffer）。
// ============================================================

// 收字节回调（中断上下文）：ctx 为 uart_init 时绑定的 tUartDriver 实例
static void uart_on_rx_data(void *ctx, const uint8_t *data, uint16_t len) {
    tUartDriver *uart = (tUartDriver *)ctx;

    if (QUEUE_STATUS_OK !=
        queue_static_enqueue_bulk(&uart->rx_queue, data, len)) {
        uart->rstate = DEV_BUSY; // 队列满：丢弃本次收到的字节
        return;
    }
    uart->rstate = DEV_RUNNING;
}

bool uart_init(tUartDriver *uart, const tUartDevHandle *handle,
               const tUartBuffer *buf) {
    if (!uart || !handle || !handle->ops || !handle->dev)
        return false;
    uart->handle = handle;

    if (!uart || !buf || !uart->handle || !uart->handle->ops)
        return false;
    if (!buf->rx_queue_buf || buf->rx_queue_size == 0U || !buf->frame_buf ||
        !buf->tx_buf)
        return false;

    // 只初始化业务字段；ops / handle 是装配结果，不在本层改动

    uart->pkt_head = UART_PACKET_HEAD;
    uart->pkt_tail = UART_PACKET_TAIL;
    uart->in_frame = false;
    uart->rx_index = 0U;
    uart->frame_buf = buf->frame_buf;
    uart->tx_buf = buf->tx_buf;
    uart->tstate = DEV_OFFLINE;
    uart->rstate = DEV_OFFLINE;

    if (QUEUE_STATUS_OK != queue_static_init(&uart->rx_queue,
                                             buf->rx_queue_buf,
                                             buf->rx_queue_size))
        return false;

    return true;
}

bool uart_start(tUartDriver *uart) {
    if (!uart || !uart->handle || !uart->handle->ops ||
        !uart->handle->ops->open || !uart->handle->ops->set_rx_cb)
        return false;

    if (!uart->handle->ops->open(uart->handle->dev))
        return false;

    // 注册回调并把本实例作为 ctx 回传
    uart->handle->ops->set_rx_cb(uart->handle->dev, uart_on_rx_data, uart);

    uart->tstate = DEV_ONLINE;
    uart->rstate = DEV_ONLINE;
    return true;
}

bool uart_send(tUartDriver *uart, const tUart_Frame *frame) {

    if (frame->data_len > UART_MAX_PKT_SIZE)
        return false;

    // [head][id][len][payload...][crc][tail]
    // 用调用方提供的持久缓冲组帧：DMA 发送期间该缓冲必须保持有效
    uint8_t *tx_buf = uart->tx_buf;
    uint16_t len = frame->data_len;
    uint16_t total = (uint16_t)len + 5U;

    tx_buf[0] = uart->pkt_head;
    tx_buf[1] = frame->id;
    tx_buf[2] = (uint8_t)len;
    memcpy(&tx_buf[3], frame->data, len);
    tx_buf[3U + len] =
        crc8(&tx_buf[1], (uint16_t)(len + 2U)); // id + len + payload
    tx_buf[4U + len] = uart->pkt_tail;

    if (!uart->handle->ops->send(uart->handle->dev, tx_buf, total)) {
        uart->tstate = DEV_BUSY;
        return false;
    }
    uart->tstate = DEV_RUNNING;
    return true;
}

bool uart_process_frame(tUartDriver *uart, tUart_Frame *frame) {

    uint8_t byte;
    while (queue_static_dequeue(&uart->rx_queue, &byte) == QUEUE_STATUS_OK) {
        if (!uart->in_frame) {
            if (byte == uart->pkt_head) {
                uart->in_frame = true;
                uart->rx_index = 0;
            }
            continue;
        }
        // Binary payload and CRC may contain either delimiter. Only check
        // the tail at the exact position specified by the length byte.
        if (uart->rx_index == 1 && byte > UART_MAX_PKT_SIZE) {
            uart->in_frame = byte == uart->pkt_head;
            uart->rx_index = 0;
            continue;
        }
        uint8_t *buf = uart->frame_buf;
        if (uart->rx_index < 2 || uart->rx_index < buf[1] + 3U) {
            buf[uart->rx_index++] = byte;
            continue;
        }
        uart->in_frame = byte == uart->pkt_head;
        uart->rx_index = 0;
        if (byte != uart->pkt_tail || crc8(buf, buf[1] + 2U) != buf[buf[1] + 2U])
            continue;
        frame->id = buf[0];
        frame->data_len = buf[1];
        memcpy(frame->data, buf + 2, frame->data_len);
        uart->rstate = DEV_RUNNING;
        return true;
    }
    return false;
}
