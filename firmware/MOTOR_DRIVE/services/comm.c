#include "comm.h"

#include "bsp_bus.h"
#include "bsp_mcu.h"
#include "bsp_usb.h"
#include "bsp_uart.h"
#include "bsp_usb_vendor.h"

#include <string.h>

void comm_reply_before_reset(tComm *comm, ePort port, uint8_t cmd_id, uint8_t status) {
    const uint32_t start = bsp_time_ms();
    bool queued = false;
    do {
        if (port == PORT_USB) bsp_usb_task();
        if (!queued) queued = comm_send_frame(comm, port, cmd_id, &status, 1U);
        if (queued && (port == PORT_USB ? bsp_usb_vendor_tx_idle() : bsp_uart_tx_idle()))
            break;
    } while (bsp_time_ms() - start < 150U);
    bsp_usb_prepare_reset();
}

bool comm_send_frame(tComm *comm, ePort port, uint8_t cmd_id, const uint8_t *data,
                     uint8_t len) {
    if (len && !data) return false;
    if (port == PORT_CAN) {
        tBus_Frame frame;
        unsigned code = can_code(cmd_id);
        if (!code || len > sizeof(frame.data) || comm->can.device_id > CAN_NODE_MASK)
            return false;
        frame.id = (code << CAN_CODE_SHIFT) | CAN_REPLY_BIT | comm->can.device_id;
        frame.data_len = len;
        if (len) memcpy(frame.data, data, len);
        return bus_send(&comm->can, &frame);
    } else if (port == PORT_UART) {
        tUart_Frame frame;
        if (len > sizeof(frame.data)) return false;
        frame.id = cmd_id;
        frame.data_len = len;
        if (len && data)
            memcpy(frame.data, data, len);
        return uart_send(&comm->uart, &frame);
    } else {
        return usb_send(&comm->usb, cmd_id, data, len);
    }
}

// 驱动器通讯初始化 USB UART
static void can_receive(void *ctx, uint32_t id, const uint8_t *data, uint8_t len) {
    tComm *comm = ctx;
    if ((id & (CAN_NODE_MASK | CAN_REPLY_BIT)) != comm->can.device_id ||
        len > 8U || (len && !data)) return;
    unsigned cmd = can_command(id >> CAN_CODE_SHIFT);
    if (!cmd) return;

    eBusPolicy policy = BUS_FIFO;
    if (cmd == CMD_DISABLE && !len) policy = BUS_RELEASE;
    else if (comm->can_mode == CAN_SILENCE &&
             ((cmd == CMD_MIT_CTRL && len == 8U) ||
              (cmd == CMD_OPENLOOP_CTRL && len == 6U) ||
              ((cmd == CMD_CUR_TAU_CTRL || cmd == CMD_PID_VEL_CTRL ||
                cmd == CMD_PID_POS_CTRL) && len == 4U)))
        policy = BUS_LATEST;
    tBus_Frame frame = {.id=id, .received_ms=bsp_time_ms(), .data_len=len};
    if (len) memcpy(frame.data, data, len);
    bus_push(&comm->can, &frame, policy);
}

bool comm_init(tComm *comm) {
    // usb 初始化+启动
    const tUsbBuffer usb_buf = {
        .rx_storage = comm->usb_rx,
        .rx_slot_count = COMM_USB_RX_SLOTS,
        .rx_payload_size = COMM_USB_PAYLOAD_SIZE,
    };
    if (!comm->usb.initialized &&
        !usb_init(&comm->usb, Get_USB_VendorHandle(), &usb_buf))
        return false;
    if (!usb_start(&comm->usb))
        return false;

    // uart 初始化+启动
    const tUartBuffer buf = {
        .rx_queue_buf = comm->uart_rx,
        .rx_queue_size = sizeof(comm->uart_rx),
        .frame_buf = comm->uart_frame,
        .tx_buf = comm->uart_tx,
    };
    if (!uart_init(&comm->uart, Get_MCU_UsartHandle(), &buf))
        return false;
    if (!uart_start(&comm->uart))
        return false;
    // 初始化总线通讯
    if (!bus_init(&comm->can, Get_CanHandle(), can_receive, comm)) return false;
    return true;
}


// 电机控制通讯启动 CAN 485
bool comm_motor_start(tComm *comm, tParameter *param) {
    if (!comm_can_valid(param)) return false;
    comm->can_mode = param->can_mode;
    return bus_start(&comm->can, param->can_id,
                     param->can_rate == CAN_RATE_500K ? 500000U : 1000000U);
}

bool comm_bus_has_error(const tComm *comm) {
    return comm->can.dstate == DEV_RUN_ERROR;
}

void comm_loop_task(tComm *comm, tCommFrameHandler on_frame,
                    const void *context) {
    tBus_Frame bus_frame;
    for (unsigned i = 0; i < BUS_RX_SLOTS && bus_process_frame(&comm->can, &bus_frame); i++) {
        comm->can_received_ms = bus_frame.received_ms;
        unsigned cmd = can_command(bus_frame.id >> CAN_CODE_SHIFT);
        on_frame(context, PORT_CAN, (uint8_t)cmd, bus_frame.data, bus_frame.data_len);
    }

    tUart_Frame uart_frame;
    while (uart_process_frame(&comm->uart, &uart_frame)) {
        on_frame(context, PORT_UART, uart_frame.id, uart_frame.data,
                 uart_frame.data_len);
    }

    tUsb_Frame usb_frame = {
        .data = comm->usb_payload,
        .capacity = sizeof(comm->usb_payload),
    };

    while (usb_process_frame(&comm->usb, &usb_frame)) {
        on_frame(context, PORT_USB, usb_frame.id, usb_frame.data,
                 usb_frame.data_len);
    }
}
