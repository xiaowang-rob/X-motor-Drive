// ============================================================
// bus_can.c — CAN 通讯底层驱动（板级，直连 HAL）
//
// 本板为 STM32G474 的 FDCAN2（经典帧模式，见 Core/Src/fdcan.c），
// 与 F4 的 bxCAN（HAL_CAN_*）是不同外设，故本驱动走 FDCAN API。
// 实现 abs/bus_com.h 的 tBusOps；HAL 收帧回调由本驱动定义（本板 CAN
// 只有 FDCAN2 一路）。
// ============================================================
#include "bsp_bus.h"

#include "fdcan.h"
#include "can_id.h"

// ---------- 本板配置 ----------
#define CAN_STD_ID_MASK 0x7FFU // 标准帧 11 位 ID 掩码
#define CAN_REPLY_TTL_MS 10U
#define CAN_FILTER_INDEX 0U    // Core 已配 StdFiltersNbr=1，启用 0 号过滤器

// ---------- 实例 ----------
typedef struct tCanBus {
    FDCAN_HandleTypeDef *hcan; // 外设
    bus_rx_frame_cb rx_cb;     // 收帧回调（由 bus_com 注册）
    void *rx_ctx;              // 回调上下文（bus_com 实例）
    uint32_t sent_ms[3];
    uint32_t cancelling;
} tCanBus;

tCanBus can0 = {
    .hcan = &hfdcan2,
    .rx_cb = NULL,
    .rx_ctx = NULL,
};

// Main loop only. Do not wait for ACK, cancellation or bus recovery.
static bool can_bus_poll(void *dev, tBusStats *stats) {
    tCanBus *can = dev;
    FDCAN_HandleTypeDef *h = can->hcan;
    if (__HAL_FDCAN_GET_FLAG(h, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST)) {
        __HAL_FDCAN_CLEAR_FLAG(h, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
        stats->rx_lost++;
    }
    bool off = (h->Instance->PSR & FDCAN_PSR_BO) != 0U;
    uint32_t pending = h->Instance->TXBRP;
    can->cancelling &= pending;
    if (pending) {
        uint32_t now = HAL_GetTick();
        for (unsigned i = 0; i < 3; i++) {
            uint32_t bit = 1U << i;
            if (!(pending & bit) || (can->cancelling & bit)) continue;
            if ((off || now - can->sent_ms[i] >= CAN_REPLY_TTL_MS) &&
                HAL_FDCAN_AbortTxRequest(h, bit) == HAL_OK) {
                can->cancelling |= bit;
                stats->tx_cancel++;
            }
        }
    }
    // The controller sets INIT on Bus-Off. Clear once and let hardware synchronize.
    if (off && (h->Instance->CCCR & FDCAN_CCCR_INIT))
        CLEAR_BIT(h->Instance->CCCR, FDCAN_CCCR_INIT);
    return !off;
}

static bool can_bus_open(void *dev, uint32_t std_id, uint32_t bitrate);
static bool can_bus_send(void *dev, uint32_t id, const uint8_t *data,
                         uint16_t len);
static void can_bus_set_rx_cb(void *dev, bus_rx_frame_cb cb, void *ctx);

const tBusOps can_bus_ops = {
    .open = can_bus_open,
    .poll = can_bus_poll,
    .send = can_bus_send,
    .set_rx_cb = can_bus_set_rx_cb,
};

const tBusDevHandle CanHandle = {
    .ops = &can_bus_ops,
    .dev = &can0,
};

const tBusDevHandle *Get_CanHandle(void) { return &CanHandle; }
// ---- 收帧中断 ----
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo0ITs) {
    (void)RxFifo0ITs; // HAL 已过滤到 RX FIFO0 新报文

    // 一次中断可能堆积多帧：把 RX FIFO0 取空
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U) {
        // HAL copies up to 64 bytes based on DLC before returning the header.
        uint8_t data[64];
        FDCAN_RxHeaderTypeDef hdr;
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &hdr, data) !=
            HAL_OK)
            break;

        if (can0.rx_cb && hdr.FDFormat == FDCAN_CLASSIC_CAN &&
            hdr.IdType == FDCAN_STANDARD_ID &&
            hdr.RxFrameType == FDCAN_DATA_FRAME && hdr.DataLength <= FDCAN_DLC_BYTES_8) {
            can0.rx_cb(can0.rx_ctx, hdr.Identifier, data, (uint8_t)hdr.DataLength);
        }
    }
}

// 按标准帧 ID 配置过滤器：匹配本机节点和请求方向 → RX FIFO0
static bool can_config_filter(tCanBus *can, uint32_t std_id) {
    if (std_id > CAN_NODE_MASK) return false;
    FDCAN_FilterTypeDef f = {0};
    f.IdType = FDCAN_STANDARD_ID;
    f.FilterIndex = CAN_FILTER_INDEX;
    f.FilterType = FDCAN_FILTER_MASK;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1 = std_id;
    f.FilterID2 = CAN_NODE_MASK | CAN_REPLY_BIT;
    if (HAL_FDCAN_ConfigFilter(can->hcan, &f) != HAL_OK)
        return false;

    // 未匹配报文与远程帧一律不接收

    return HAL_FDCAN_ConfigGlobalFilter(can->hcan,
                                        FDCAN_REJECT,
                                        FDCAN_REJECT,
                                        FDCAN_REJECT_REMOTE,
                                        FDCAN_REJECT_REMOTE) == HAL_OK;
}

// ---- 驱动接口（tBusOps） ----

static bool can_bus_open(void *dev, uint32_t std_id, uint32_t bitrate) {
    tCanBus *can = (tCanBus *)dev;
    if (!can || !can->hcan)
        return false;
    // PCLK1 = 170 MHz, 1 + 26 + 7 time quanta. Configure before filters/start.
    if (bitrate != 1000000U && bitrate != 500000U) return false;
    uint32_t prescaler = bitrate == 500000U ? 10U : 5U;
    if (can->hcan->Init.NominalPrescaler != prescaler) {
        can->hcan->Init.NominalPrescaler = prescaler;
        if (HAL_FDCAN_Init(can->hcan) != HAL_OK) return false;
    }
    if (!can_config_filter(can, std_id))
        return false;
    // FIFO draining must be preemptible by TIM1 (priority 0).
    HAL_NVIC_SetPriority(FDCAN2_IT0_IRQn, 2U, 0U);
    if (HAL_FDCAN_Start(can->hcan) != HAL_OK)
        return false;
    if (HAL_FDCAN_ActivateNotification(
            can->hcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK)
        return false;
    return true;
}

static bool can_bus_send(void *dev, uint32_t id, const uint8_t *data,
                         uint16_t len) {
    tCanBus *can = (tCanBus *)dev;
    if (!can || len > 8U || id > CAN_STD_ID_MASK)
        return false;

    FDCAN_TxHeaderTypeDef hdr = {0};
    hdr.Identifier = id;
    hdr.IdType = FDCAN_STANDARD_ID;
    hdr.TxFrameType = FDCAN_DATA_FRAME;
    hdr.DataLength = (uint32_t)len; // ≤8：DLC 编码即字节数
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    hdr.BitRateSwitch = FDCAN_BRS_OFF;
    hdr.FDFormat = FDCAN_CLASSIC_CAN;
    hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    hdr.MessageMarker = 0U;

    // TX FIFO 满则返回 false，不阻塞控制任务。
    if (HAL_FDCAN_AddMessageToTxFifoQ(can->hcan, &hdr, (uint8_t *)data) != HAL_OK)
        return false;
    uint32_t slot = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(can->hcan);
    can->cancelling &= ~slot;
    can->sent_ms[slot == FDCAN_TX_BUFFER0 ? 0 : slot == FDCAN_TX_BUFFER1 ? 1 : 2] = HAL_GetTick();
    return true;
}

static void can_bus_set_rx_cb(void *dev, bus_rx_frame_cb cb, void *ctx) {
    tCanBus *can = (tCanBus *)dev;
    if (!can)
        return;
    can->rx_cb = cb;
    can->rx_ctx = ctx;
}
