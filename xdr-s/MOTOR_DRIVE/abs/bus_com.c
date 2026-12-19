#include "bus_com.h"

#include "bsp_critical.h"

bool bus_init(tBusDriver *bus, const tBusDevHandle *handle,
              bus_rx_frame_cb receive, void *context) {
    if (!bus || !handle || !handle->ops || !handle->ops->set_rx_cb || !receive)
        return false;
    *bus = (tBusDriver){.handle=handle, .dstate=DEV_OFFLINE,
                        .tstate=DEV_OFFLINE, .rstate=DEV_OFFLINE};
    handle->ops->set_rx_cb(handle->dev, receive, context);
    return true;
}

bool bus_push(tBusDriver *bus, const tBus_Frame *frame, eBusPolicy policy) {
    if (frame->data_len > sizeof(frame->data)) return false;
    if (policy == BUS_RELEASE) {
        bus->head = bus->count = 0;
        bus->releasing = true;
    } else if (bus->releasing || bus->recovering) {
        return false;
    }
    unsigned tail = (bus->head + bus->count) % BUS_RX_SLOTS;
    if (policy == BUS_LATEST && bus->count) {
        tBus_Frame *last = &bus->rx[(tail + BUS_RX_SLOTS - 1U) % BUS_RX_SLOTS];
        if (last->id == frame->id && last->data_len == frame->data_len) {
            *last = *frame;
            return true;
        }
    }
    if (bus->count == BUS_RX_SLOTS) {
        bus->stats.rx_full++;
        bus->rstate = DEV_BUSY;
        return false;
    }
    bus->rx[tail] = *frame;
    bus->count++;
    bus->rstate = DEV_RUNNING;
    return true;
}

bool bus_start(tBusDriver *bus, uint32_t device_id, uint32_t bitrate) {
    if (!bus || !bus->handle->ops || !bus->handle->ops->open)
        return false;

    bus->device_id = device_id;
    if (!bus->handle->ops->open(bus->handle->dev, device_id, bitrate)) {
        bus->dstate = DEV_RUN_ERROR;
        return false;
    }

    bus->dstate = DEV_ONLINE;
    bus->rstate = DEV_ONLINE;
    bus->tstate = DEV_ONLINE;
    return true;
}

void bus_poll(tBusDriver *bus) {
    if (bus->dstate != DEV_ONLINE || !bus->handle->ops->poll) return;
    bool online = bus->handle->ops->poll(bus->handle->dev, &bus->stats);
    bool recovering = !online;
    if (recovering == bus->recovering) return;
    uint32_t token = bsp_critical_enter();
    bus->recovering = recovering;
    if (recovering) {
        bus->stats.bus_off++;
        // Preserve an already received release, discard all other pre-fault commands.
        if (!bus->releasing) bus->count = 0;
    }
    bsp_critical_exit(token);
}

bool bus_send(tBusDriver *bus, const tBus_Frame *frame) {
    if (bus->recovering || !bus->handle->ops->send(
            bus->handle->dev, frame->id, frame->data, frame->data_len)) {
        bus->stats.tx_drop++;
        bus->tstate = DEV_BUSY; // 发送失败一般因邮箱忙
        return false;
    }

    bus->tstate = DEV_RUNNING;
    return true;
}

bool bus_process_frame(tBusDriver *bus, tBus_Frame *frame) {

    uint32_t token = bsp_critical_enter();
    bool ready = bus->count != 0;
    if (ready) {
        *frame = bus->rx[bus->head];
        bus->head = (bus->head + 1U) % BUS_RX_SLOTS;
        bus->count--;
        bus->releasing = false;
    }
    bsp_critical_exit(token);
    return ready;
}
