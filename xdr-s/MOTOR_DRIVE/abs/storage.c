#include "storage.h"
#include "crc.h"
#include <string.h>

static bool storage_free_addr(tStorage *s) {
    uint8_t block[64];
    uint32_t end = s->size;

    while (end != 0U) {
        uint32_t len = end < sizeof(block) ? end : sizeof(block);
        uint32_t start = end - len;
        if (!s->handle->ops->read(s->handle->dev, start, block, len))
            return false;

        for (uint32_t i = len; i != 0U; --i) {
            if (block[i - 1U] != 0xFFU) {
                uint32_t used = start + i;
                s->free_addr = (used + 7U) & ~7U;
                s->free_offset = s->free_addr - used;
                return true;
            }
        }
        end = start;
    }

    return true;
}

bool storage_init(tStorage *s, const tStorageDevHandle *handle) {
    if (!s || !handle || !handle->ops || !handle->dev)
        return false;

    memset(s, 0, sizeof(*s));
    s->handle = handle;

    if (!handle->ops->open(handle->dev, &s->size) || !storage_free_addr(s)) {
        s->dstate = DEV_RUN_ERROR;
        return false;
    }

    s->dstate = DEV_ONLINE;
    return true;
}

bool storage_append(tStorage *s, const uint8_t *data, uint32_t len) {
    if (!s || !data || len == 0U || len > s->size)
        return false;

    uint32_t padding = (8U - (len & 7U)) & 7U;
    if (padding > s->size - len)
        return false;

    if (s->free_addr > s->size - len - padding && !storage_erase(s))
        return false;

    if (!s->handle->ops->write(s->handle->dev, s->free_addr, data, len))
        return false;

    s->free_addr += len + padding;
    s->free_offset = padding;
    return true;
}

bool storage_read(tStorage *s, uint8_t *data, uint32_t len) {
    if (!s || !data)
        return false;
    if (s->free_addr - s->free_offset < len)
        return false; // 空
    return s->handle->ops->read(
        s->handle->dev, s->free_addr - s->free_offset - len, data, len);
}

bool storage_erase(tStorage *s) {
    if (!s)
        return false;
    if (!s->handle->ops->erase_addr(s->handle->dev, 0, s->size))
        return false;
    s->free_addr = 0;
    s->free_offset = 0;
    return true;
}
