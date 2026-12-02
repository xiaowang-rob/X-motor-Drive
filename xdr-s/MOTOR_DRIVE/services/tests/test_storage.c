#include "bsp_flash.h"
#include "parameters.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t flash[4096];
static bool fail_write;
static bool legacy_padding;

static bool open_dev(void *dev, uint32_t *size) {
    *size = sizeof(flash);
    return dev != NULL;
}

static bool read_dev(void *dev, uint32_t addr, uint8_t *data, uint32_t len) {
    assert(addr <= sizeof(flash) && len <= sizeof(flash) - addr);
    memcpy(data, (uint8_t *)dev + addr, len);
    return true;
}

static bool write_dev(void *dev, uint32_t addr, const uint8_t *data, uint32_t len) {
    uint8_t *bytes = dev;
    assert((addr & 7U) == 0);
    assert(addr <= sizeof(flash) && len <= sizeof(flash) - addr);
    if (fail_write)
        return false;
    for (uint32_t i = 0; i < len; ++i) {
        assert(bytes[addr + i] == 0xFFU);
        bytes[addr + i] = data[i];
    }
    if (legacy_padding) {
        uint32_t padding = (8U - (len & 7U)) & 7U;
        assert(padding <= sizeof(flash) - addr - len);
        memset(bytes + addr + len, 0xEE, padding);
    }
    return true;
}

static bool erase_dev(void *dev, uint32_t addr, uint32_t len) {
    assert(addr == 0 && len == sizeof(flash));
    memset(dev, 0xFF, len);
    return true;
}

const tStorageDevHandle *Get_ParamPartHandle(void) {
    static const tStorageOps ops = {
        .open = open_dev, .read = read_dev, .write = write_dev, .erase_addr = erase_dev,
    };
    static const tStorageDevHandle handle = {.ops = &ops, .dev = flash};
    return &handle;
}

static void test_storage(void) {
    tStorage storage;
    const uint8_t data[13] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13};
    uint8_t out[sizeof(data)];

    memset(flash, 0xFF, sizeof(flash));
    assert(storage_init(&storage, Get_ParamPartHandle()));
    assert(!storage_read(&storage, out, sizeof(out)));
    assert(storage_append(&storage, data, sizeof(data)));
    assert(storage_init(&storage, Get_ParamPartHandle()));
    assert(storage_read(&storage, out, sizeof(out)));
    assert(memcmp(data, out, sizeof(out)) == 0);
    assert(storage_erase(&storage));
    assert(!storage_read(&storage, out, sizeof(out)));
}

static void test_parameters(void) {
    tParamService param;
    memset(flash, 0xFF, sizeof(flash));

    assert(param_init(&param));
    float default_duty = param.value.fw_duty_threshold;
    float saved_duty = default_duty * 0.5f;
    param.value.fw_duty_threshold = saved_duty;
    legacy_padding = true;
    assert(param_save(&param));
    legacy_padding = false;
    assert(param_init(&param));
    assert(param.value.fw_duty_threshold == saved_duty);

    param.value.fw_duty_threshold = default_duty;
    fail_write = true;
    assert(!param_save(&param));
    fail_write = false;
    assert(param_init(&param));
    assert(param.value.fw_duty_threshold == saved_duty);

    assert(param_reset(&param));
    assert(param_init(&param));
    assert(param.value.fw_duty_threshold == default_duty);
}

int main(void) {
    test_storage();
    test_parameters();
    puts("storage tests passed");
}
