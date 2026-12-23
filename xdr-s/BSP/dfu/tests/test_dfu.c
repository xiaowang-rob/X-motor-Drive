// Host test from xdr-s. Link the actual DFU callbacks, no USB or flash hardware.
// gcc -std=c11 -IBSP/usb -IMOTOR_DRIVE/abs -I../third_party/tinyusb/src BSP/dfu/tests/test_dfu.c BSP/dfu/bsp_dfu.c -o build/test_dfu
#include "../bsp_dfu.h"
#include "bsp_usb.h"
#include "tusb.h"
#include <assert.h>
#include <stdio.h>

enum { BLOCK = CFG_TUD_DFU_XFER_BUFSIZE, CAP = 2 * BLOCK + 7 };
static uint8_t data[BLOCK], status;
static unsigned written, commits, aborts, replies;
static bool active, mounted = true, started;
static bool fail_begin, fail_write, fail_finish;

bool tud_inited(void) { return started; }
bool tud_mounted(void) { return mounted; }
bool bsp_usb_start(bool dfu) { return started = dfu; }
void bsp_usb_task(void) {}
void tud_dfu_finish_flashing(uint8_t result) { status = result; replies++; }

static bool begin(void *dev) {
    assert(dev == data && !active);
    written = 0;
    active = !fail_begin;
    return active;
}
static bool write_block(void *dev, uint32_t offset, const uint8_t *src, uint16_t len) {
    assert(active && dev == data && src == data && offset == written);
    assert(len && len <= BLOCK && offset + len <= CAP);
    if (fail_write) return false;
    written += len;
    return true;
}
static bool finish(void *dev, uint32_t len) {
    assert(active && dev == data && len == written);
    // The target must reject a truncated image even at a full block boundary.
    if (fail_finish || len != CAP) return false;
    active = false;
    commits++;
    return true;
}
static void cancel(void *dev) {
    assert(dev == data && active);
    active = false;
    aborts++;
}
static void block(unsigned index, unsigned len, unsigned expected) {
    unsigned before = replies;
    tud_dfu_download_cb(0, index, data, len);
    assert(replies == before + 1 && status == expected);
    assert(active == (expected == DFU_STATUS_OK));
}
static void complete(void) {
    unsigned before = commits;
    block(0, BLOCK, DFU_STATUS_OK);
    block(1, BLOCK, DFU_STATUS_OK);
    block(2, 7, DFU_STATUS_OK);
    tud_dfu_manifest_cb(0);
    assert(status == DFU_STATUS_OK && !active && commits == before + 1);
}
int main(void) {
    static const tDfuOps ops = {begin, write_block, finish, cancel};
    static const tDfuDevHandle target = {&ops, data, CAP, 25};
    assert(!bsp_dfu_start(NULL));
    bool ok = bsp_dfu_start(&target);
    assert(ok);
    assert(tud_dfu_get_timeout_cb(0, 0) == 25);
    for (int event = 0; event < 3; event++) {
        for (int count = 1; count <= 3; count++) {
            unsigned before = aborts;
            for (int j = 0; j < count; j++)
                block(j, j == 2 ? 7 : BLOCK, DFU_STATUS_OK);
            if (event == 0) tud_dfu_abort_cb(0);
            if (event == 1) bsp_dfu_usb_reset();
            if (event == 2) {
                mounted = false;
                bsp_dfu_task();
                mounted = true;
            }
            bsp_dfu_usb_reset();
            assert(!active && aborts == before + 1);
            block(1, BLOCK, DFU_STATUS_ERR_ADDRESS);
            complete();
        }
    }
    block(0, 0, DFU_STATUS_ERR_ADDRESS);
    block(0, BLOCK + 1, DFU_STATUS_ERR_ADDRESS);
    block(0, BLOCK, DFU_STATUS_OK);
    block(0, BLOCK, DFU_STATUS_ERR_ADDRESS);
    block(0, 7, DFU_STATUS_OK);
    block(1, 7, DFU_STATUS_ERR_ADDRESS);
    block(0, BLOCK, DFU_STATUS_OK);
    block(1, BLOCK, DFU_STATUS_OK);
    block(2, 8, DFU_STATUS_ERR_ADDRESS);
    fail_begin = true;
    block(0, BLOCK, DFU_STATUS_ERR_ERASE);
    fail_begin = false;
    block(0, BLOCK, DFU_STATUS_OK);
    fail_write = true;
    block(1, BLOCK, DFU_STATUS_ERR_WRITE);
    fail_write = false;
    block(0, BLOCK, DFU_STATUS_OK);
    tud_dfu_manifest_cb(0);
    assert(status == DFU_STATUS_ERR_VERIFY && !active);
    fail_finish = true;
    block(0, BLOCK, DFU_STATUS_OK);
    block(1, BLOCK, DFU_STATUS_OK);
    block(2, 7, DFU_STATUS_OK);
    tud_dfu_manifest_cb(0);
    assert(status == DFU_STATUS_ERR_VERIFY && !active);
    fail_finish = false;
    assert(commits == 9);
    complete();
    printf("DFU host regression: %u commits, %u aborts\n", commits, aborts);
}
