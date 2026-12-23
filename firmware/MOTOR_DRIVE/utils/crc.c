// ============================================================
// crc.c — 校验工具实现（纯 C，无 CMSIS / HAL 依赖）
// ============================================================

#include "crc.h"

// ---- CRC8：poly 0x07，无反射，初值 0 ----
uint8_t crc8(const uint8_t *data, uint16_t len) {
    uint8_t crc = 0U;
    for (uint16_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; b++)
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U)
                                : (uint8_t)(crc << 1);
    }
    return crc;
}

// ---- CRC32：IEEE 802.3（反射，poly 0xEDB88320） ----
// Two nibble lookups per byte keep the parameter checksum table in 64 B of Flash.
static const uint32_t crc32_nibble[16] = {
    0x00000000U, 0x1DB71064U, 0x3B6E20C8U, 0x26D930ACU,
    0x76DC4190U, 0x6B6B51F4U, 0x4DB26158U, 0x5005713CU,
    0xEDB88320U, 0xF00F9344U, 0xD6D6A3E8U, 0xCB61B38CU,
    0x9B64C2B0U, 0x86D3D2D4U, 0xA00AE278U, 0xBDBDF21CU,
};

uint32_t crc32_update(uint32_t crc, const uint8_t *data, uint32_t len) {
    if (!data)
        return crc;
    for (uint32_t i = 0U; i < len; i++) {
        crc ^= data[i];
        crc = crc32_nibble[crc & 15U] ^ (crc >> 4);
        crc = crc32_nibble[crc & 15U] ^ (crc >> 4);
    }
    return crc;
}

uint32_t crc32(const uint8_t *data, uint32_t len) {
    return crc32_update(0xFFFFFFFFU, data, len) ^ 0xFFFFFFFFU;
}
