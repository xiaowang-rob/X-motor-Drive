#ifndef XDR_STORAGE_H
#define XDR_STORAGE_H
#include "device_status.h"

/* 地址为分区内偏移。write 从 8 字节对齐地址写入，末尾对齐填充为 0xFF。 */
typedef struct {
    bool (*open)(void *dev, uint32_t *size);
    bool (*read)(void *dev, uint32_t addr, uint8_t *data, uint32_t len);
    bool (*write)(void *dev, uint32_t addr, const uint8_t *data, uint32_t len);
    bool (*erase_addr)(void *dev, uint32_t addr, uint32_t len);
} tStorageOps;
typedef struct {
    const tStorageOps *ops;
    void *dev;
} tStorageDevHandle;
typedef struct {
    const tStorageDevHandle *handle;
    eDeviceStatus dstate;
    uint32_t size;
    uint32_t free_addr;   /* 分区内下一次写入的对齐偏移 */
    uint32_t free_offset; /* 最后一条记录末尾的对齐填充字节数 */
} tStorage;

bool storage_init(tStorage *s, const tStorageDevHandle *handle);

bool storage_append(tStorage *s, const uint8_t *data, uint32_t len);
/* 读取最后一次写入末尾的 len 字节。调用方负责验证记录长度与内容。 */
bool storage_read(tStorage *s, uint8_t *data, uint32_t len);
/* 擦除整个分区；追加空间不足时也会执行整区擦除。 */
bool storage_erase(tStorage *s);
#endif
