#ifndef __BSP_FLASH_H
#define __BSP_FLASH_H

#include "storage.h"
#define PARAM_PAGE_BYTES 4096U

// ============================================================
//  Flash 介质驱动
//
// 实现 abs/flash.h 的 tFlashOps，并导出驱动实例供装配层挂钩；
// ============================================================

// 驱动实例
const tStorageDevHandle *Get_ParamPartHandle(void);
const tStorageDevHandle *Get_LogPartHandle(void);
// 驱动 ops（abs/flash.h 的 tFlashOps）
extern const tStorageOps fla_mcu_ops;

#endif // __BSP_FLASH_H
