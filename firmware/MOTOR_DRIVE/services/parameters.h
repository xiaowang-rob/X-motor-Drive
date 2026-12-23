#ifndef __PARAMETERS_H
#define __PARAMETERS_H

#include "parameter_list.h"
#include "storage.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    tParameter value;  // Last accepted RAM configuration.
    tParameter staged;
    bool pending;
    uint8_t writer; // Valid only while pending. Main-loop command dispatch is serialized.
    tStorage storage;
    uint32_t sequence;
    bool recovery_required;
    bool legacy_current_pi;
} tParamService;

// ---- 读写 / 持久化 ----
const tParameter *param_defaults(void);
bool param_field_type(eParameter para, eFieldValueType *type);
bool param_take_candidate(tParamService *param, uint8_t port, tParameter *out);
bool param_set(tParamService *param, uint8_t port, eParameter para, const uint8_t *value);
void param_get(const tParamService *param, uint8_t port, eParameter para, uint8_t *value, uint8_t *len);

bool param_init(tParamService *param);  // 初始化存储单元、读取 、校验
bool param_save(tParamService *param);  // 保存进存储单元
bool param_reset(tParamService *param); // 恢复默认值

#endif // __PARAMETERS_H
