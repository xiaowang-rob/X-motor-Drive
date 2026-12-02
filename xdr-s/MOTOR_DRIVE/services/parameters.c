#include "parameters.h"

#include "bsp_flash.h"
#include <stddef.h>
#include <string.h>

#include "crc.h" // crc32（参数持久化校验）

// ============================================================
// ★ 唯一参数定义处
//   X(枚举 id, 结构体字段, 类型, 默认值)
//   - id 直接用 protocol.h 的 eParameter 名 → 与协议强绑定
// ============================================================

// ---- 默认值----
static const tParameter param_default = {
#define P_DEF(id, field, type, def) .field = def,
    PARAM_FIELDS(P_DEF)
#undef P_DEF
};

typedef struct {
    /* 保留记录头布局，兼容旧版参数分区。 */
    uint32_t reserved[2];
    uint16_t size;
    uint32_t crc;
} tParamHdr;

/* Hall 和独立轨迹规划仍存在时的持久化布局。 */
typedef struct
{
    uint8_t motor_type;
    uint8_t motor_polepairs;
    float motor_kv;
    float motor_rated_current;
    float motor_rs;
    float motor_ld;
    float motor_lq;
    float motor_psif;
    float motor_ke;
    float motor_j;
    float motor_b;
    float clbw_coef;
    float dclbw;
    float dclkp;
    float dclki;
    float qclbw;
    float qclkp;
    float qclki;
    float cfalpha;
    uint8_t sensorless;
    uint8_t rotor_enc;
    uint8_t abs_pos_enc;
    float theta_offset;
    bool positive_dir;
    float hfi_smo_threshold;
    uint16_t hall_psc;
    float hall_filter;
    uint8_t hall_table_0;
    uint8_t hall_table_1;
    uint8_t hall_table_2;
    uint8_t hall_table_3;
    uint8_t hall_table_4;
    uint8_t hall_table_5;
    uint16_t abi_count;
    float abi_filter;
    uint8_t abi_index;
    float sin_amp;
    float cos_amp;
    float sin_offset;
    float cos_offset;
    float sincos_fl;
    uint8_t enc_chip;
    float vlkp;
    float vlki;
    float velocity_limit;
    uint8_t pos_pidmode;
    float plkp;
    float plki;
    float plkd;
    float plalpha;
    uint8_t pos_limit_mode;
    float pos_min_limit;
    float pos_max_limit;
    float mit_kp;
    float mit_kd;
    float mit_kpmax;
    float mit_kdmax;
    float mit_tmax;
    float fwlkp;
    float fwlki;
    uint8_t traj_mode;
    float acceleration_limit;
    float deceleration_limit;
    float traj_limit_d3;
    float traj_tolerance;
    float undervoltage_threshold;
    float overvoltage_threshold;
    float overtemp_threshold;
    float pro_tolerance;
    float pro_tolerance_time_ms;
    uint8_t can_rate;
    uint32_t can_id;
    uint8_t can_mode;
    /* 以下字段用于迁移赋值，不属于旧记录。 */
    float fw_duty_threshold;
    float fw_current_ratio;
} tLegacyParameter;

#define PARAM_BLOB_SIZE (sizeof(tParamHdr) + sizeof(tParameter))

static bool param_read_record(tStorage *storage, void *value, uint16_t size) {
    uint32_t len = sizeof(tParamHdr) + size;
    uint32_t padding = (8U - (len & 7U)) & 7U;
    uint8_t blob[len + padding];
    tParamHdr hdr;

    if (!storage_read(storage, blob, len))
        return false;
    memcpy(&hdr, blob, sizeof(hdr));
    if (hdr.size != size || crc32(blob + sizeof(hdr), size) != hdr.crc) {
        /* 旧版 Flash 驱动以 0xEE 填充对齐尾部。 */
        if (padding == 0U || !storage_read(storage, blob, len + padding))
            return false;
        for (uint32_t i = len; i < len + padding; ++i) {
            if (blob[i] != 0xEEU)
                return false;
        }
        memcpy(&hdr, blob, sizeof(hdr));
        if (hdr.size != size || crc32(blob + sizeof(hdr), size) != hdr.crc)
            return false;
    }

    memcpy(value, blob + sizeof(hdr), size);
    return true;
}

uint8_t field_read_raw(const tField *f, uint8_t *dst) {
    if (!f || !f->ptr || !dst)
        return 0U;

    uint8_t n = field_value_type_size(f->type);
    memcpy(dst, f->ptr, n);
    return n;
}

bool field_write_raw(const tField *f, const uint8_t *src) {
    if (!f || !f->ptr || !src)
        return false;

    memcpy(f->ptr, src, field_value_type_size(f->type));
    return true;
}

// 参数服务初始化 注册存储单元 读出上次数值
bool param_init(tParamService *param) {
    if (!storage_init(&param->storage, Get_ParamPartHandle()))
        return false;

    memset(param->fields, 0, sizeof(param->fields));

#define P_DESC(id, field, type, def) \
    param->fields[id] = (tField){&param->value.field, type, (def)};
    PARAM_FIELDS(P_DESC)
#undef P_DESC
    param->value = param_default; // 唯一默认值来源

    /* 弱磁参数追加在结构末尾，上一版记录可直接覆盖公共前缀。 */
    if (!param_read_record(&param->storage, &param->value, sizeof(tParameter)) &&
        !param_read_record(&param->storage, &param->value,
                           offsetof(tParameter, fw_duty_threshold))) {
        tLegacyParameter legacy = {
            .fw_duty_threshold = param_default.fw_duty_threshold,
            .fw_current_ratio = param_default.fw_current_ratio,
        };
        if (param_read_record(&param->storage, &legacy,
                              offsetof(tLegacyParameter, fw_duty_threshold))) {
#define P_MIGRATE(id, field, type, def) param->value.field = legacy.field;
            PARAM_FIELDS(P_MIGRATE)
#undef P_MIGRATE
            const uint8_t legacy_hall = 2U;
            if (param->value.rotor_enc == legacy_hall)
                param->value.rotor_enc = param_default.rotor_enc;
            if (param->value.abs_pos_enc == legacy_hall)
                param->value.abs_pos_enc = param_default.abs_pos_enc;
        }
    }
    return true;
}
// 保存参数到存储单元
bool param_save(tParamService *param) {
    uint8_t blob[PARAM_BLOB_SIZE];
    tParamHdr hdr = {
        .size = (uint16_t)sizeof(tParameter),
        .crc = crc32((const uint8_t *)&param->value, (uint32_t)sizeof(tParameter)),
    };
    memcpy(blob, &hdr, sizeof(hdr));
    memcpy(blob + sizeof(hdr), &param->value, sizeof(tParameter));

    return storage_append(&param->storage, blob, PARAM_BLOB_SIZE);
}
// 重置参数到默认值
bool param_reset(tParamService *param) {
    param->value = param_default;
    return param_save(param);
}

// ---- 参数读写（走 field 引擎）----
void param_set(tParamService *param, eParameter para, uint8_t *value) {
    if ((unsigned)para >= PARAM_NUM || !param->fields[para].ptr) {
        // TODO: 协议既有约定：越界 id = "参数应用 "
        return;
    }
    if (!value)
        return;

    field_write_raw(&param->fields[para], value);
}

void param_get(const tParamService *param, eParameter para, uint8_t *value, uint8_t *len) {
    if ((unsigned)para >= PARAM_NUM || !param->fields[para].ptr || !value) {
        if (len)
            *len = 0U;
        return;
    }

    uint8_t n = field_read_raw(&param->fields[para], value);
    if (len)
        *len = n;
}
