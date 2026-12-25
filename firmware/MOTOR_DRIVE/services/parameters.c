#include "parameters.h"

#include "bsp_flash.h"
#include <stddef.h>
#include <math.h>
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
    float old_margin, unused_delay;
    uint8_t can_rate;
    uint32_t can_id;
    uint8_t can_mode;
    /* 以下字段用于迁移赋值，不属于旧记录。 */
    float fw_duty_threshold;
    float fw_current_ratio;
    uint8_t current_feedforward;
    bool fw_enable;
    float motor_max_current;
    float sincos_cross;
    uint8_t sincos_ratio;
    // Offset placeholders beyond LEGACY_SIZE, never read from the legacy body.
    float motor_ru, motor_rv, motor_rw;
    bool phase_r_enable;
    float boost_ratio, boost_full_speed, boost_exit_speed;
    bool boost_enable;
    float vsched_start, vsched_end, vsched_ratio;
    bool vsched_enable;
    uint8_t ripple_order1;
    int16_t ripple_cos1, ripple_sin1;
    uint8_t ripple_order2;
    int16_t ripple_cos2, ripple_sin2;
    bool ripple_enable;
    float sl_hfi_volt, sl_pol_volt, sl_blend_ratio, sl_hfi_bw, sl_smo_gain;
} tLegacyParameter;

/* Schema 13 layout (before enc_chip merged into eEncList and sl_* params added). */
typedef struct {
    uint8_t motor_type, motor_polepairs;
    float motor_kv, motor_rated_current, motor_rs, motor_ld, motor_lq, motor_psif, motor_ke, motor_j, motor_b;
    float clbw_coef, dclbw, dclkp, dclki, qclbw, qclkp, qclki, cfalpha;
    uint8_t sensorless, rotor_enc, abs_pos_enc;
    float theta_offset;
    bool positive_dir;
    float hfi_smo_threshold;
    uint16_t abi_count;
    float abi_filter;
    uint8_t abi_index;
    float sin_amp, cos_amp, sin_offset, cos_offset, sincos_fl;
    uint8_t enc_chip;
    float vlkp, vlki, velocity_limit;
    uint8_t pos_pidmode;
    float plkp, plki, plkd, plalpha;
    uint8_t pos_limit_mode;
    float pos_min_limit, pos_max_limit;
    float mit_kp, mit_kd, mit_kpmax, mit_kdmax, mit_tmax;
    float fwlkp, fwlki, acceleration_limit, deceleration_limit;
    float undervoltage_threshold, overvoltage_threshold, overtemp_threshold;
    uint8_t can_rate;
    uint32_t can_id;
    uint8_t can_mode;
    float fw_duty_threshold, fw_current_ratio;
    uint8_t current_feedforward;
    bool fw_enable;
    float motor_max_current, sincos_cross;
    uint8_t sincos_ratio;
    float motor_ru, motor_rv, motor_rw;
    bool phase_r_enable;
    float boost_ratio, boost_full_speed, boost_exit_speed;
    bool boost_enable;
    float vsched_start, vsched_end, vsched_ratio;
    bool vsched_enable;
    uint8_t ripple_order1;
    int16_t ripple_cos1, ripple_sin1;
    uint8_t ripple_order2;
    int16_t ripple_cos2, ripple_sin2;
    bool ripple_enable;
} tParamS13;

// A different CRC-covered length prevents old firmware from mistaking
// the shorter S6 layout for the pre-S5 record with two obsolete floats.
typedef struct {
    tParameter value;
    uint32_t schema, end;
} tStoredParameter;
enum {
    OLD_S13 = sizeof(tParamS13) + 2 * sizeof(uint32_t),
    // S12 ended in a bool with three padding bytes, now reused by the map.
    S12_DATA = offsetof(tParamS13, vsched_enable) + sizeof(bool),
    OLD_S12 = ((S12_DATA + 3U) & ~3U) + 2 * sizeof(uint32_t),
    OLD_S11 = offsetof(tParamS13, vsched_start) + 2 * sizeof(uint32_t),
    OLD_S10 = offsetof(tParamS13, boost_ratio) + 2 * sizeof(uint32_t),
    OLD_S9 = offsetof(tParamS13, motor_ru) + 2 * sizeof(uint32_t),
    OLD_S7 = offsetof(tParamS13, sincos_ratio) + 2 * sizeof(uint32_t),
    OLD_S6 = offsetof(tParamS13, sincos_cross) + 2 * sizeof(uint32_t),
    OLD_CAN = offsetof(tParamS13, can_rate) + 2 * sizeof(float),
    OLD_S5 = offsetof(tParamS13, motor_max_current) + 2 * sizeof(float),
    OLD_S4 = offsetof(tParamS13, current_feedforward) + 2 * sizeof(float),
    OLD_BASE = offsetof(tParamS13, fw_duty_threshold) + 2 * sizeof(float),
};
#define PARAM_BLOB_SIZE (sizeof(tParamHdr) + sizeof(tStoredParameter))

// Reuse the two previously zero header words as a sequence and its complement.
// Old records may straddle pages. Preserve the sequence when importing S6.
enum { LEGACY_SIZE = offsetof(tLegacyParameter, fw_duty_threshold) };
typedef union {
    tStoredParameter saved;
    struct { tParamS13 value; uint32_t schema, end; } s13;
    tLegacyParameter legacy;
    uint8_t old[OLD_S5];
} tRecordBody;

static uint8_t migrate_spi_enc(uint8_t enc, uint8_t chip) {
    if (enc != 3U) return enc;
    if (chip == 1U) return ENC_MT6835;
    if (chip == 2U) return ENC_AS5047;
    return ENC_MT6816;
}

static void import_s13(tParameter *dst, const tParamS13 *src) {
    memcpy(dst, src, offsetof(tParameter, vlkp));
    memcpy(&dst->vlkp, &src->vlkp,
           offsetof(tParameter, ripple_enable) + sizeof(bool) - offsetof(tParameter, vlkp));
    dst->rotor_enc = migrate_spi_enc(src->rotor_enc, src->enc_chip);
    dst->abs_pos_enc = migrate_spi_enc(src->abs_pos_enc, src->enc_chip);
    if (!(dst->hfi_smo_threshold > 0.0f))
        dst->hfi_smo_threshold = param_default.hfi_smo_threshold;
}

static bool find_record(tParamService *param, tRecordBody *out, unsigned *size) {
    tStorage *s = &param->storage;
    const tStorageDevHandle *h = s->handle;
    uint32_t used = s->free_addr;
    s->free_addr = s->free_offset = 0;
    *size = 0;
    for (uint32_t at = 0; at + sizeof(tParamHdr) <= used; at += 8U) {
        tParamHdr hdr;
        if (!h->ops->read(h->dev, at, (uint8_t *)&hdr, sizeof hdr)) return false;
        unsigned n = hdr.size;
        bool tagged = n == sizeof(tStoredParameter) || n == OLD_S13 || n == OLD_S12 || n == OLD_S11 || n == OLD_S10 || n == OLD_S9 || n == OLD_S7 || n == OLD_S6;
        if (!tagged && n != OLD_S5 && n != OLD_S4 &&
            n != OLD_BASE && n != LEGACY_SIZE) continue;
        uint32_t seq = hdr.reserved[0];
        if (seq ? (hdr.reserved[1] != ~seq || !tagged) :
                  hdr.reserved[1] != 0) continue;
        if (param->sequence && (!seq || seq - param->sequence >= 0x80000000U)) continue;
        uint32_t end = at + sizeof hdr + n;
        if (end > used) continue;
        tRecordBody body;
        if (!h->ops->read(h->dev, at + sizeof hdr, (uint8_t *)&body, n)) return false;
        if (crc32((const uint8_t *)&body, n) != hdr.crc) continue;
        // Do not read an invalid bool representation via a typed struct.
        unsigned dir = n == LEGACY_SIZE ? offsetof(tLegacyParameter, positive_dir) :
                                          offsetof(tParameter, positive_dir);
        if (((const uint8_t *)&body)[dir] > 1U) continue;
        if (tagged) {
            uint32_t tag[2];
            memcpy(tag, (const uint8_t *)&body + n - sizeof tag, sizeof tag);
            uint32_t schema = n == OLD_S6 ? 6U : n == OLD_S7 ? 7U : 8U;
            if (n == sizeof(tStoredParameter)) {
                if (tag[0] != 14U || tag[1] != 0x5844523EU ||
                    ((const uint8_t *)&body)[offsetof(tParameter,ripple_enable)] > 1U ||
                    ((const uint8_t *)&body)[offsetof(tParameter,vsched_enable)] > 1U ||
                    ((const uint8_t *)&body)[offsetof(tParameter,boost_enable)] > 1U ||
                    ((const uint8_t *)&body)[offsetof(tParameter,fw_enable)] > 1U ||
                    ((const uint8_t *)&body)[offsetof(tParameter,phase_r_enable)] > 1U) continue;
            } else if (n == OLD_S13 || n == OLD_S12 || n == OLD_S11 || n == OLD_S10) {
                unsigned expected = n == OLD_S10 ? 10U : n == OLD_S11 ? 11U : n == OLD_S12 ? 12U : 13U;
                if (tag[0] != expected || tag[1] != 0x58445230U+expected ||
                    (expected == 13U && ((const uint8_t *)&body)[offsetof(tParamS13,ripple_enable)] > 1U) ||
                    (expected >= 12U && ((const uint8_t *)&body)[offsetof(tParamS13,vsched_enable)] > 1U) ||
                    (n != OLD_S10 && ((const uint8_t *)&body)[offsetof(tParamS13,boost_enable)] > 1U) ||
                    ((const uint8_t *)&body)[offsetof(tParamS13,fw_enable)] > 1U ||
                    ((const uint8_t *)&body)[offsetof(tParamS13,phase_r_enable)] > 1U) continue;
            } else if (tag[0] == schema && tag[1] == 0x58445230U + schema)
                body.s13.value.fw_enable = false; // Never import former padding.
            else if (tag[0] != 9U || tag[1] != 0x58445239U || n == OLD_S7 ||
                     ((const uint8_t *)&body)[offsetof(tParamS13,fw_enable)] > 1U) continue;
        }
        memcpy(out, &body, n);
        *size = n;
        param->sequence = seq;
        s->free_addr = (end + 7U) & ~7U;
        s->free_offset = s->free_addr - end;
        at = s->free_addr - 8U;
    }
    param->recovery_required = used && !*size;
    return true;
}

// Read-only offsets serve every instance. Zero size marks a reserved protocol ID.
typedef struct {
    uint16_t offset, legacy_offset;
    uint8_t type, size;
} tParamField;

#define P_DESC(id, name, type, def) \
    [id] = {offsetof(tParameter, name), offsetof(tLegacyParameter, name), \
            type, sizeof(((tParameter *)0)->name)},
static const tParamField fields[PARAM_NUM] = {PARAM_FIELDS(P_DESC)};
#undef P_DESC

bool param_field_type(eParameter para, eFieldValueType *type) {
    if ((unsigned)para >= PARAM_NUM || !fields[para].size) return false;
    *type = fields[para].type;
    return true;
}

static bool values_finite(const tParamService *param) {
    for (unsigned i = 0; i < PARAM_NUM; ++i) {
        if (fields[i].type != FLD_F32) continue;
        float v;
        memcpy(&v, (const uint8_t *)&param->value + fields[i].offset, sizeof v);
        if (!isfinite(v)) return false;
    }
    return true;
}

bool param_init(tParamService *param) {
    param->pending = false;
    param->sequence = 0;
    param->recovery_required = false;
    bool available = storage_init(&param->storage, Get_ParamPartHandle());

    param->value = param_default; // 唯一默认值来源

    param->legacy_current_pi = false;
    tRecordBody record = {0};
    unsigned len;
    if (!available || !find_record(param, &record, &len)) {
        // Keep USB configuration available. Never erase after a failed scan.
        param->storage.dstate = DEV_RUN_ERROR;
        param->recovery_required = true;
        return true;
    }
    if (!len) return true;
    if (len == sizeof(tStoredParameter)) {
        param->value = record.saved.value;
        if (!values_finite(param)) {
            param->value = param_default;
            param->recovery_required = true;
        }
        return true;
    }
    if (len == OLD_S13 || len == OLD_S12 || len == OLD_S11 || len == OLD_S10 || len == OLD_S9 || len == OLD_S7 || len == OLD_S6) {
        tParamS13 tmp = {0};
        memcpy(&tmp, &record.s13.value, len == OLD_S12 ? S12_DATA : len - 2U * sizeof(uint32_t));
        import_s13(&param->value, &tmp);
        if (!values_finite(param)) {
            param->value = param_default;
            param->recovery_required = true;
        }
        return true;
    }

    float margin;
    if (len != LEGACY_SIZE) {
        tParamS13 tmp = {0};
        const uint8_t *old = record.old;
        memcpy(&tmp, old, offsetof(tParamS13, can_rate));
        memcpy(&margin, old + offsetof(tParamS13, can_rate), sizeof(margin));
        memcpy((uint8_t *)&tmp + offsetof(tParamS13, can_rate),
               old + OLD_CAN, len - OLD_CAN);
        import_s13(&param->value, &tmp);
    } else {
        // Added fields retain their defaults when absent from the old image.
        for (unsigned i = 0; i < PARAM_NUM; ++i) {
            const tParamField *f = &fields[i];
            if (f->size && f->legacy_offset + f->size <= LEGACY_SIZE)
                memcpy((uint8_t *)&param->value + f->offset,
                       (const uint8_t *)&record.legacy + f->legacy_offset, f->size);
        }
        margin = record.legacy.old_margin;
        param->value.rotor_enc = migrate_spi_enc(param->value.rotor_enc, record.legacy.enc_chip);
        param->value.abs_pos_enc = migrate_spi_enc(param->value.abs_pos_enc, record.legacy.enc_chip);
        if (param->value.rotor_enc == 2U)
            param->value.rotor_enc = param_default.rotor_enc;
        if (param->value.abs_pos_enc == 2U)
            param->value.abs_pos_enc = param_default.abs_pos_enc;
    }
    param->value.fw_enable = false;
    // One-time migration preserves the old trip point independently of
    // subsequent edits to rated current.
    param->value.motor_max_current = param->value.motor_rated_current *
        (1.0f + fminf(1.0f, fmaxf(0.01f, margin)));
    if (len == OLD_S5)
        return true;
    // Older normalized gains lack their calibration voltage. Never apply
    // them as volts; app startup retunes from the saved motor parameters.
    param->legacy_current_pi = true;
    param->value.dclkp = param->value.dclki = 0.0f;
    param->value.qclkp = param->value.qclki = 0.0f;
    return true;
}
// 保存参数到存储单元
static bool save_record(tParamService *param, const tParameter *value) {
    struct { tParamHdr hdr; tStoredParameter body; } record = {
        .body = {.value = *value, .schema = 14, .end = 0x5844523EU}
    };
    _Static_assert(sizeof(record) == PARAM_BLOB_SIZE, "S7 record layout");
    tStorage *s = &param->storage;
    const tStorageDevHandle *h = s->handle;
    if (s->dstate != DEV_ONLINE || s->size < 3U * PARAM_PAGE_BYTES ||
        s->size % PARAM_PAGE_BYTES) return false;
    uint32_t seq = param->sequence + 1U;
    if (!seq) seq = 1;
    record.hdr.reserved[0] = seq;
    record.hdr.reserved[1] = ~seq;
    record.hdr.size = sizeof(record.body);
    record.hdr.crc = crc32((const uint8_t *)&record.body, sizeof(record.body));
    const uint8_t *blob = (const uint8_t *)&record;
    uint8_t check[32];

    // Never erase the page containing the last good record. A torn append
    // consumes its slot, even when a retry occurs without a reboot.
    const uint32_t stride = (sizeof record + 7U) & ~7U;
    uint32_t at = s->free_addr;
    uint32_t next_page = at ? ((at - 1U) / PARAM_PAGE_BYTES + 1U) * PARAM_PAGE_BYTES : 0;
    while (at + stride <= next_page) {
        unsigned i = 0;
        while (i < stride) {
            unsigned n = stride - i < sizeof check ? stride - i : sizeof check;
            if (!h->ops->read(h->dev, at + i, check, n)) return false;
            unsigned j = 0;
            while (j < n && check[j] == 0xff) ++j;
            if (j != n) break;
            i += n;
        }
        if (i == stride) break;
        at += stride;
    }
    if (at + stride > next_page) {
        at = next_page % s->size;
        if (!h->ops->erase_addr(h->dev, at, PARAM_PAGE_BYTES)) return false;
    }
    if (!h->ops->write(h->dev, at, blob, sizeof record)) return false;
    for (unsigned i = 0; i < sizeof record; i += sizeof check) {
        unsigned n = sizeof record - i < sizeof check ? sizeof record - i : sizeof check;
        if (!h->ops->read(h->dev, at + i, check, n) || memcmp(blob + i, check, n)) return false;
    }
    param->sequence = seq;
    s->free_addr = at + stride;
    s->free_offset = stride - sizeof record;
    return true;
}
const tParameter *param_defaults(void) { return &param_default; }

bool param_save(tParamService *param) {
    return !param->pending && values_finite(param) && save_record(param, &param->value);
}

bool param_reset(tParamService *param) {
    if (!save_record(param, &param_default))
        return false;
    param->value = param_default;
    param->pending = false;
    param->legacy_current_pi = false;
    return true;
}

bool param_set(tParamService *param, uint8_t port, eParameter para, const uint8_t *value) {
    if (!value || (unsigned)para >= PARAM_NUM || !fields[para].size) return false;
    if (fields[para].type == FLD_BOOL && *value > 1U) return false;
    if (param->pending && param->writer != port) return false;
    if (!param->pending) {
        param->writer = port;
        param->staged = param->value;
        param->pending = true;
    }
    memcpy((uint8_t *)&param->staged + fields[para].offset, value, fields[para].size);
    return true;
}

// Consume once. A rejected application leaves the accepted configuration intact.
bool param_take_candidate(tParamService *param, uint8_t port, tParameter *out) {
    if (!param->pending || param->writer != port) return false;
    *out = param->staged;
    param->pending = false;
    return true;
}

void param_get(const tParamService *param, uint8_t port, eParameter para, uint8_t *value, uint8_t *len) {
    uint8_t n = value && (unsigned)para < PARAM_NUM ? fields[para].size : 0;
    const tParameter *source = param->pending && param->writer == port ? &param->staged : &param->value;
    if (n) memcpy(value, (const uint8_t *)source + fields[para].offset, n);
    if (len) *len = n;
}
