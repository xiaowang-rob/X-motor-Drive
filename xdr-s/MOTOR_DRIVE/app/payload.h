/* APP 命令的 payload 编解码，手工维护；不由 YAML 生成。
 * 多字节均为小端，宏返回固定 payload 长度，由调用方校验接收长度。
 * 参数、观测数据流等动态 payload 仍在对应业务 handler 中处理。 */
#ifndef APP_PAYLOAD_H
#define APP_PAYLOAD_H

#include <stdbool.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "cmd_list.h"
#include "data_list.h"

/* 基础读写避免未对齐访问，不依赖结构体布局。 */
static inline uint16_t payload_u16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t payload_u24(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}

static inline uint32_t payload_u32(const uint8_t *p) {
    return payload_u24(p) | ((uint32_t)p[3] << 24);
}

static inline int32_t payload_i24(const uint8_t *p) {
    uint32_t raw = payload_u24(p);
    return (raw & 0x800000U) ? (int32_t)raw - 0x1000000 : (int32_t)raw;
}

static inline int32_t payload_i16(const uint8_t *p) {
    uint16_t raw = payload_u16(p);
    return (raw & 0x8000U) ? (int32_t)raw - 0x10000 : (int32_t)raw;
}

static inline float payload_f32(const uint8_t *p) {
    uint32_t raw = payload_u32(p);
    float value;
    memcpy(&value, &raw, sizeof(value));
    return value;
}

static inline void payload_put_u32(uint8_t *p, uint32_t value) {
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
    p[3] = (uint8_t)(value >> 24);
}

static inline void payload_put_f32(uint8_t *out, float value) {
    uint32_t raw;
    memcpy(&raw, &value, sizeof(raw));
    payload_put_u32(out, raw);
}

static inline int payload_i4(uint8_t nibble) {
    int raw = nibble & 0x0F;
    return (raw & 8) ? raw - 16 : raw;
}

#define ENPACK_FEEDBACK(_out_length, _packet, _success)                        \
    do {                                                                       \
        ((uint8_t *)(_packet))[0] = (_success) ? FB_EXECUTE : FB_FAILURE;      \
        (_out_length) = 1;                                                     \
    } while (0)

/* 心跳：[state:u8][fault:u8][vbus:u16 / 2^8][driver_temp:u8][motor_temp:u8] */
// 饱和后再转换，避免负温度、异常采样和 NaN 触发越界转换。
static inline uint16_t payload_status_unsigned(float value, float scale, uint16_t limit) {
    const float scaled = value * scale;
    if (!(scaled > 0.0f))
        return 0U;
    if (scaled >= (float)limit)
        return limit;
    return (uint16_t)(scaled + 0.5f);
}

// Reserve the most negative code for invalid or out-of-range samples.
static inline int32_t payload_status_fixed(float value, float scale, int32_t limit) {
    // Check in input units. The nearest float to 8388.607 rad scales to 8388607.5.
    float bound = (float)limit / scale;
    if (!(value >= -bound && value <= bound)) return -limit - 1;
    float scaled = value * scale;
    if (scaled >= limit) return limit;
    if (scaled <= -limit) return -limit;
    int32_t whole = (int32_t)scaled;
    float fraction = scaled - (float)whole;
    return whole + (fraction >= 0.5f) - (fraction <= -0.5f);
}

static inline void payload_can_status(uint8_t out[8], float pos, float vel, float iq, uint8_t fault) {
    uint32_t p = (uint32_t)payload_status_fixed(pos, 1000.f, 8388607);
    uint16_t v = (uint16_t)payload_status_fixed(vel, 10.f, 32767);
    uint16_t i = (uint16_t)payload_status_fixed(iq, 500.f, 32767);
    out[0] = (uint8_t)p;
    out[1] = (uint8_t)(p >> 8);
    out[2] = (uint8_t)(p >> 16);
    out[3] = (uint8_t)v;
    out[4] = (uint8_t)(v >> 8);
    out[5] = (uint8_t)i;
    out[6] = (uint8_t)(i >> 8);
    out[7] = fault;
}

static inline void payload_heartbeat(uint8_t *out, uint8_t state, uint8_t fault,
                                     float vbus, float driver_temp) {
    const uint16_t voltage = payload_status_unsigned(vbus, 256.0f, UINT16_MAX);
    out[0] = state;
    out[1] = fault;
    out[2] = (uint8_t)voltage;
    out[3] = (uint8_t)(voltage >> 8);
    out[4] = (uint8_t)payload_status_unsigned(driver_temp, 1.0f, UINT8_MAX);
    out[5] = 0U; // 保留历史电机温度位
}

#define CONNECT_RESPONSE_SIZE 12U

static inline void payload_connect_versions(uint8_t *out, uint32_t app,
                                            uint32_t hw_min, uint32_t hw_max) {
    payload_put_u32(out, app);
    payload_put_u32(out + 4U, hw_min);
    payload_put_u32(out + 8U, hw_max);
}

#define DEPACK_CONNECT_REQUEST(_out_length, _packet, _state)                   \
    do {                                                                       \
        (_state) = ((const uint8_t *)(_packet))[0];                            \
        (_out_length) = 1;                                                     \
    } while (0)

/* 校准：RL / Psif 为单个 f32，其余为 [current:f32][velocity:f32]。 */
#define DEPACK_RL_TUNNING_REQUEST(_out_length, _packet, _tune_current)         \
    do {                                                                       \
        (_tune_current) = payload_f32(_packet);                                \
        (_out_length) = 4;                                                     \
    } while (0)

#define DEPACK_PSIF_TUNNING_REQUEST(_out_length, _packet, _tune_vel)           \
    do {                                                                       \
        (_tune_vel) = payload_f32(_packet);                                    \
        (_out_length) = 4;                                                     \
    } while (0)

#define DEPACK_MECH_TUNNING_REQUEST(                                           \
    _out_length, _packet, _tune_current, _tune_vel)                            \
    do {                                                                       \
        const uint8_t *_payload_in = (_packet);                                \
        (_tune_current) = payload_f32(_payload_in);                            \
        (_tune_vel) = payload_f32(_payload_in + 4);                            \
        (_out_length) = 8;                                                     \
    } while (0)

#define DEPACK_OBS_TUNNING_REQUEST(                                            \
    _out_length, _packet, _tune_current, _tune_vel)                            \
    DEPACK_MECH_TUNNING_REQUEST(_out_length, _packet, _tune_current, _tune_vel)
#define DEPACK_PID_TUNNING_REQUEST(                                            \
    _out_length, _packet, _tune_current, _tune_vel)                            \
    DEPACK_MECH_TUNNING_REQUEST(_out_length, _packet, _tune_current, _tune_vel)
#define DEPACK_MIT_TUNNING_REQUEST(                                            \
    _out_length, _packet, _tune_current, _tune_vel)                            \
    DEPACK_MECH_TUNNING_REQUEST(_out_length, _packet, _tune_current, _tune_vel)

#define DEPACK_PARAM_RELOAD_REQUEST(_out_length, _packet, _id)                 \
    do {                                                                       \
        (_id) = ((const uint8_t *)(_packet))[0];                               \
        (_out_length) = 1;                                                     \
    } while (0)
#define DEPACK_PARAM_READ_REQUEST(_out_length, _packet, _id)                   \
    DEPACK_PARAM_RELOAD_REQUEST(_out_length, _packet, _id)
#define DEPACK_DATA_ASK_REQUEST(_out_length, _packet, _id)                     \
    DEPACK_PARAM_RELOAD_REQUEST(_out_length, _packet, _id)

/* 普通模式：[mode:u8][control:u8]；MIT：[mode:u8][scale:u8][kp:u24][kd:u24]。
 */
#define DEPACK_CTRL_MODE_REQUEST(_packet, _mode)                               \
    do {                                                                       \
        uint8_t _payload_mode = ((const uint8_t *)(_packet))[0];               \
        (_mode) = _payload_mode;                                               \
    } while (0)

#define DEPACK_CTRL_CONFIG_REQUEST(_packet, _control)                          \
    do {                                                                       \
        (_control) = ((const uint8_t *)(_packet))[1];                          \
    } while (0)

#define DEPACK_CTRL_CONFIG_MIT_REQUEST(_packet, _kp, _kd)                      \
    do {                                                                       \
        const uint8_t *_payload_in = (_packet);                                \
        int _exp = -(int)_payload_in[1];                                       \
        (_kp) = ldexpf((float)payload_u24(_payload_in + 2), _exp);             \
        (_kd) = ldexpf((float)payload_u24(_payload_in + 5), _exp);             \
    } while (0)

/* 控制目标：开环 [duty:u16 / 2^8][value:f32]，电流/速度/位置各为 f32。 */
#define DEPACK_OPENLOOP_CTRL_REQUEST(_out_length, _packet, _duty, _value)      \
    do {                                                                       \
        const uint8_t *_payload_in = (_packet);                                \
        (_duty) = payload_u16(_payload_in) / 256.0f * 0.01f;                   \
        (_value) = payload_f32(_payload_in + 2);                               \
        (_out_length) = 6;                                                     \
    } while (0)

#define DEPACK_CUR_TAU_CTRL_REQUEST(_out_length, _packet, _value)              \
    do {                                                                       \
        (_value) = payload_f32(_packet);                                       \
        (_out_length) = 4;                                                     \
    } while (0)
#define DEPACK_PID_VEL_CTRL_REQUEST(_out_length, _packet, _velocity)           \
    DEPACK_CUR_TAU_CTRL_REQUEST(_out_length, _packet, _velocity)
#define DEPACK_PID_POS_CTRL_REQUEST(_out_length, _packet, _position)           \
    DEPACK_CUR_TAU_CTRL_REQUEST(_out_length, _packet, _position)

/* MIT：[position:i24 / 2^18][velocity_exp:i4 |
 * torque_exp:i4][velocity:i16][torque:i16] 半字节存负指数，工程值 = raw *
 * 2^(线上指数)。 */
#define DEPACK_MIT_CTRL_REQUEST(                                               \
    _out_length, _packet, _position, _velocity, _torque)                       \
    do {                                                                       \
        const uint8_t *_payload_in = (_packet);                                \
        (_position) = payload_i24(_payload_in) / 262144.0f;                    \
        (_velocity) = ldexpf((float)payload_i16(_payload_in + 4),              \
                             payload_i4(_payload_in[3]));                      \
        (_torque) = ldexpf((float)payload_i16(_payload_in + 6),                \
                           payload_i4(_payload_in[3] >> 4));                   \
        (_out_length) = 8;                                                     \
    } while (0)

#endif
