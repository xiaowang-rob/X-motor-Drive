#include "app_cmd.h"
#include "fault_log.h"

#include "cmd_list.h"
#include "payload.h"
#if XDR_PSIF_REPLAY
#include "calibration/mc_psif_replay.h"
#endif

#include "app_main.h"
#include "bsp_config.h"
#include "bsp_critical.h"
#include "bsp_math.h"
#include "bsp_mcu.h"
#include "bsp_pwm.h"

#include <string.h>
#include <math.h>

// ============================================================
// app_cmd.c — 上下位机命令分发与 payload 编解码
//
// 帧格式：[head][id][len][payload][crc8][tail]
// 多字节均为小端。
//
// 参数：类型感知 TLV
//   单读  [id:u8] / 回 [id:u8][raw N]
//   单写  [id:u8][raw N] / 回 [status:u8]
//   全读  回 [start:u8][count:u8][raw...]；count=0 结束
//   全写  [start:u8][count:u8][raw...] / 回 [status:u8]
//
// 数据流：订阅 [count:u8][id...]（count<=3，示波通道）；
// CMD_HEARTBEAT 回固定状态块，请求 0x01 时追加电流、占空比和额定电流。
// ============================================================

#define STREAM_MAX_CHANNELS 3U
#define RL_FEEDBACK_TIMEOUT_MS 1000U

static tCmdValue rx_cmd;

static uint32_t _last_host_ping_ms = 0;
static bool _host_connected = false;
static ePort _host_port;
static bool _cal_pending;
static ePort _cal_port;
static uint8_t _cal_cmd;
static uint32_t _cal_last_ping_ms;
static uint32_t _cal_result_ms;
static eCalibrationResult _cal_result;
static bool _cal_result_ready;

static void calibration_started(ePort port, uint8_t cmd_id) {
    _cal_port = port;
    _cal_cmd = cmd_id;
    _cal_last_ping_ms = bsp_time_ms();
    _cal_result_ready = false;
    _cal_pending = true;
}

static void calibration_abort(const tAppCmdServices *services, eCalibrationResult result) {
    if (_cal_cmd == CMD_OBS_TUNNING)
        em_cal_abort(services->enc, result);
    else
        motor_rl_abort(services->motor, result);
}

static uint8_t _stream_ids[STREAM_MAX_CHANNELS];
static bool _stream_timed, _stream_adc;
static uint32_t _stream_seq;
static uint8_t _stream_count = 0;
static ePort _stream_port = PORT_USB;
static uint32_t _last_stream_ms = 0;
#define STREAM_INTERVAL_MS 1U
// 115200 8N1, up to 26 bytes/frame including timing and UART envelope.
#define TIMED_UART_INTERVAL_MS 4U

static void _reply(const tAppCmdServices *services, ePort port, uint8_t cmd_id, bool ok) {
    uint8_t code = ok ? FB_EXECUTE : FB_FAILURE;
    (void) comm_send_frame(services->comm, port, cmd_id, &code, 1U);
}

static bool _calibration_reply(const tAppCmdServices *services, ePort port,
                               uint8_t cmd_id, eCalibrationResult result) {
    uint8_t payload[] = {result == CAL_OK ? FB_EXECUTE : FB_FAILURE, (uint8_t)result};
    return comm_send_frame(services->comm, port, cmd_id, payload, sizeof(payload));
}

static bool _rl_reply(const tAppCmdServices *services, ePort port, uint8_t cmd_id,
                      eCalibrationResult result, const xmc_result_t *measurement) {
    if (cmd_id != CMD_RL_DIAGNOSTIC)
        return _calibration_reply(services, port, cmd_id, result);

    uint8_t payload[26] = {result == CAL_OK ? FB_EXECUTE : FB_FAILURE, (uint8_t)result};
    if (measurement) {
        payload[2] = 4U | (measurement->r_valid ? 1U : 0U) | (measurement->l0_valid ? 2U : 0U);
        payload[3] = (uint8_t)measurement->r_status;
        payload[4] = (uint8_t)measurement->status;
        payload_put_f32(payload + 5U, measurement->Rs);
        payload_put_f32(payload + 9U, measurement->L0);
        payload_put_f32(payload + 13U, measurement->r_resid);
    }
    if (measurement || result == CAL_OVERCURRENT) {
        const tMotorRl *rl = &services->motor->rl;
        payload[17] = (uint8_t)rl->diagnostic_overcurrent_phase;
        payload_put_f32(payload + 18U, rl->diagnostic_peak);
        payload_put_f32(payload + 22U, rl->diagnostic_limit);
    }
    return comm_send_frame(services->comm, port, cmd_id, payload, sizeof(payload));
}

// 心跳、单读和示波共用观测通道的取值规则。
static void observe_frame(const tAppCmdServices *services, eObsData id,
                          uint8_t *out, uint8_t *len, const tCurrentFrame *snapshot) {
    const tMotorCtrl *motor = services->motor;
    switch (id) {
        case DATA_ADC1_RAW:
        case DATA_ADC2_RAW:
        case DATA_SAMPLE_PAIR:
        case DATA_SAMPLE_ERRORS:
        case DATA_ZERO_NOISE: {
            const tSample *s = &services->gate->sp;
            uint32_t value;
            uint32_t raw = snapshot ? snapshot->word : s->raw;
            if (id == DATA_ADC1_RAW) value = raw & 0xffffU;
            else if (id == DATA_ADC2_RAW) value = raw >> 16;
            else if (id == DATA_SAMPLE_PAIR) value = snapshot ? snapshot->pair : s->pair;
            else if (id == DATA_SAMPLE_ERRORS) value = s->errors;
            else {
                value = 0;
                for (unsigned i = 0; i < 4; ++i)
                    if (s->noise[i] > value) value = s->noise[i];
            }
            payload_put_f32(out, (float)value);
            *len = 4U;
            break;
        }
        case DATA_ENC_RAW_ANGLE:
            payload_put_f32(out, (float)services->enc->raw_sample.angle_rad);
            *len = 4U;
            break;
        case DATA_ENC_PLL_ANGLE:
            payload_put_f32(out, (float)motor->sensor.angle);
            *len = 4U;
            break;
        case DATA_ENC_ERROR:
            payload_put_f32(out, (float)motor->sensor.innovation);
            *len = 4U;
            break;
        case DATA_ENC_INTERVAL_US:
            payload_put_f32(out, (float)services->enc->interval_us);
            *len = 4U;
            break;
        case DATA_ENC_ERRORS:
            payload_put_f32(out, (float)services->enc->enc.sample.errors);
            *len = 4U;
            break;
        case DATA_ENC_AGE_US:
            payload_put_f32(out, (float)bsp_elapsed_us(bsp_time_us(), services->enc->raw_sample.ts_us));
            *len = 4U;
            break;
        case DATA_LIMIT_FLAGS:
            payload_put_f32(out, (float)motor_limit_flags(motor));
            *len = 4U;
            break;
        case DATA_SLOT_MOTION_US:
        case DATA_SLOT_MEASURE_US:
        case DATA_SLOT_CONFIG_US:
        case DATA_SLOT_POSITION_US:
        case DATA_SLOT_VELOCITY_US:
        case DATA_SLOT_FAST_US:
        case DATA_CTRL_MAX_US:
        case DATA_PEAK_MAX_US:
        case DATA_VALLEY_MAX_US: {
            _Static_assert(DATA_SLOT_FAST_US - DATA_SLOT_MOTION_US == MC_SLOT_FAST, "slot IDs");
            uint32_t cycles = id >= DATA_SLOT_MOTION_US && id <= DATA_SLOT_FAST_US ?
                pwm_maxima.slot[id - DATA_SLOT_MOTION_US] :
                id == DATA_CTRL_MAX_US ? pwm_maxima.ctrl :
                id == DATA_PEAK_MAX_US ? pwm_maxima.peak : pwm_maxima.valley;
            payload_put_f32(out, cycles * (1000000.0f / SystemCoreClock));
            *len = 4U;
            break;
        }
        case DATA_CURRENT_SATURATED:
            payload_put_f32(out, motor->ctrl.saturated ? 1.0f : 0.0f);
            *len = 4U;
            break;
        case DATA_VOLTAGE_USE: {
            uint32_t token = bsp_critical_enter();
            tDq duty = motor->ctrl.duty;
            float limit = motor->ctrl.modulation_limit;
            bsp_critical_exit(token);
            payload_put_f32(out, limit > 0 ? 100.0f * MATH_HYPOT(duty.d, duty.q) / limit : 0);
            *len = 4U;
            break;
        }
        case DATA_MOTOR_STATE:
            out[0] = (uint8_t)motor->mode;
            *len = 1U;
            break;
        case DATA_FAULT:
            out[0] = (uint8_t)services->gate->fault;
            *len = 1U;
            break;
        case DATA_CURRENT:
        case DATA_CURRENT_REF:
        case DATA_DUTY: {
            uint32_t token = bsp_critical_enter();
            tDq value = id == DATA_CURRENT ? motor->sensor.i_dq :
                id == DATA_CURRENT_REF ? motor->ctrl.iref :
                (motor->pwm.enabled ? motor->ctrl.duty : (tDq){0});
            bsp_critical_exit(token);
            payload_put_f32(out, MATH_SQRTF(MATH_NORM2(value.d, value.q)));
            *len = 4U;
            break;
        }
        default:
            dm_data_get(services->obs, id, out, len);
            break;
    }
}

static void _observe(const tAppCmdServices *services, eObsData id,
                     uint8_t *out, uint8_t *len) {
    observe_frame(services, id, out, len, NULL);
}

static void _heartbeat_send(const tAppCmdServices *services, ePort port, uint8_t format) {
    uint8_t motor_state, fault;
    float vbus, temp;
    uint8_t len;
    _observe(services, DATA_MOTOR_STATE, &motor_state, &len);
    _observe(services, DATA_FAULT, &fault, &len);
    _observe(services, DATA_VBUS, (uint8_t *)&vbus, &len);
    _observe(services, DATA_DRIVER_TEMP, (uint8_t *)&temp, &len);

    uint8_t payload[19];
    payload_heartbeat(payload, motor_state, fault, vbus, temp);
    len = 6U;
    if (format == 1U || format == 2U) {
        uint8_t field_len;
        _observe(services, DATA_CURRENT, payload + len, &field_len);
        len += field_len;
        _observe(services, DATA_DUTY, payload + len, &field_len);
        len += field_len;
        payload_put_f32(payload + len, services->motor->param.motor_rated_current);
        len += 4U;
        if (format == 2U)
            payload[len++] = motor_limit_flags(services->motor);
    }

    (void)comm_send_frame(services->comm, port, CMD_HEARTBEAT, payload, len);
}

static void _data_stream_send(const tAppCmdServices *services, ePort port) {
    // All observation fields fit in eight bytes, plus count and timed trailer.
    uint8_t payload[1U + STREAM_MAX_CHANNELS * 8U + 8U];
    _Static_assert(sizeof(payload) <= UART_MAX_PKT_SIZE, "stream frame size");
    uint8_t pos = 1U;
    // The two ADC values and channel pair must belong to the same burst.
    tCurrentFrame sample = {0};
    if (_stream_adc) {
        uint32_t token = bsp_critical_enter();
        sample.word = services->gate->sp.raw;
        sample.pair = services->gate->sp.pair;
        bsp_critical_exit(token);
    }
    payload[0] = _stream_count;
    for (uint8_t i = 0U; i < _stream_count; i++) {
        uint8_t n = 0U;

        observe_frame(services, (eObsData) _stream_ids[i], payload + pos, &n, &sample);

        if (n == 0U || n > 8U)
            return;
        pos += n;
    }
    if (_stream_timed) {
        // STM32 little-endian. Count attempts so a failed enqueue leaves a gap.
        memcpy(payload + pos, &_stream_seq, 4U);
        memcpy(payload + pos + 4U, &_last_stream_ms, 4U);
        pos += 8U;
        ++_stream_seq;
    }
    (void) comm_send_frame(services->comm, port, CMD_DATA_STREAM, payload, pos);
}

// 控制配置
static void _config_ctrl(const tAppCmdServices *services, ePort port, const uint8_t *data, uint8_t len) {
    if (len == 0U || len != (data[0] == MOTOR_MIT_MODE ? 8U : 2U)) {
        _reply(services, port, CMD_CTRL_CONFIG, false);
        return;
    }
    tCmdCfg cfg = {0};
    DEPACK_CTRL_MODE_REQUEST(data, cfg.mode);
    switch (cfg.mode) {
        case MOTOR_OPENLOOP:
            DEPACK_CTRL_CONFIG_REQUEST(data, cfg.config.openloop_speed_control);
            break;
        case MOTOR_CURRENT_MODE:
            DEPACK_CTRL_CONFIG_REQUEST(data, cfg.config.torque_control);
            break;
        case MOTOR_SPEED_MODE:
            DEPACK_CTRL_CONFIG_REQUEST(data, cfg.config.fw_enable);
            break;
        case MOTOR_POSITION_MODE:
            DEPACK_CTRL_CONFIG_REQUEST(data, cfg.config.pvt_enable);
            break;
        case MOTOR_MIT_MODE:
            DEPACK_CTRL_CONFIG_MIT_REQUEST(data, cfg.config.mit.kp, cfg.config.mit.kd);
            break;
        default:
            _reply(services, port, CMD_CTRL_CONFIG, false);
            return;
    }
    if ((cfg.mode >= MOTOR_CURRENT_MODE && !em_feedback_ready(services->enc)) ||
        !gd_can_enable(services->gate) || !motor_cmd_cfg(services->motor, &cfg))
        _reply(services, port, CMD_CTRL_CONFIG, false);
}

// ---------------- 控制目标 ----------------
static void _target_openloop(const tAppCmdServices *services, ePort port, const uint8_t *data, uint8_t len) {
    if (len != 6U) {
        _reply(services, port, CMD_OPENLOOP_CTRL, false);
        return;
    }
    rx_cmd.mode = MOTOR_OPENLOOP;
    uint8_t payload_size;
    DEPACK_OPENLOOP_CTRL_REQUEST(
        payload_size, data, rx_cmd.value.openloop.duty, rx_cmd.value.openloop.value);
    if (payload_size != len || !motor_cmd_set(services->motor, &rx_cmd))
        _reply(services, port, CMD_OPENLOOP_CTRL, false);
}

static void _target_current(const tAppCmdServices *services, ePort port, const uint8_t *data, uint8_t len) {
    if (len != 4U) {
        _reply(services, port, CMD_CUR_TAU_CTRL, false);
        return;
    }
    rx_cmd.mode = MOTOR_CURRENT_MODE;
    uint8_t payload_size;
    DEPACK_CUR_TAU_CTRL_REQUEST(payload_size, data, rx_cmd.value.current);
    if (payload_size != len || !motor_cmd_set(services->motor, &rx_cmd))
        _reply(services, port, CMD_CUR_TAU_CTRL, false);
}

static void _target_pid_vel(const tAppCmdServices *services, ePort port, const uint8_t *data, uint8_t len) {
    if (len != 4U) {
        _reply(services, port, CMD_PID_VEL_CTRL, false);
        return;
    }
    rx_cmd.mode = MOTOR_SPEED_MODE;
    uint8_t payload_size;
    DEPACK_PID_VEL_CTRL_REQUEST(payload_size, data, rx_cmd.value.vel);
    if (payload_size != len || !motor_cmd_set(services->motor, &rx_cmd))
        _reply(services, port, CMD_PID_VEL_CTRL, false);
}

static void _target_pid_pos(const tAppCmdServices *services, ePort port, const uint8_t *data, uint8_t len) {
    if (len != 4U) {
        _reply(services, port, CMD_PID_POS_CTRL, false);
        return;
    }
    rx_cmd.mode = MOTOR_POSITION_MODE;
    uint8_t payload_size;
    DEPACK_PID_POS_CTRL_REQUEST(payload_size, data, rx_cmd.value.position.pos);

    if (payload_size != len || !motor_cmd_set(services->motor, &rx_cmd))
        _reply(services, port, CMD_PID_POS_CTRL, false);
}

static void _target_mit_ctrl(const tAppCmdServices *services, ePort port, const uint8_t *data, uint8_t len) {
    if (len != 8U) {
        _reply(services, port, CMD_MIT_CTRL, false);
        return;
    }
    rx_cmd.mode = MOTOR_MIT_MODE;
    uint8_t payload_size;

    DEPACK_MIT_CTRL_REQUEST(payload_size,
                            data,
                            rx_cmd.value.mit.pos,
                            rx_cmd.value.mit.vel,
                            rx_cmd.value.mit.tau_ff);

    if (payload_size != len || !motor_cmd_set(services->motor, &rx_cmd))
        _reply(services, port, CMD_MIT_CTRL, false);
}

// ---------------- 命令分发 ----------------
static void _process_bus_command(const tAppCmdServices *services, ePort port, uint8_t cmd_id,
                                 const uint8_t *data, uint8_t len) {
    uint8_t response[8];

    switch (cmd_id) {
        case CMD_PARAM_READ:
            if (len < 1U) {
                _reply(services, port, cmd_id, false);
                break;
            }
            response[0] = data[0];
            {
                uint8_t n = 0U;
                param_get(services->param, (eParameter) data[0], &response[1], &n);
                (void) comm_send_frame(services->comm, port, cmd_id, response, (uint8_t) (n + 1U));
            }
            break;

        case CMD_DATA_ASK:
            if (len < 1U) {
                _reply(services, port, cmd_id, false);
                break;
            }
            {
                uint8_t n = 0U;
                _observe(services, (eObsData) data[0], response, &n);
                if (n)
                    (void) comm_send_frame(services->comm, port, cmd_id, response, n);
                else
                    _reply(services, port, cmd_id, false);
            }
            break;

        case CMD_SYSTEM_RESET:
            system_reset();
            break;

        case CMD_SET_ZERO_POS:
            motor_zero(services->motor);
            break;
        case CMD_SET_LIMIT_POS:
            _reply(services, port, cmd_id, false);
            break;
        case CMD_CTRL_CONFIG:
            _config_ctrl(services, port, data, len);
            break;
        case CMD_OPENLOOP_CTRL:
            _target_openloop(services, port, data, len);
            break;
        case CMD_CUR_TAU_CTRL:
            _target_current(services, port, data, len);
            break;
        case CMD_PID_VEL_CTRL:
            _target_pid_vel(services, port, data, len);
            break;
        case CMD_PID_POS_CTRL:
            _target_pid_pos(services, port, data, len);
            break;
        case CMD_MIT_CTRL:
            _target_mit_ctrl(services, port, data, len);
            break;

        default:
            _reply(services, port, cmd_id, false);
            break;
    }
}

static void _process_command(const tAppCmdServices *services, ePort port, uint8_t cmd_id, const uint8_t *data,
                             uint8_t len) {
    uint8_t response[UART_MAX_PKT_SIZE];

    switch (cmd_id) {
        case CMD_CONNECT: {
            _host_port = port;
            _host_connected = (len == 0U) || (data[0] != 0U);
            _last_host_ping_ms = bsp_time_ms();
            _stream_count = 0U; // A new session must explicitly subscribe.
            uint32_t fw_version = VERSION_ENCODE(
                FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH);
            uint32_t hw_version_min = VERSION_ENCODE(
                HW_VERSION_MAJOR_MIN, HW_VERSION_MINOR_MIN, HW_VERSION_PATCH_MIN);
            uint32_t hw_version_max = VERSION_ENCODE(
                HW_VERSION_MAJOR_MAX, HW_VERSION_MINOR_MAX, HW_VERSION_PATCH_MAX);

            payload_connect_versions(response, fw_version, hw_version_min, hw_version_max);
            (void)comm_send_frame(services->comm, port, cmd_id, response, CONNECT_RESPONSE_SIZE);
            break;
        }

        case CMD_HEARTBEAT:
            _last_host_ping_ms = bsp_time_ms();
            if (_cal_pending && port == _cal_port)
                _cal_last_ping_ms = _last_host_ping_ms;
            _heartbeat_send(services, port, len == 1U ? data[0] : 0U);
            break;

        case CMD_DATA_STREAM_SET: {
            const bool timed = len >= 2U && len == data[0] + 2U && data[len - 1U] == 0xA1U;
            if (len < 1U || data[0] > STREAM_MAX_CHANNELS ||
                (!timed && len != data[0] + 1U)) {
                _reply(services, port, cmd_id, false);
                break;
            }
            for (uint8_t i = 0U; i < data[0]; ++i) {
                if (data[1U + i] == 0U || data[1U + i] >= DATA_NUM) {
                    _reply(services, port, cmd_id, false);
                    return;
                }
            }
            _stream_timed = timed;
            _stream_seq = 0U;
            _stream_count = data[0];
            _stream_adc = false;
            for (uint8_t i = 0U; i < _stream_count; i++) {
                uint8_t id = data[1U + i];
                _stream_ids[i] = id;
                _stream_adc |= id == DATA_ADC1_RAW || id == DATA_ADC2_RAW || id == DATA_SAMPLE_PAIR;
            }
            _stream_port = port;
            _last_stream_ms = bsp_time_ms();
            _reply(services, port, cmd_id, true);
            break;
        }

        case CMD_PARAM_READ:
            if (len < 1U) {
                _reply(services, port, cmd_id, false);
                break;
            }
            response[0] = data[0];
            {
                uint8_t n = 0U;
                param_get(services->param, (eParameter) data[0], &response[1], &n);
                (void) comm_send_frame(services->comm, port, cmd_id, response, (uint8_t) (n + 1U));
            }
            break;

        case CMD_PARAM_WRITE:
            // payload 0xFF：在空闲状态应用电机控制与保护参数
            if (len == 1U && data[0] == 0xFFU) {
                _reply(services, port, cmd_id, app_main_config());
                break;
            }
            if (len < 2U || data[0] >= PARAM_NUM || !services->param->fields[data[0]].ptr) {
                _reply(services, port, cmd_id, false);
                break;
            }
            {
                const eFieldValueType type = services->param->fields[data[0]].type;
                if (len != 1U + field_value_type_size(type) ||
                    (type == FLD_BOOL && data[1] > 1U) ||
                    (type == FLD_F32 && !isfinite(payload_f32(data + 1)))) {
                    _reply(services, port, cmd_id, false);
                    break;
                }
            }
            if (data[0] == PARAM_CURRENT_FEEDFORWARD && data[1] > CURRENT_FF_FLUX) {
                _reply(services, port, cmd_id, false);
                break;
            }
            if (data[0] == PARAM_CLBW_COEF) {
                if (len != 5U) {
                    _reply(services, port, cmd_id, false);
                    break;
                }
                const float coefficient = payload_f32(data + 1);
                if (!(coefficient > 0.0f && coefficient <= 1.0f)) {
                    _reply(services, port, cmd_id, false);
                    break;
                }
            }
            param_set(services->param, (eParameter) data[0], &data[1]);
            _reply(services, port, cmd_id, true);
            break;

        case CMD_PARAM_SAVE:
        case CMD_PARAM_RELOAD: {
            // Both paths may erase a flash page and stall the control ISR.
            bool released = services->motor->mode == MOTOR_IDLE &&
                            !services->motor->pwm.enabled && !services->gate->enable;
            bool ok = released && (cmd_id == CMD_PARAM_SAVE ?
                (app_config_valid(&services->param->value) &&
                 param_save(services->param)) : param_reset(services->param));
            _reply(services, port, cmd_id, ok);
            break;
        }

        case CMD_DATA_ASK:
            if (len < 1U) {
                _reply(services, port, cmd_id, false);
                break;
            }
            {
                uint8_t n = 0U;
                _observe(services, (eObsData) data[0], response, &n);
                if (n)
                    (void) comm_send_frame(services->comm, port, cmd_id, response, n);
                else
                    _reply(services, port, cmd_id, false);
            }
            break;

        case CMD_SYSTEM_RESET:
            system_reset();
            break;

        case CMD_SET_ZERO_POS:
            motor_zero(services->motor);
            break;
        case CMD_SET_LIMIT_POS:
            _reply(services, port, cmd_id, false);
            break;

        case CMD_ASK_DEVICE_MESSAGE:
            // TODO：将驱动器信息编成文本发送
            break;
        case CMD_CTRL_CONFIG:
            _config_ctrl(services, port, data, len);
            break;
        case CMD_OPENLOOP_CTRL:
            _target_openloop(services, port, data, len);
            break;
        case CMD_CUR_TAU_CTRL:
            _target_current(services, port, data, len);
            break;
        case CMD_PID_VEL_CTRL:
            _target_pid_vel(services, port, data, len);
            break;
        case CMD_PID_POS_CTRL:
            _target_pid_pos(services, port, data, len);
            break;
        case CMD_MIT_CTRL:
            _target_mit_ctrl(services, port, data, len);
            break;

        case CMD_RL_TUNNING:
        case CMD_RL_DIAGNOSTIC: {
            const float current = len == 4U ? payload_f32(data) : 0.0f;
            tMotorRlLimits limits = {
                .min_voltage = services->gate->min_voltage,
                .max_voltage = services->gate->max_voltage,
                .max_current = services->gate->max_current,
            };
            tMotorCtrl *motor = services->motor;
            if (!isfinite(current) || current <= 0.0f ||
                current > motor->param.motor_rated_current || current > limits.max_current) {
                _rl_reply(services, port, cmd_id, CAL_INVALID_REQUEST, NULL);
            } else if (motor->mode != MOTOR_IDLE) {
                _rl_reply(services, port, cmd_id, CAL_BUSY, NULL);
            } else if (!gd_can_enable(services->gate) ||
                       !(cmd_id == CMD_RL_DIAGNOSTIC
                         ? motor_rl_diagnostic_start(motor, current, limits)
                         : motor_rl_start(motor, current, limits))) {
                _rl_reply(services, port, cmd_id, CAL_NOT_READY, NULL);
            } else {
                calibration_started(port, cmd_id);
            }
            break;
        }
        case CMD_OBS_TUNNING: {
            eCalibrationResult result = len == 8U ?
                em_cal_start(services->enc, payload_f32(data), payload_f32(data + 4U)) : CAL_INVALID_REQUEST;
            if (result == CAL_OK)
                calibration_started(port, cmd_id);
            else
                _calibration_reply(services, port, cmd_id, result);
            break;
        }
        case CMD_PSIF_TUNNING:
#if XDR_PSIF_BENCH
            if (len >= 2U && data[0] == 0xB6U && port == PORT_USB) {
                eCalibrationResult result = CAL_OK;
                if (data[1] == 1U && len == 2U)
                    result = app_psif_begin(true, 0);
                else if (data[1] == 2U && len == 3U)
                    result = app_psif_begin(false, data[2] == 255U ? -1 : (int)data[2]);
                else if (data[1] == 3U && len == 2U)
                    app_psif_stop();
                else if (data[1] != 0U || len != 2U)
                    result = CAL_INVALID_REQUEST;
                tAppPsifStatus status;
                app_psif_status(&status);
                uint8_t payload[48] = {
                    result == CAL_OK ? FB_EXECUTE : FB_FAILURE, 0xB6U,
                    (uint8_t)result, status.mode, status.state, status.stage, status.windows
                };
                payload[7] = status.reason;
                payload_put_f32(payload + 8, status.psi);
                payload_put_f32(payload + 12, status.iq_request);
                payload_put_f32(payload + 16, status.speed);
                payload_put_f32(payload + 20, (float)status.frames);
                payload_put_f32(payload + 24, (float)status.missed);
                payload_put_f32(payload + 28, status.peak_current);
                payload_put_f32(payload + 32, status.sample_vdc);
                payload_put_f32(payload + 36, status.id_feedback);
                payload_put_f32(payload + 40, status.iq_feedback);
                payload_put_f32(payload + 44, status.start_angle);
                (void)comm_send_frame(services->comm, port, cmd_id, payload, sizeof(payload));
                break;
            }
#endif
#if XDR_PSIF_REPLAY
            if (len >= 2U && data[0] == 0xB5U) {
                if (services->motor->mode != MOTOR_IDLE || services->motor->pwm.enabled) {
                    _calibration_reply(services, port, cmd_id, CAL_INVALID_REQUEST);
                    break;
                }
                static tPsifReplay replay;
                bool ok = true;
                if (data[1] == 0U && len == 3U)
                    psif_replay_reset(&replay, data[2] == 255U ? -1 : (int)data[2]);
                else if (data[1] == 1U && len == 19U)
                    psif_replay_window(&replay, data[2], data[3],
                        (uint16_t)data[4] | (uint16_t)data[5] << 8,
                        (uint32_t)data[6] | (uint32_t)data[7] << 8 |
                        (uint32_t)data[8] << 16 | (uint32_t)data[9] << 24,
                        data[10] == 1U, payload_f32(data + 11U), payload_f32(data + 15U));
                else if (data[1] == 2U && len == 2U)
                    psif_replay_finish(&replay);
                else if (data[1] != 3U || len != 2U)
                    ok = false;
                if (!ok) {
                    _calibration_reply(services, port, cmd_id, CAL_INVALID_REQUEST);
                    break;
                }
                uint8_t response[16] = {
                    FB_EXECUTE, 0xB5U, (uint8_t)replay.status, replay.count
                };
                payload_put_f32(response + 4U, replay.psi_wb);
                payload_put_f32(response + 8U, replay.intercept_v);
                payload_put_f32(response + 12U, replay.mse_v2);
                (void)comm_send_frame(services->comm, port, cmd_id, response, sizeof(response));
                break;
            }
#endif
            _calibration_reply(services, port, cmd_id, CAL_UNSUPPORTED);
            break;
        case CMD_MECH_TUNNING:
        case CMD_PID_TUNNING:
        case CMD_MIT_TUNNING:
            _calibration_reply(services, port, cmd_id, CAL_UNSUPPORTED);
            break;

        default:
            _reply(services, port, cmd_id, false);
            break;
    }
}

static void app_cmd_dispatch(const void *context, ePort port, uint8_t cmd_id,
                             const uint8_t *data, uint8_t len) {
    const tAppCmdServices *services = context;
#if XDR_PSIF_BENCH
    if (app_psif_busy()) {
        if (cmd_id == CMD_DISABLE || cmd_id == CMD_SYSTEM_RESET)
            app_psif_stop();
        else if (cmd_id != CMD_HEARTBEAT && cmd_id != CMD_DATA_ASK &&
                 !(cmd_id == CMD_PSIF_TUNNING && port == PORT_USB && len >= 2U && data[0] == 0xB6U)) {
            _reply(services, port, cmd_id, false);
            return;
        }
    }
#endif
    if (cmd_id >= CMD_RL_TUNNING && cmd_id <= CMD_RL_DIAGNOSTIC &&
        (_cal_pending || port == PORT_CAN)) {
        _rl_reply(services, port, cmd_id, port == PORT_CAN ? CAL_UNSUPPORTED : CAL_BUSY, NULL);
        return;
    }
    if (_cal_pending) {
        switch (cmd_id) {
        case CMD_DISABLE:
        case CMD_SYSTEM_RESET:
            calibration_abort(services, CAL_ABORTED);
            break;
        case CMD_CONNECT:
            if (port == _cal_port && len && data[0] == 0U)
                calibration_abort(services, CAL_ABORTED);
            break;
        case CMD_HEARTBEAT:
        case CMD_DATA_STREAM_SET:
        case CMD_DATA_ASK:
        case CMD_PARAM_READ:
            break;
        default:
            _reply(services, port, cmd_id, false);
            return;
        }
    }
    // All transports share release and fault acknowledgement.
    if (cmd_id == CMD_DISABLE) {
        motor_stop(services->motor);
        _reply(services, port, cmd_id, true);
        return;
    }
    if (cmd_id == CMD_CORE_NRST) {
        bool ok = len == 0U && services->motor->mode == MOTOR_IDLE &&
                  !services->motor->pwm.enabled && !comm_bus_has_error(services->comm) &&
                  (services->gate->fault != FAULT_OBS_RUN || em_feedback_ready(services->enc)) &&
                  gd_clear_fault(services->gate);
        _reply(services, port, cmd_id, ok);
        return;
    }
    if (port == PORT_CAN)
        _process_bus_command(services, port, cmd_id, data, len);
    else
        _process_command(services, port, cmd_id, data, len);
}

void app_cmd_loop_task(const tAppCmdServices *services) {
    if (comm_bus_has_error(services->comm))
        gd_trip(services->gate, FAULT_BUSCOM_RUN);

    comm_loop_task(services->comm, app_cmd_dispatch, services);

    if (_cal_pending) {
        tMotorCtrl *motor = services->motor;
        uint32_t now = bsp_time_ms();
        if (!_cal_result_ready) {
            if (now - _cal_last_ping_ms >= RL_FEEDBACK_TIMEOUT_MS)
                calibration_abort(services, CAL_LINK_TIMEOUT);
            bool finished;
            if (_cal_cmd == CMD_OBS_TUNNING) {
                finished = em_cal_finished(services->enc, &_cal_result);
                if (finished && _cal_result == CAL_OK && !em_cal_apply(services->enc))
                    _cal_result = CAL_APPLY_FAILED;
            } else {
                finished = motor->rl.state != MOTOR_RL_RUNNING;
                if (finished) {
                    _cal_result = motor->rl.result;
                    if (_cal_cmd == CMD_RL_TUNNING && motor->rl.state == MOTOR_RL_DONE &&
                        !motor_rl_apply(motor, &services->param->value))
                        _cal_result = CAL_APPLY_FAILED;
                }
            }
            if (finished) {
                _cal_result_ready = true;
                _cal_result_ms = now;
            }
        }
        const xmc_t *spectral = &motor->rl.spectral;
        const xmc_result_t *measurement = _cal_cmd == CMD_RL_DIAGNOSTIC &&
            xmc_finished(spectral) ? &spectral->res : NULL;
        if (_cal_result_ready &&
            (now - _cal_result_ms >= RL_FEEDBACK_TIMEOUT_MS ||
             _rl_reply(services, _cal_port, _cal_cmd, _cal_result, measurement)))
            _cal_pending = false;
    }

    const uint32_t tick_ms = bsp_time_ms();
    if (_host_connected && tick_ms - _last_host_ping_ms > 1000U) {
        _host_connected = false;
        _stream_count = 0U;
    }

    if (_host_connected) {
        char text[UART_MAX_PKT_SIZE];
        size_t n = fault_log_text(text, sizeof(text));
        if (n && comm_send_frame(services->comm, _host_port, CMD_FAULT_LOG,
                                 (const uint8_t *)text, (uint8_t)n))
            fault_log_sent();
    }

    const uint32_t interval = (_stream_timed && _stream_port == PORT_UART)
        ? TIMED_UART_INTERVAL_MS : STREAM_INTERVAL_MS;
    if (_stream_count > 0U && tick_ms - _last_stream_ms >= interval) {
        _last_stream_ms = tick_ms;
        _data_stream_send(services, _stream_port);
    }
}
