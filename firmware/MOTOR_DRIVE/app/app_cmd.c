#include "app_cmd.h"
#include "stream_pair.h"
#include "control_link.h"
#include "gd_modulation.h"
#include "bsp_usb_vendor.h"
#include "fault_log.h"

#include "cmd_list.h"
#include "payload.h"
#if XDR_PSIF_REPLAY
#include "calibration/mc_psif_replay.h"
#endif

#include "app_main.h"
#include "psif_service.h"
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
    if (_cal_cmd == CMD_MECH_TUNNING) {
        motor_stop(services->motor);
        services->motor->sweep.result = result;
    } else if (_cal_cmd == CMD_OBS_TUNNING)
        em_cal_abort(services->enc, result);
    else
        motor_rl_abort(services->motor, result);
}

static uint8_t _stream_ids[STREAM_MAX_CHANNELS];
static bool _stream_timed, _stream_adc, _stream_fast;
static tStreamPair _pair;
_Static_assert(2U * STREAM_RECORD_SIZE + BSP_USB_VENDOR_OVERHEAD <= 64U, "USB FS packet");
static uint32_t _stream_seq;
static uint8_t _stream_count = 0;
static ePort _stream_port = PORT_USB;
static uint32_t _last_stream_ms = 0;
#define STREAM_INTERVAL_MS 1U
// 115200 8N1, up to 26 bytes/frame including timing and UART envelope.
#define TIMED_UART_INTERVAL_MS 4U

static void _reply(const tAppCmdServices *services, ePort port, uint8_t cmd_id, bool ok) {
    if (cmd_id == CMD_PARAM_WRITE && !ok && services->param->writer == port)
        services->param->pending = false;
    uint8_t code = ok ? FB_EXECUTE : FB_FAILURE;
    (void) comm_send_frame(services->comm, port, cmd_id, &code, 1U);
}

static bool _calibration_reply(const tAppCmdServices *services, ePort port,
                               uint8_t cmd_id, eCalibrationResult result) {
    uint8_t payload[5] = {result == CAL_OK ? FB_EXECUTE : FB_FAILURE, (uint8_t)result};
    if (cmd_id == CMD_OBS_TUNNING) {
        const tEncManager *em = services->enc;
        payload[2] = services->motor->param.rotor_enc;
        payload[3] = services->motor->param.motor_polepairs;
        if (result == CAL_OK || result == CAL_ENCODER_POLE_PAIRS)
            payload[4] = em->cal.fitted_ratio;
    }
    return comm_send_frame(services->comm, port, cmd_id, payload, cmd_id == CMD_OBS_TUNNING ? 5U : 2U);
}

static bool _rl_reply(const tAppCmdServices *services, ePort port, uint8_t cmd_id,
                      eCalibrationResult result, const xmc_result_t *measurement) {
    const tPrecisionRl *fit = &services->motor->rl.precision;
    if (port == PORT_USB && cmd_id == CMD_RL_TUNNING && fit->active &&
        (result == CAL_OK || result == CAL_IMBALANCE) && fit->resistance.rs > 0.f) {
        uint8_t detail[14] = {result == CAL_OK ? FB_EXECUTE : FB_FAILURE, (uint8_t)result};
        for (unsigned i=0; i<3; ++i)
            payload_put_f32(detail+2+4*i, fit->resistance.phase[i]);
        return comm_send_frame(services->comm, port, cmd_id, detail, sizeof detail);
    }
    if (cmd_id != CMD_RL_DIAGNOSTIC || port == PORT_CAN)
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

typedef struct {
    tPwmFrame frame;
    bool captured;
} tDutySnapshot;

// 心跳、单读和示波共用观测通道的取值规则。
static void observe_frame(const tAppCmdServices *services, eObsData id,
                          uint8_t *out, uint8_t *len, const tCurrentFrame *snapshot,
                          tDutySnapshot *duty_snapshot) {
    const tMotorCtrl *motor = services->motor;
    // Fast stream validates the PWM epoch after copying instead of masking IRQs.
    const bool optimistic = snapshot && _stream_fast;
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
        case DATA_CAN_BUS_OFF:
            payload_put_f32(out, (float)services->comm->can.stats.bus_off);
            *len = 4U;
            break;
        case DATA_CAN_TX_DROP:
            payload_put_f32(out, (float)services->comm->can.stats.tx_drop);
            *len = 4U;
            break;
        case DATA_CAN_TX_CANCEL:
            payload_put_f32(out, (float)services->comm->can.stats.tx_cancel);
            *len = 4U;
            break;
        case DATA_CAN_RX_LOST:
            payload_put_f32(out, (float)services->comm->can.stats.rx_lost);
            *len = 4U;
            break;
        case DATA_CAN_RX_FULL:
            payload_put_f32(out, (float)services->comm->can.stats.rx_full);
            *len = 4U;
            break;
        case DATA_CAN_TIMEOUT:
            payload_put_f32(out, (float)services->comm->can.stats.timeout);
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
        case DATA_DUTY_U:
        case DATA_DUTY_V:
        case DATA_DUTY_W: {
            const tGateDrv *gd = services->gate;
            // TIM1 谷点锁存后取一次快照，避免同一包三相跨周期。
            if (!duty_snapshot->captured) {
                uint32_t token = bsp_critical_enter();
                if (gd->enable) duty_snapshot->frame = gd->applied;
                bsp_critical_exit(token);
                duty_snapshot->captured = true;
            }
            uint16_t ticks = duty_snapshot->frame.compare[id - DATA_DUTY_U];
            payload_put_f32(out, gd->pwm_arr ? 100.0f * ticks / gd->pwm_arr : 0.0f);
            *len = 4U;
            break;
        }
        case DATA_VOLTAGE_USE:
        case DATA_DUTY: {
            uint32_t token = optimistic ? 0U : bsp_critical_enter();
            tPwm output = motor->pwm;
            float limit = motor->timing.modulation_limit;
            if (!optimistic) bsp_critical_exit(token);
            float duty = gd_command_duty(&output);
            payload_put_f32(out, id == DATA_DUTY ? duty : (limit > 0 ? 100.0f * duty / limit : 0));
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
        case DATA_CURRENT_REF: {
            uint32_t token = optimistic ? 0U : bsp_critical_enter();
            tDq value = id == DATA_CURRENT ? motor->sensor.i_dq : motor->ctrl.iref;
            if (!optimistic) bsp_critical_exit(token);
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
    observe_frame(services, id, out, len, NULL, &(tDutySnapshot){0});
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
    const uint32_t epoch = pwm_timing.control_start;
    __DMB();
    if (_stream_adc && _stream_fast) {
        // The valley ISR can change the pair independently of the peak ISR.
        const volatile tSample *sp = &services->gate->sp;
        sample.word = sp->raw;
        sample.pair = sp->pair;
        if (sample.word != sp->raw || sample.pair != sp->pair) {
            _pair.retry = _pair.can_retry;
            ++_stream_seq;
            return;
        }
    } else if (_stream_adc) {
        uint32_t token = bsp_critical_enter();
        sample.word = services->gate->sp.raw;
        sample.pair = services->gate->sp.pair;
        bsp_critical_exit(token);
    }
    payload[0] = _stream_count;
    tDutySnapshot duty_snapshot = {0};
    for (uint8_t i = 0U; i < _stream_count; i++) {
        uint8_t n = 0U;

        observe_frame(services, (eObsData) _stream_ids[i], payload + pos, &n, &sample, &duty_snapshot);

        if (n == 0U || n > 8U)
            return;
        pos += n;
    }
    if (_stream_fast) {
        __DMB();
        if (epoch != pwm_timing.control_start) {
            _pair.retry = _pair.can_retry;
            ++_stream_seq;
            return;
        }
    }
    if (_stream_timed) {
        // STM32 little-endian. Count attempts so a failed enqueue leaves a gap.
        memcpy(payload + pos, &_stream_seq, 4U);
        memcpy(payload + pos + 4U, &_last_stream_ms, 4U);
        pos += 8U;
        ++_stream_seq;
    }
    if (_stream_fast) {
        uint8_t size = stream_pair_append(&_pair, payload, pos);
        if (size)
            (void)comm_send_frame(services->comm, port, CMD_DATA_STREAM, _pair.bytes, size);
    } else {
        (void)comm_send_frame(services->comm, port, CMD_DATA_STREAM, payload, pos);
    }
}

// 控制配置
// Preserve silent success for USB/UART and high-rate CAN targets.
static tControlLink control;

static void check_control_timeout(const tAppCmdServices *services) {
    if (control_expired(&control, services->motor->mode == MOTOR_IDLE, bsp_time_ms())) {
        if (control.port == PORT_CAN) services->comm->can.stats.timeout++;
        motor_stop(services->motor);
    }
}

static void can_status_reply(const tAppCmdServices *services, uint8_t cmd_id) {
    const tMotorCtrl *m = services->motor;
    uint32_t token = bsp_critical_enter();
    bool valid = m->sensor.encoder_enabled && m->sensor.seeded && em_feedback_ready(services->enc);
    float pos = m->sensor.rotor.pos;
    float vel = m->sensor.rotor.vel;
    uint8_t fault = (uint8_t)services->gate->fault;
    float iq = m->sensor.current_seeded && fault != FAULT_CURRENT_SAMPLE ? m->sensor.i_dq.q : NAN;
    bsp_critical_exit(token);

    uint8_t status[8];
    payload_can_status(status, valid ? pos : NAN, valid ? vel : NAN, iq, fault);
    (void)comm_send_frame(services->comm, PORT_CAN, cmd_id, status, sizeof(status));
}

static void control_result(const tAppCmdServices *services, ePort port, uint8_t cmd, bool ok) {
    if (ok) {
        control.port = port;
        control.active = true;
        control.last_ms = port == PORT_CAN ? services->comm->can_received_ms : bsp_time_ms();
    }
    if (!ok) {
        _reply(services, port, cmd, false);
        return;
    }
    if (port != PORT_CAN || services->comm->can_mode == CAN_SILENCE) return;
    if (services->comm->can_mode == CAN_STATUS_REPLY && cmd != CMD_CTRL_CONFIG)
        can_status_reply(services, cmd);
    else
        _reply(services, port, cmd, true);
}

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
            // Preserve the wire layout. The legacy speed control byte is ignored.
#ifdef XDR_SPEED_ACCEPTANCE
            cfg.speed_current_cap = 2.f;
            cfg.acceleration_cap = 180.f / 14.f;
#endif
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
    const char *reason = NULL;
    const tGateDrv *gate = services->gate;
    if (gate->fault != FAULT_NONE) reason = "ENABLE=FAULT";
    else if (services->motor->mode != MOTOR_IDLE) reason = "ENABLE=BUSY";
    else if (!gd_can_enable(gate))
        reason = gate->sample_ready && gate->Vbus < gate->min_voltage ? "ENABLE=UV" : "ENABLE=GATE";
    else if (cfg.mode >= MOTOR_CURRENT_MODE && !em_feedback_ready(services->enc))
        reason = "ENABLE=ENC";
    else if (!motor_cmd_cfg(services->motor, &cfg)) {
        bool torque = cfg.mode == MOTOR_MIT_MODE ||
                      (cfg.mode == MOTOR_CURRENT_MODE && cfg.config.torque_control);
        reason = torque && !(mc_torque_constant(&services->motor->param) > 0.f) ?
                 "ENABLE=KT" : "ENABLE=CONFIG";
    }
    control_result(services, port, CMD_CTRL_CONFIG, reason == NULL);
    // Preserve the single-byte control NACK. Diagnostics do not latch faults.
    if (reason && port != PORT_CAN)
        (void)comm_send_frame(services->comm, port, CMD_FAULT_LOG,
                              (const uint8_t *)reason, (uint8_t)strlen(reason));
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
    control_result(services, port, CMD_OPENLOOP_CTRL,
                   payload_size == len && motor_cmd_set(services->motor, &rx_cmd));
}

static void _target_current(const tAppCmdServices *services, ePort port, const uint8_t *data, uint8_t len) {
    if (len != 4U) {
        _reply(services, port, CMD_CUR_TAU_CTRL, false);
        return;
    }
    rx_cmd.mode = MOTOR_CURRENT_MODE;
    uint8_t payload_size;
    DEPACK_CUR_TAU_CTRL_REQUEST(payload_size, data, rx_cmd.value.current);
    control_result(services, port, CMD_CUR_TAU_CTRL,
                   payload_size == len && motor_cmd_set(services->motor, &rx_cmd));
}

static void _target_pid_vel(const tAppCmdServices *services, ePort port, const uint8_t *data, uint8_t len) {
    if (len != 4U) {
        _reply(services, port, CMD_PID_VEL_CTRL, false);
        return;
    }
    rx_cmd.mode = MOTOR_SPEED_MODE;
    uint8_t payload_size;
    DEPACK_PID_VEL_CTRL_REQUEST(payload_size, data, rx_cmd.value.vel);
    control_result(services, port, CMD_PID_VEL_CTRL,
                   payload_size == len && motor_cmd_set(services->motor, &rx_cmd));
}

static void _target_pid_pos(const tAppCmdServices *services, ePort port, const uint8_t *data, uint8_t len) {
    if (len != 4U) {
        _reply(services, port, CMD_PID_POS_CTRL, false);
        return;
    }
    rx_cmd.mode = MOTOR_POSITION_MODE;
    uint8_t payload_size;
    DEPACK_PID_POS_CTRL_REQUEST(payload_size, data, rx_cmd.value.position.pos);

    control_result(services, port, CMD_PID_POS_CTRL,
                   payload_size == len && motor_cmd_set(services->motor, &rx_cmd));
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

    control_result(services, port, CMD_MIT_CTRL,
                   payload_size == len && motor_cmd_set(services->motor, &rx_cmd));
}

// ---------------- 命令分发 ----------------
static void _process_command(const tAppCmdServices *services, ePort port, uint8_t cmd_id, const uint8_t *data,
                             uint8_t len) {
    uint8_t response[UART_MAX_PKT_SIZE];

    switch (cmd_id) {
        case CMD_SPEED_RIPPLE: {
            tMotorCtrl *m = services->motor;
            if (len && data[0]>=6U && data[0]<=10U) {
                bool ok=port==PORT_USB && _host_connected && _host_port==port &&
                    (data[0]>=9U || (!services->gate->enable && services->gate->fault==FAULT_NONE &&
                                     !services->param->pending)) && motor_anticog_request(m,data,len);
                response[0]=ok ? FB_EXECUTE : FB_FAILURE;
                response[1]=m->anticog.enabled ? 3 : m->anticog.count;
                memset(response+2,0,8);
                memcpy(response+2,m->anticog.hash,4U*m->anticog.count);
                (void)comm_send_frame(services->comm,port,cmd_id,response,10);
                break;
            }
            if (len==34U && data[0]==5U) {
                bool loaded=port==PORT_USB && _host_connected && _host_port==port &&
                    !services->gate->enable && services->gate->fault==FAULT_NONE &&
                    !services->param->pending && motor_map_block(m,data,len);
                response[0]=loaded ? FB_EXECUTE : FB_FAILURE;
                response[1]=m->sweep.map_blocks;
                memcpy(response+2,&m->sweep.map_hash,4);
                (void)comm_send_frame(services->comm,port,cmd_id,response,6);
                break;
            }
            bool ok = port == PORT_USB && motor_ripple_request(m,data,len);
            response[0] = ok ? FB_EXECUTE : FB_FAILURE;
            response[1] = m->ripple_enabled ? 2 : !!m->ripple_slots[0];
            uint8_t size=m->ripple_slots[20] ? 40 : 20;
            memcpy(response+2,m->ripple_slots,size);
            (void)comm_send_frame(services->comm,port,cmd_id,response,size+2);
            break;
        }
        case CMD_CONNECT: {
            if (port==PORT_USB) services->motor->sweep.map_blocks=0;
            if (services->param->writer == port) services->param->pending = false;
            if (!len || data[0]) {
                _host_port = port;
                _host_connected = true;
                _last_host_ping_ms = bsp_time_ms();
                _stream_count = 0U;
            } else {
                if (_host_port == port) _host_connected = false;
                if (_stream_port == port) _stream_count = 0U;
            }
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

        case CMD_HEARTBEAT: {
            uint32_t now = bsp_time_ms();
            if (_host_port == port) _last_host_ping_ms = now;
            if (_cal_pending && port == _cal_port && now - _cal_last_ping_ms < RL_FEEDBACK_TIMEOUT_MS)
                _cal_last_ping_ms = now;
            control_heartbeat(&control, port, now);
            _heartbeat_send(services, port, len == 1U ? data[0] : 0U);
            break;
        }

        case CMD_DATA_STREAM_SET: {
            const bool extended = len >= 2U && len == data[0] + 2U;
            const bool fast = extended && port == PORT_USB && data[0] && data[len - 1U] == 0xA2U;
            const bool timed = fast || (extended && data[len - 1U] == 0xA1U);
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
            _stream_fast = fast;
            if (fast)
                stream_pair_reset(&_pair, DWT->CYCCNT, SystemCoreClock);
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
                param_get(services->param, port, (eParameter) data[0], &response[1], &n);
                (void) comm_send_frame(services->comm, port, cmd_id, response, (uint8_t) (n + 1U));
            }
            break;

        case CMD_PARAM_WRITE:
            // payload 0xFF：在空闲状态应用电机控制与保护参数
            if (len == 1U && data[0] == 0xFFU) {
                eApplyResult result = app_main_config(port);
                if (result == APPLY_OK) {
                    _reply(services, port, cmd_id, true);
                } else {
                    uint8_t failure[] = {FB_FAILURE, (uint8_t)result};
                    (void)comm_send_frame(services->comm, port, cmd_id, failure, sizeof failure);
                }
                break;
            }
            {
                eFieldValueType type;
                if (len < 2U || !param_field_type((eParameter)data[0], &type) ||
                    len != 1U + field_value_type_size(type) ||
                    (type == FLD_BOOL && data[1] > 1U) ||
                    (type == FLD_F32 && !isfinite(payload_f32(data + 1)))) {
                    _reply(services, port, cmd_id, false);
                    break;
                }
            }
            if ((data[0] == PARAM_CAN_ID && payload_u32(data + 1) > CAN_NODE_MASK) ||
                (data[0] == PARAM_CAN_RATE && data[1] > CAN_RATE_500K) ||
                (data[0] == PARAM_CAN_MODE && data[1] > CAN_STATUS_REPLY)) {
                _reply(services, port, cmd_id, false);
                break;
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
            bool staged = param_set(services->param, port, (eParameter)data[0], &data[1]);
            _reply(services, port, cmd_id, staged);
            break;

        case CMD_PARAM_SAVE:
        case CMD_PARAM_RELOAD: {
            if (!app_store_parameters(cmd_id == CMD_PARAM_RELOAD)) {
                _reply(services, port, cmd_id, false);
                break;
            }
            comm_reply_before_reset(services->comm, port, cmd_id, FB_EXECUTE);
            system_reset();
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
            control.active = false;
            motor_stop(services->motor);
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
#if XDR_RS_BENCH
            if (cmd_id == CMD_RL_DIAGNOSTIC && port == PORT_USB && len == 2U && data[0] == 0xD5U) {
                tMotorRlLimits bounds = {.min_voltage = services->gate->min_voltage,
                    .max_voltage = services->gate->max_voltage, .max_current = services->gate->max_current};
                if (gd_can_enable(services->gate) && motor_low_rs_start(services->motor, data[1], bounds))
                    calibration_started(port, cmd_id);
                else
                    _rl_reply(services, port, cmd_id, CAL_NOT_READY, NULL);
                break;
            }
            // Private USB payload: tag 0xD4 then float32 current. No automatic apply.
            if (cmd_id == CMD_RL_DIAGNOSTIC && port == PORT_USB && len == 5U && data[0] == 0xD4U) {
                tMotorRlLimits bounds = {.min_voltage = services->gate->min_voltage,
                    .max_voltage = services->gate->max_voltage, .max_current = services->gate->max_current};
                if (gd_can_enable(services->gate) &&
                    motor_rs_bench_start(services->motor, payload_f32(data + 1), bounds))
                    calibration_started(port, cmd_id);
                else
                    _rl_reply(services, port, cmd_id, CAL_NOT_READY, NULL);
                break;
            }
#endif
            // A separate tagged USB request leaves the original four-byte RL command intact.
            const bool precise = cmd_id == CMD_RL_TUNNING && port == PORT_USB &&
                                 len == 5U && data[0] == 0xA2U; // free shaft only
            const float current = precise ? payload_f32(data+1) : len == 4U ? payload_f32(data) : 0.0f;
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
                         : precise ? (em_feedback_ready(services->enc) &&
                                      motor_rl_precision_start(motor, current, limits))
                                   : motor_rl_start(motor, current, limits))) {
                _rl_reply(services, port, cmd_id, CAL_NOT_READY, NULL);
            } else {
                calibration_started(port, cmd_id);
            }
            break;
        }
        case CMD_OBS_TUNNING: {
            eCalibrationResult result = len == 4U ?
                em_cal_start(services->enc, payload_f32(data)) : CAL_INVALID_REQUEST;
            if (result == CAL_OK)
                calibration_started(port, cmd_id);
            else
                _calibration_reply(services, port, cmd_id, result);
            break;
        }
        case CMD_PSIF_TUNNING:
#if XDR_PSIF_LIVE
            if (len >= 2U && data[0] == 0xB6U && port == PORT_USB) {
                eCalibrationResult result = CAL_OK;
                if (data[1] == 6U && len == 2U)
                    result = psif_begin(false, 1, false, true);
#if XDR_PSIF_BENCH
                else if (data[1] == 1U && len == 2U)
                    result = psif_begin(true, 0, false, false);
                else if (data[1] == 2U && len == 3U)
                    result = psif_begin(false, data[2] == 255U ? -1 : (int)data[2], false, false);
                else if (data[1] == 5U && len == 2U)
                    result = psif_begin(false, 1, true, false);
#endif
                else if (data[1] == 3U && len == 2U)
                    psif_stop();
                else if (data[1] != 0U || len != 2U)
                    result = CAL_INVALID_REQUEST;
                tPsifStatus status;
                psif_status(&status);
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
        case CMD_PID_TUNNING: {
            eCalibrationResult result;
            if (port != PORT_USB)
                result = CAL_UNSUPPORTED;
            else if (!((len == 1U && data[0] == 1U) || (len == 13U && data[0] == 2U)))
                result = CAL_INVALID_REQUEST;
            else if (services->gate->enable || services->param->pending)
                result = CAL_BUSY;
            else if (services->gate->fault != FAULT_NONE)
                result = CAL_NOT_READY;
            else {
                tMechanicalFit fit;
                if (len == 13U)
                    fit = (tMechanicalFit){payload_f32(data+1), payload_f32(data+5), payload_f32(data+9)};
                result = motor_controller_tune(services->motor, &services->param->value, len == 13U ? &fit : NULL);
            }
            _calibration_reply(services, port, cmd_id, result);
            break;
        }
        case CMD_MECH_TUNNING:
            if (port != PORT_USB || !((len == 9U && ((data[8] >= 1U && data[8] <= 19U) || data[8]==27U || data[8]==28U)) ||
                                      (len == 29U && ((data[8] >= 20U && data[8] <= 24U) ||
                                                      (data[8] >= 29U && data[8] <= 33U))) ||
                                      (len == 13U && data[8] >= 25U && data[8] <= 26U)))
                _calibration_reply(services, port, cmd_id, CAL_INVALID_REQUEST);
            else if (!_host_connected || _host_port != PORT_USB ||
                     bsp_time_ms() - _last_host_ping_ms >= RL_FEEDBACK_TIMEOUT_MS ||
                     _stream_port != PORT_USB || !_stream_timed || _stream_count != 3U ||
                     _stream_ids[0] != DATA_VELOCITY || _stream_ids[1] != DATA_CURRENT_Q ||
                     (_stream_ids[2] != DATA_CURRENT_D &&
                      !(data[8] >= 2U && _stream_ids[2] == DATA_THETA_MECH)) || services->param->pending ||
                     services->gate->enable || services->gate->fault != FAULT_NONE ||
                     !em_feedback_ready(services->enc) ||
                     (len != 9U ?
                      (_stream_ids[2] != DATA_THETA_MECH ||
                       !motor_crawl_start(services->motor,payload_f32(data),payload_f32(data+4),
                                          data[8]>=29 ? 28-data[8] : data[8]-(len==13U ? 24 : 19),
                                          data+9,len-9U)) :
                      !motor_sweep_start(services->motor, payload_f32(data), payload_f32(data + 4),
                         data[8]>=27U ? (int)data[8]-16 :
                         data[8] == 10U || data[8] == 11U ? (int)data[8] - 5 :
                         (data[8] & 1U ? -1 : 1) * (int)(data[8]/2U + (data[8] >= 12U)))))
                _calibration_reply(services, port, cmd_id, CAL_NOT_READY);
            else
                calibration_started(port, cmd_id);
            break;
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
    bool target = cmd_id == CMD_OPENLOOP_CTRL || cmd_id == CMD_CUR_TAU_CTRL ||
                  cmd_id == CMD_PID_VEL_CTRL || cmd_id == CMD_PID_POS_CTRL ||
                  cmd_id == CMD_MIT_CTRL;
    if ((cmd_id == CMD_SYSTEM_RESET && len) ||
        (cmd_id == CMD_CONNECT && (len > 1U || (len && data[0] > 1U))) ||
        (cmd_id == CMD_HEARTBEAT && (len > 1U || (len && data[0] > 2U)))) {
        _reply(services, port, cmd_id, false);
        return;
    }
    check_control_timeout(services);
    if (cmd_id == CMD_CONNECT && control_owns(&control, port)) {
        // Neither a disconnect nor a fresh handshake inherits the last target.
        control.active = false;
        motor_stop(services->motor);
    }
    if ((target && !control_owns(&control, port)) ||
        ((target || cmd_id == CMD_CTRL_CONFIG) && port == PORT_CAN &&
         bsp_time_ms() - services->comm->can_received_ms >= COMM_CAN_TIMEOUT_MS)) {
        _reply(services, port, cmd_id, false);
        return;
    }
    if (cmd_id == CMD_CAN_STATUS) {
        if (port != PORT_CAN || len != 0U) {
            _reply(services, port, cmd_id, false);
            return;
        }
        can_status_reply(services, cmd_id);
        return;
    }
    if (port == PORT_CAN) {
        // Zero-length commands must never interpret a legacy payload as a reset.
        if (((cmd_id == CMD_SET_ZERO_POS ||
              cmd_id == CMD_CORE_NRST || cmd_id == CMD_DISABLE) && len != 0U) ||
            ((cmd_id == CMD_PARAM_READ || cmd_id == CMD_DATA_ASK) && len != 1U)) {
            _reply(services, port, cmd_id, false);
            return;
        }
    }
#if XDR_PSIF_LIVE
    if (psif_busy()) {
        if (cmd_id == CMD_DISABLE || cmd_id == CMD_SYSTEM_RESET ||
            (cmd_id == CMD_CONNECT && port == PORT_USB))
            psif_stop();
        else if (cmd_id != CMD_HEARTBEAT && cmd_id != CMD_DATA_ASK &&
                 !(cmd_id == CMD_PSIF_TUNNING && port == PORT_USB && len == 2U &&
                   data[0] == 0xB6U && (data[1] == 0U || data[1] == 3U))) {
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
            if (_cal_cmd == CMD_MECH_TUNNING || (port == _cal_port))
                calibration_abort(services, CAL_ABORTED);
            break;
        case CMD_DATA_STREAM_SET:
            if (_cal_cmd == CMD_MECH_TUNNING)
                calibration_abort(services, CAL_ABORTED);
            break;
        case CMD_HEARTBEAT:
        case CMD_DATA_ASK:
        case CMD_PARAM_READ:
            break;
        default:
            _reply(services, port, cmd_id, false);
            return;
        }
    }
    // Do not let an old staged snapshot overwrite a later calibration.
    if (cmd_id == CMD_DISABLE || cmd_id == CMD_RL_TUNNING ||
        cmd_id == CMD_OBS_TUNNING || cmd_id == CMD_PSIF_TUNNING)
        services->param->pending = false;
    if (cmd_id == CMD_DISABLE) {
        control.active = false;
        motor_stop(services->motor);
        _reply(services, port, cmd_id, true);
        return;
    }
    if (cmd_id == CMD_CORE_NRST) {
        bool ok = len == 0U && services->motor->mode == MOTOR_IDLE &&
                  !services->motor->pwm.enabled && !comm_bus_has_error(services->comm) &&
                  (services->gate->fault != FAULT_BUSCOM_RUN || !services->comm->can.recovering) &&
                  (services->gate->fault != FAULT_OBS_RUN || em_feedback_ready(services->enc)) &&
                  gd_clear_fault(services->gate);
        _reply(services, port, cmd_id, ok);
        return;
    }
    _process_command(services, port, cmd_id, data, len);
}

void app_cmd_loop_task(const tAppCmdServices *services) {
    bus_poll(&services->comm->can);
    if (comm_bus_has_error(services->comm) || (services->comm->can.recovering && control_owns(&control, PORT_CAN))) {
        control.active = false;
        gd_trip(services->gate, FAULT_BUSCOM_RUN);
    }

    check_control_timeout(services);
    comm_loop_task(services->comm, app_cmd_dispatch, services);

    if (_cal_pending) {
        tMotorCtrl *motor = services->motor;
        uint32_t now = bsp_time_ms();
        if (!_cal_result_ready) {
            if (now - _cal_last_ping_ms >= RL_FEEDBACK_TIMEOUT_MS)
                calibration_abort(services, CAL_LINK_TIMEOUT);
            bool finished;
            if (_cal_cmd == CMD_MECH_TUNNING) {
                finished = !motor->sweep.active;
                if (finished)
                    _cal_result = motor->sweep.result;
            } else if (_cal_cmd == CMD_OBS_TUNNING) {
                finished = em_cal_finished(services->enc, &_cal_result);
                if (finished && _cal_result == CAL_OK && !em_cal_apply(services->enc))
                    _cal_result = CAL_APPLY_FAILED;
            } else {
                finished = motor->rl.state != MOTOR_RL_RUNNING;
                if (finished) {
                    _cal_result = motor->rl.result;
#if XDR_RS_BENCH
                    if (_cal_cmd == CMD_RL_DIAGNOSTIC && motor->rl.staircase && _cal_result == CAL_OK) {
                        if (motor->mode != MOTOR_IDLE || motor->pwm.enabled ||
                            services->gate->fault != FAULT_NONE || (!motor->rl.low_axis && !rs_bench_fit()))
                            _cal_result = CAL_INVALID_DATA;
                    }
#endif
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
    if (_host_connected && tick_ms - _last_host_ping_ms >= COMM_HOST_TIMEOUT_MS) {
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

    if (!_stream_count)
        return;
    if (_stream_fast) {
        // Retry a torn snapshot before dispatching more foreground work.
        for (unsigned attempt = 0; attempt < 2U; ++attempt) {
            if (!stream_pair_due(&_pair, DWT->CYCCNT, &_stream_seq))
                break;
            _last_stream_ms = tick_ms;
            _data_stream_send(services, _stream_port);
            if (!_pair.retry)
                break;
        }
        return;
    }
    const uint32_t interval = (_stream_timed && _stream_port == PORT_UART)
        ? TIMED_UART_INTERVAL_MS : STREAM_INTERVAL_MS;
    if (tick_ms - _last_stream_ms >= interval) {
        _last_stream_ms = tick_ms;
        _data_stream_send(services, _stream_port);
    }
}
