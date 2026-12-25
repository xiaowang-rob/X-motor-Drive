"""上位机命令 payload 的手写编解码；字段偏移、格式和缩放在此维护。"""

import math
import struct

from protocol import CAN_CODE_SHIFT, CAN_CODES, CAN_NODE_MASK, CAN_REPLY_BIT
from protocol import CmdId, Didx, FbId, OBSDATA, PARAMETERS, Pidx, eCalibrationResult, eMotorState, eEncList

CAN_COMMANDS = {code: cmd for cmd, code in CAN_CODES.items()}


def pack_can_id(node, command, *, reply=False):
    """标准帧，命令占高 6 位，bit 4 区分请求与回复。"""
    if type(node) is not int or not 0 <= node <= CAN_NODE_MASK or command not in CAN_CODES:
        raise ValueError("CAN 节点或命令无效")
    return (CAN_CODES[command] << CAN_CODE_SHIFT) | (CAN_REPLY_BIT if reply else 0) | node


def unpack_can_id(identifier):
    if type(identifier) is not int or not 0 <= identifier <= 0x7ff:
        raise ValueError("CAN 标准帧 ID 超出范围")
    command = CAN_COMMANDS.get(identifier >> CAN_CODE_SHIFT)
    if command is None:
        raise ValueError("未分配的 CAN 命令码")
    return identifier & CAN_NODE_MASK, command, bool(identifier & CAN_REPLY_BIT)


def unpack_can_status(payload):
    """返回多圈机械位置 rad、机械速度 rad/s、Iq A 和故障码。无效测量为 None。"""
    if len(payload) != 8:
        raise ValueError("CAN 状态回复必须为 8 字节")
    pos = int.from_bytes(payload[:3], "little", signed=True)
    vel, iq, fault = struct.unpack_from("<hhB", payload, 3)
    return (None if pos == -8388608 else pos / 1000,
            None if vel == -32768 else vel / 10,
            None if iq == -32768 else iq / 500,
            fault)


def unpack_can_target_reply(payload):
    """控制目标应答返回 (是否接受, 可选状态)。先按长度分帧，位置低字节可能等于反馈码。"""
    if len(payload) == 8:
        return True, unpack_can_status(payload)
    if len(payload) == 1 and payload[0] in (FbId.FB_EXECUTE, FbId.FB_FAILURE):
        return payload[0] == FbId.FB_EXECUTE, None
    raise ValueError("CAN 控制目标应答无效")


STATUS_STREAM_IDS = (
    Didx.DATA_MOTOR_STATE,
    Didx.DATA_FAULT,
    Didx.DATA_VBUS,
    Didx.DATA_DRIVER_TEMP,
)
MAX_STREAM_CHANNELS = 3
STREAM_TIMED = bytes([0xA1])
STREAM_PAIR = bytes([0xA2])

# 参数和观测项仍使用生成的元数据，基础值的字节表示由上位机维护。
_VALUE_FORMATS = {
    "FLD_U8": "<B", "FLD_U16": "<H", "FLD_U32": "<I",
    "FLD_F32": "<f", "FLD_BOOL": "<B", "FLD_I16": "<h",
}
_VALUE_SIZES = {
    "FLD_U8": 1, "FLD_U16": 2, "FLD_U32": 4, "FLD_F32": 4,
    "FLD_BOOL": 1, "FLD_I4": 1, "FLD_I16": 2, "FLD_I24": 3, "FLD_U24": 3,
}


def _finite(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("数值必须有限")
    return value


def _integer(value, low, high, saturate=False):
    value = _finite(value)
    raw = math.floor(value + 0.5) if value >= 0 else math.ceil(value - 0.5)
    if saturate:
        return min(high, max(low, raw))
    if not low <= raw <= high:
        raise ValueError("整数越界")
    return raw


def _pack(buf, fmt, offset, value):
    try:
        struct.pack_into(fmt, buf, offset, value)
    except (struct.error, OverflowError) as error:
        raise ValueError("字段数值越界") from error


def _length(payload, size):
    if len(payload) != size:
        raise ValueError(f"payload 长度错误：需要 {size}，实际 {len(payload)}")


def value_size(meta):
    return _VALUE_SIZES[meta.val_type]


def pack_value(meta, value):
    size = value_size(meta)
    if meta.val_type == "FLD_F32":
        raw = _finite(value)
    elif meta.val_type == "FLD_BOOL":
        if value not in (0, 1):
            raise ValueError("BOOL 只能为 0 或 1")
        raw = int(value)
    else:
        bits = 4 if meta.val_type == "FLD_I4" else size * 8
        signed = meta.val_type.startswith("FLD_I")
        raw = _integer(
            value, -(1 << (bits - 1)) if signed else 0, (1 << (bits - int(signed))) - 1
        )
    if meta.val_type in ("FLD_I24", "FLD_U24"):
        return raw.to_bytes(size, "little", signed=meta.val_type == "FLD_I24")
    if meta.val_type == "FLD_I4":
        return bytes([raw & 0x0F])
    buf = bytearray(size)
    _pack(buf, _VALUE_FORMATS[meta.val_type], 0, raw)
    return bytes(buf)


def unpack_value(meta, data, offset=0):
    size = value_size(meta)
    if offset < 0 or offset + size > len(data):
        raise ValueError("字段数据不足")
    if meta.val_type in ("FLD_I24", "FLD_U24"):
        value = int.from_bytes(data[offset : offset + size], "little", signed=meta.val_type == "FLD_I24")
    elif meta.val_type == "FLD_I4":
        value = data[offset] & 0x0F
        value = value - 16 if value & 8 else value
    else:
        value = struct.unpack_from(
            _VALUE_FORMATS[meta.val_type], data, offset
        )[0]
        if meta.val_type == "FLD_F32":
            _finite(value)
        elif meta.val_type == "FLD_BOOL":
            if value not in (0, 1):
                raise ValueError("BOOL 字节无效")
            value = bool(value)
    return value, offset + size


def pack_param(meta, value):
    if meta.id not in PARAMETERS:
        raise ValueError("未知参数 ID")
    raw = pack_value(meta, value)
    return bytes([meta.id]) + raw


def pack_param_read(meta):
    if meta.id not in PARAMETERS:
        raise ValueError("未知参数 ID")
    return bytes([meta.id])


def special_request(command, special):
    """参数写入应用 / 全部重置共用 parameter.yaml 里的 PARAM_ALL。"""
    if (command, special) not in (("CMD_PARAM_WRITE", "apply"),
                                  ("CMD_PARAM_RELOAD", "all")):
        raise ValueError("未知特殊请求")
    return bytes([Pidx.PARAM_ALL])


def unpack_param(payload):
    if len(payload) < 1:
        raise ValueError("参数回包为空")
    meta = PARAMETERS.get(payload[0])
    if meta is None:
        raise ValueError("未知参数 ID")
    value, end = unpack_value(
        meta, payload, 1
    )
    _length(payload, end)
    return meta, value


def pack_params_all_write(records):
    """旧本地批量缓存格式，线上仍按单写命令发送。"""
    if not records:
        raise ValueError("没有可写参数")
    start = records[0][0].id
    raw = bytearray([start, len(records)])
    for index, (meta, value) in enumerate(records):
        if meta.id != start + index:
            raise ValueError("批量参数 ID 必须连续")
        raw.extend(pack_value(meta, value))
    return bytes(raw)


def unpack_params_all_read(payload):
    """旧本地批量缓存格式，不代表线上 CMD_PARAM_READ 回包。"""
    if len(payload) < 2:
        raise ValueError("参数批量回包为空")
    start, count, offset = payload[0], payload[1], 2
    records = []
    for index in range(count):
        meta = PARAMETERS.get(start + index)
        if meta is None:
            raise ValueError("未知批量参数 ID")
        value, offset = unpack_value(meta, payload, offset)
        records.append((meta, value))
    _length(payload, offset)
    return start, records


def _channels(channel_ids):
    ids = tuple(channel_ids)
    if len(ids) > MAX_STREAM_CHANNELS or any(ident not in OBSDATA for ident in ids):
        raise ValueError("示波通道数量或 ID 无效")
    return ids


def pack_stream_set(channel_ids):
    ids = _channels(channel_ids)
    return bytes([len(ids), *ids])


def connect_version_codes(payload):
    """三个小端 u32，版本编码为 0x00MMmmpp。"""
    _length(payload, 12)
    app, hw_min, hw_max = struct.unpack("<III", payload)
    if max(app, hw_min, hw_max) > 0xFFFFFF or hw_min > hw_max:
        raise ValueError("握手版本范围无效")
    return app, hw_min, hw_max


def format_version(version):
    return f"{version >> 16}.{(version >> 8) & 0xFF}.{version & 0xFF}"


def unpack_connect_versions(payload):
    return tuple(map(format_version, connect_version_codes(payload)))


def pack_heartbeat(status_values):
    """[state:u8][fault:u8][vbus:u16 / 2^8][driver_temp:u8][motor_temp:u8]。"""
    if len(status_values) != 5:
        raise ValueError("心跳状态块数量不匹配")
    state, fault, vbus, driver_temp, motor_temp = status_values
    buf = bytearray(6)
    _pack(buf, "<B", 0, _integer(state, 0, 255))
    _pack(buf, "<B", 1, _integer(fault, 0, 255))
    _pack(buf, "<H", 2, _integer(_finite(vbus) * 256, 0, 65535))
    _pack(buf, "<B", 4, _integer(driver_temp, 0, 255))
    _pack(buf, "<B", 5, _integer(motor_temp, 0, 255))
    return bytes(buf)


def unpack_heartbeat(payload):
    extended = len(payload) in (18, 19)
    if not extended:
        _length(payload, 6)
    state, fault, vbus, driver_temp, motor_temp = struct.unpack_from("<BBHBB", payload)
    values = [state, fault, vbus / 256.0, driver_temp, motor_temp]
    if extended:
        values.extend(_finite(value) for value in struct.unpack_from("<fff", payload, 6))
    if len(payload) == 19:
        values.append(payload[18])
    return values


def pack_data_stream(wave_channels=(), wave_values=()):
    channels, values = _channels(wave_channels), tuple(wave_values)
    if len(channels) != len(values):
        raise ValueError("示波通道和值数量不匹配")
    buf = bytearray([len(values)])
    buf.extend(b"".join(pack_value(OBSDATA[c], v) for c, v in zip(channels, values)))
    return bytes(buf)


def unpack_data_stream(payload, channel_ids):
    channels = _channels(channel_ids)
    if len(payload) < 1:
        raise ValueError("示波回包为空")
    count = payload[0]
    if count > len(channels):
        raise ValueError("示波通道上下文不足")
    offset, values = 1, []
    for channel in channels[:count]:
        value, offset = unpack_value(OBSDATA[channel], payload, offset)
        values.append(value)
    _length(payload, offset)
    return values


CALIBRATION_FIELDS = {
    CmdId.CMD_RL_TUNNING: ("tune_current",),
    CmdId.CMD_RL_DIAGNOSTIC: ("tune_current",),
    CmdId.CMD_PSIF_TUNNING: ("tune_vel",),
    CmdId.CMD_MECH_TUNNING: (),  # dedicated opt-in only
    CmdId.CMD_OBS_TUNNING: ("tune_current",),
    CmdId.CMD_PID_TUNNING: ("scope",),
    CmdId.CMD_MIT_TUNNING: ("tune_current", "tune_vel"),
}

CALIBRATION_FAILURES = {
    eCalibrationResult.CAL_INVALID_REQUEST: "请求参数无效",
    eCalibrationResult.CAL_BUSY: "电机或校准正忙",
    eCalibrationResult.CAL_NOT_READY: "启动条件未满足",
    eCalibrationResult.CAL_UNSUPPORTED: "当前固件尚未实现此校准",
    eCalibrationResult.CAL_ABORTED: "已取消",
    eCalibrationResult.CAL_LINK_TIMEOUT: "通讯心跳超时",
    eCalibrationResult.CAL_TIMEOUT: "辨识超时",
    eCalibrationResult.CAL_INVALID_DATA: "采样数据或辨识结果无效",
    eCalibrationResult.CAL_NOISE: "采样噪声过大",
    eCalibrationResult.CAL_IMBALANCE: "相电阻不平衡",
    eCalibrationResult.CAL_UNDERVOLTAGE: "校准时母线电压过低",
    eCalibrationResult.CAL_OVERVOLTAGE: "校准时母线电压过高",
    eCalibrationResult.CAL_OVERCURRENT: "校准时过电流",
    eCalibrationResult.CAL_PROTECTION: "校准被运行保护中止",
    eCalibrationResult.CAL_APPLY_FAILED: "辨识结果应用失败",
    eCalibrationResult.CAL_OVERTEMP: "校准时过温",
    eCalibrationResult.CAL_RS_CROSS_CURRENT: "R 扫幅时横向电流过大",
    eCalibrationResult.CAL_RS_FIT_RESIDUAL: "R 电压电流拟合残差过大",
    eCalibrationResult.CAL_LS_WEAK_SIGNAL: "L 注入响应过小",
    eCalibrationResult.CAL_SAMPLE_SYNC: "三相 ADC 样本未按时完成，校准已停止",
    eCalibrationResult.CAL_ENCODER_SIGNAL: "编码器数据失效或采样超时",
    eCalibrationResult.CAL_ENCODER_FIT: "编码器方向或零偏拟合失败",
    eCalibrationResult.CAL_ENCODER_POLE_PAIRS: "编码器扫描极对数不匹配",
}


def unpack_calibration_feedback(payload):
    """解析两字节校准回包，成功返回 None，失败返回原因。"""
    if len(payload) != 2 or payload[0] not in (FbId.FB_EXECUTE, FbId.FB_FAILURE):
        raise ValueError("校准回包格式无效")
    success = payload[0] == FbId.FB_EXECUTE
    result = payload[1]
    if success != (result == eCalibrationResult.CAL_OK):
        raise ValueError("校准执行状态与结果码不一致")
    return None if success else CALIBRATION_FAILURES.get(result, f"未知原因（0x{result:02X}）")


def unpack_rl_feedback(payload):
    if len(payload) == 2:
        return unpack_calibration_feedback(payload), None
    _length(payload, 14)
    failure = unpack_calibration_feedback(payload[:2])
    phases = struct.unpack_from("<3f", payload, 2)
    if (payload[1] not in (eCalibrationResult.CAL_OK, eCalibrationResult.CAL_IMBALANCE)
            or not all(math.isfinite(r) and r > 0 for r in phases)):
        raise ValueError("三相电阻回包无效")
    return failure, phases


def unpack_encoder_feedback(payload):
    if len(payload) == 2:  # 0.3.9 and earlier
        return {"failure": unpack_calibration_feedback(payload), "detail": ""}
    _length(payload, 5)
    failure = unpack_calibration_feedback(payload[:2])
    encoder, configured, fitted = payload[2:]
    detail = ""
    if failure is None:
        if encoder == eEncList.ENC_NONE:
            detail = "无感 HFI+极性静止自检通过"
        elif encoder == eEncList.ENC_SINCOS and fitted:
            if not configured or configured % fitted:
                raise ValueError("换相倍率与配置极对数不兼容")
            detail = f"换相倍率 {fitted}，按配置 {configured} 极对换算为转子每圈 {configured // fitted} 个信号周期"
        elif encoder == eEncList.ENC_SINCOS:
            detail = f"信号周期验证通过，沿用配置的 {configured} 极对，无法独立核验极对数"
        elif fitted and fitted == configured:
            detail = f"极对数匹配（{configured}）"
        else:
            raise ValueError("编码器校准成功回包中的极对数不一致")
    elif payload[1] == eCalibrationResult.CAL_INVALID_DATA:
        failure = ("无感 HFI 或极性裕度不足，请检查凸极比与电机参数"
                   if encoder == eEncList.ENC_NONE else
                   "对齐电流未满足校准要求，请检查电流反馈、母线电压和电流环增益")
    elif payload[1] == eCalibrationResult.CAL_NOT_READY:
        failure = "校准条件未满足，请检查编码器配置、采样零点和电流环增益"
    elif payload[1] == eCalibrationResult.CAL_ENCODER_POLE_PAIRS:
        if encoder == eEncList.ENC_SINCOS:
            failure = (f"拟合换相倍率 {fitted} 与配置的 {configured} 极对不兼容，未应用校准结果"
                       if fitted else "正反扫未得到可信的换相倍率，无法推算极对数")
        elif fitted and fitted != configured:
            failure = f"极对数不匹配，当前配置 {configured}，正反扫拟合为 {fitted}。未应用校准结果"
        else:
            failure = f"极对数核验未通过，当前配置 {configured}，正反扫未得到可信的极对数"
    return {"failure": failure, "detail": detail, "configured_poles": configured,
            "fitted_poles": None if encoder == eEncList.ENC_SINCOS else fitted or None,
            "fitted_ratio": fitted or None}


def unpack_rl_diagnostic(payload):
    """解析 RL 参数诊断的质量标志和 SI 单位结果。"""
    _length(payload, 26)
    failure = unpack_calibration_feedback(payload[:2])
    flags, r_status, l_status, rs, l0, residual = struct.unpack_from("<BBBfff", payload, 2)
    stage, peak, limit = struct.unpack_from("<Bff", payload, 17)
    return failure, flags, r_status, l_status, rs, l0, residual, stage, peak, limit


def pack_mechanical_sweep(kt, current, *, low_speed=False, reverse=False, hold=None, schedule_kp=False, ripple_run=None, trial_terms=None):
    if ripple_run is not None and (ripple_run not in ("baseline", "trial") or
                                   not low_speed or reverse or hold is not None or schedule_kp):
        raise ValueError("补偿辨识只支持正向双档验证")
    if schedule_kp and (not low_speed or hold is not None):
        raise ValueError("Kp scheduling requires a two-speed verification")
    if hold is not None and (not low_speed or isinstance(hold, bool) or hold not in (1, 2, 3, 4, 5, 10)):
        raise ValueError("恒速验证支持 1～5 或 10 rad/s")
    if reverse and not low_speed:
        raise ValueError("仅低速验证可反转。")
    if _finite(kt) <= 0:
        raise ValueError("请输入有效 Kt")
    if _finite(current) <= 0:
        raise ValueError("校准电流必须大于 0")
    if trial_terms is not None:
        if (not low_speed or type(hold) is not int or not 1 <= hold <= 5
                or not isinstance(trial_terms, (tuple, list)) or len(trial_terms) != 4):
            raise ValueError("临时四阶补偿仅限正反向 1～5 rad/s 恒速试验")
        seen = set()
        packet = bytearray(struct.pack("<ffB", kt, current, (28 if reverse else 19)+hold))
        total = 0.
        for k, a, b in trial_terms:
            if (any(type(x) is not int for x in (k,a,b)) or k in seen or
                    not 1 <= k <= 192 or not 0 < max(abs(a), abs(b)) <= 400):
                raise ValueError("临时补偿阶次或系数无效")
            total += math.hypot(a, b)
            seen.add(k)
            packet.extend(struct.pack("<Bhh", k, a, b))
        if total > min(600, math.floor(120*current)):
            raise ValueError("临时补偿超过校准电流的 12% 或 600 mA")
        return bytes(packet)
    profile = {None: 2, 5: 4, 10: 6, 1: 12, 2: 14, 3: 16, 4: 18}[hold] if low_speed else 1
    if schedule_kp:
        profile = 8
    if ripple_run:
        profile = 10 if ripple_run == "baseline" else 11
    return pack_single(kt) + pack_single(current) + bytes([profile + bool(reverse)])


def pack_calibration(command, values):
    """校准输入直接放入命令 payload，不经过参数读写协议。"""
    if command == CmdId.CMD_PID_TUNNING:
        scope = values.get("scope")
        if type(scope) is not int or scope not in (1, 2):
            raise ValueError("控制器整定范围无效")
        if scope == 1:
            return bytes([scope])
        kt, j, b = (_finite(values.get(key, 0)) for key in ("kt", "j", "b"))
        if kt <= 0 or j <= 0 or b < 0 or "b" not in values:
            raise ValueError("速度环需要有效的 Kt、J 和 B")
        return bytes([scope]) + pack_single(kt) + pack_single(j) + pack_single(b)
    if command == CmdId.CMD_MECH_TUNNING:
        raise ValueError("主动机械辨识需单独确认")
    fields = CALIBRATION_FIELDS.get(command)
    if fields is None:
        raise ValueError("未知校准命令")
    buf = bytearray(4 * len(fields))
    for index, field in enumerate(fields):
        _pack(buf, "<f", index * 4, _finite(values[field]))
    return bytes(buf)


def pack_connect(state):
    return bytes([int(bool(state))])


def pack_ctrl_config(mode, control=0):
    """普通分支：[mode:u8][control:u8]。"""
    if mode not in (eMotorState.MOTOR_OPENLOOP, eMotorState.MOTOR_CURRENT_MODE,
                    eMotorState.MOTOR_SPEED_MODE, eMotorState.MOTOR_POSITION_MODE):
        raise ValueError("未知控制模式")
    return bytes([_integer(mode, 0, 255), _integer(control, 0, 255)])


def pack_ctrl_config_mit(kp, kd, scale=16):
    """[mode:u8][scale:u8][kp:u24][kd:u24]；kp/kd 共用 2^scale 缩放。"""
    scale = _integer(scale, 0, 255)
    factor = 1 << scale
    kp_raw = _integer(_finite(kp) * factor, 0, 0xFFFFFF)
    kd_raw = _integer(_finite(kd) * factor, 0, 0xFFFFFF)
    return (bytes([eMotorState.MOTOR_MIT_MODE, scale])
            + kp_raw.to_bytes(3, "little") + kd_raw.to_bytes(3, "little"))


def pack_openloop_ctrl(duty, value):
    """[duty:u16 / 2^8][value:f32]，占空比按协议范围饱和。"""
    buf = bytearray(6)
    _pack(buf, "<H", 0, _integer(_finite(duty) * 256, 0, 65535, saturate=True))
    _pack(buf, "<f", 2, _finite(value))
    return bytes(buf)


def pack_current_torque(value):
    return pack_single(value)


def pack_single(value):
    buf = bytearray(4)
    _pack(buf, "<f", 0, _finite(value))
    return bytes(buf)


def pack_mit_ctrl(position, velocity=0.0, torque=0.0, velocity_exp=6, torque_exp=8):
    """[position:i24 / 2^18][负指数低/高半字节][velocity:i16][torque:i16]。"""
    for exponent in (velocity_exp, torque_exp):
        if _finite(exponent) != int(exponent) or not 0 <= exponent <= 8:
            raise ValueError("MIT 配置指数必须为 0..8 的整数")
    position_raw = _integer(_finite(position) * (1 << 18), -0x800000, 0x7FFFFF,
                            saturate=True)
    velocity_raw = _integer(_finite(velocity) * (1 << int(velocity_exp)),
                            -32768, 32767, saturate=True)
    torque_raw = _integer(_finite(torque) * (1 << int(torque_exp)),
                          -32768, 32767, saturate=True)
    scales = (-int(velocity_exp) & 0x0F) | ((-int(torque_exp) & 0x0F) << 4)
    return (position_raw.to_bytes(3, "little", signed=True) + bytes([scales])
            + struct.pack("<hh", velocity_raw, torque_raw))


class StreamDecoder:
    """One decoder per acknowledged layout, owned by the read thread."""

    def __init__(self, channels, timed=False, paired=False):
        self.paired = paired
        self.channels = _channels(channels)
        self.timed = timed or paired
        kinds = [OBSDATA[c].val_type for c in self.channels]
        self.layout = self.pair_layout = None
        if all(k in _VALUE_FORMATS and k != "FLD_BOOL" for k in kinds):
            fmt = "".join(_VALUE_FORMATS[k][1:] for k in kinds)
            self.layout = struct.Struct("<x" + fmt)
            if paired:
                self.pair_layout = struct.Struct("<" + ("B" + fmt + "II") * 2)
        self.sequence = self.tick_ms = None
        self.missing = 0

    def decode_packet(self, payload):
        if not self.paired:
            return (self.decode(payload),)
        if not self.pair_layout or len(payload) != self.pair_layout.size:
            raise ValueError("双采样包长度错误")
        # Decode both records in one pass. Publish progress only after both validate.
        fields = self.pair_layout.unpack(payload)
        n = len(self.channels)
        if fields[0] != n or fields[n+3] != n:
            raise ValueError("示波通道数不匹配")
        first, second = fields[1:n+1], fields[n+4:-2]
        if not all(map(math.isfinite, first)) or not all(map(math.isfinite, second)):
            raise ValueError("示波值非有限")
        seq, last = fields[n+1], fields[-2]
        gap = 0 if self.sequence is None else (seq - self.sequence - 1) & 0xFFFFFFFF
        inner = (last - seq - 1) & 0xFFFFFFFF
        if gap >= 0x80000000 or inner >= 0x80000000:
            raise ValueError("示波帧重复或乱序")
        self.missing += gap + inner
        self.sequence, self.tick_ms = last, fields[-1]
        return first, second

    def decode(self, payload):
        if not payload or payload[0] != len(self.channels):
            raise ValueError("示波通道数不匹配")
        body = payload[:-8] if self.timed else payload
        if self.layout:
            values = self.layout.unpack(body)
            if not all(map(math.isfinite, values)):
                raise ValueError("示波值非有限")
        else:
            values = tuple(unpack_data_stream(body, self.channels))
        if self.timed:
            seq, tick = struct.unpack_from("<II", payload, len(body))
            gap = 0 if self.sequence is None else (seq - self.sequence - 1) & 0xFFFFFFFF
            if gap >= 0x80000000:
                raise ValueError("示波帧重复或乱序")
            self.missing += gap
            self.sequence, self.tick_ms = seq, tick
        return values
