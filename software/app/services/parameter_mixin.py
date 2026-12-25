"""参数读写事务、校验与应用，以及本地 JSON 配置预设管理 Mixin。"""

import struct

from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QDialog

from app.dialogs import TextInputDialog
from app.parameter_input import parameter_text
from app.ripple import COEFFICIENTS, MAP_FIELDS
from app.services import payload_codec as codec
from protocol import (
    CAN_NODE_MASK,
    CmdId,
    Didx,
    FbId,
    OBSDATA,
    PARAMETERS,
    PARAM_BY_NAME,
    Pidx,
    eEncList,
    eMotorState,
)

MIT_PAIRS = (
    (Pidx.PARAM_MIT_KP, Pidx.PARAM_MIT_KPMAX),
    (Pidx.PARAM_MIT_KD, Pidx.PARAM_MIT_KDMAX),
)
APPLY_ERRORS = {
    1: "电机或 PWM 未释放",
    2: "电流环自动整定失败，请检查 R、L 和带宽",
    3: "驱动保护参数无效",
    4: "编码器配置无效",
    5: "CAN 配置无效",
    6: "电机或控制器参数组合无效",
    7: "MIT 刚度 Kp 必须在 0 和最大刚度之间",
    8: "MIT 阻尼 Kd 必须在 0 和最大阻尼之间",
    9: "没有待应用参数，请重新写入",
    10: "检查补偿阶次、系数和 200 mA 总幅值。改电机或编码器前请关闭并清零两组补偿",
}
VOLTAGE_PI_FIELDS = {
    Pidx.PARAM_DCLKP,
    Pidx.PARAM_DCLKI,
    Pidx.PARAM_QCLKP,
    Pidx.PARAM_QCLKI,
    Pidx.PARAM_CURRENT_FEEDFORWARD,
}


def check_mit_pair(gain, limit, values):
    value, maximum = values[gain], values[limit]
    if not 0 <= value <= maximum:
        raise ValueError(
            f"{PARAMETERS[gain].name} {value:g} 需在 0 到 {PARAMETERS[limit].name} "
            f"{maximum:g} 之间，请先调整上限或降低增益"
        )


class ParameterMixin:
    """负责参数批量读写、回读核对、位置限位采集及本地预设文件。"""

    def _capture_position_limit(self, protocol_id):
        if protocol_id not in (Pidx.PARAM_POS_MIN_LIMIT, Pidx.PARAM_POS_MAX_LIMIT):
            return
        if self._write_steps:
            self._host("正在写入参数，请稍后读取位置")
            return
        if self._position_limit_target is not None:
            if self._position_limit_timer.isActive():
                self._host("正在读取当前位置")
            else:
                self._host("位置读取已超时，收到迟到回包或重新连接后可重试")
            return
        if self._send_payload(CmdId.CMD_DATA_ASK, bytes([Didx.DATA_POSITION]), "读取当前位置"):
            self._position_limit_target = protocol_id
            self._position_limit_timer.start(1000)

    def _position_limit_timed_out(self):
        # 回包没有请求 ID，保留目标用于丢弃迟到回包。
        self._host("位置读取超时，收到迟到回包或重新连接后可重试")

    def _receive_position_limit(self, payload):
        protocol_id = self._position_limit_target
        self._position_limit_target = None
        if not self._position_limit_timer.isActive():
            return
        self._position_limit_timer.stop()
        value, size = codec.unpack_value(OBSDATA[Didx.DATA_POSITION], payload)
        if size != len(payload):
            raise ValueError("位置回包长度无效")
        self.config_page.set_protocol_parameter(protocol_id, value)
        self._host(f"{PARAMETERS[protocol_id].name}已填入 {value:.6g} rad，可核对后写入参数")

    def _read_parameter(self, protocol_id):
        if protocol_id == Pidx.PARAM_SINCOS_RATIO and not self._sc_ratio:
            self._host("SIN/COS \u6362\u76f8\u500d\u7387\u9700\u8981\u56fa\u4ef6 0.3.11+")
            return
        if protocol_id == Pidx.PARAM_SINCOS_CROSS and not self._sc_calibration:
            self._host("正交校正系数需要固件 0.3.7 或更新版本")
            return
        if protocol_id not in PARAMETERS or not self._connected:
            return
        if self._write_steps:
            self._host("参数写入期间无法单独读取")
            return
        self._reads[protocol_id] = PARAMETERS[protocol_id]
        if not self._read_timer.isActive():
            self._next_read()

    def _cancel_reads(self, reason=None):
        self._refresh_encoder = False
        self._read_timer.stop()
        if reason and self._reads:
            self._event(f"{reason}，尚有 {len(self._reads)} 项未确认")
        self._reads.clear()
        self._tuned_schedule = None

    def _next_read(self):
        # Keep one request outstanding, including refreshes after calibration.
        self._read_timer.stop()
        if not self._reads:
            if self._cal_queue and self._connected:
                step, cur = self._cal_queue.pop(0)
                QTimer.singleShot(150, lambda s=step, c=cur: self._run_cal_step(s, c))
            return
        meta = next(iter(self._reads.values()))
        if self._send_payload(CmdId.CMD_PARAM_READ, codec.pack_param_read(meta), f"读取参数 {meta.name}"):
            self._read_timer.start(1500)
        else:
            self._cancel_reads("参数读取入队失败")

    def _abort_write(self, reason):
        self._write_timer.stop()
        if self._write_steps:
            reason = f"{self._write_steps[-1][3]} · {reason}"
        self._write_steps.clear()
        self.config_page.set_write_busy(False)
        if self._pending_params:
            reason += "。参数尚未确认，请重写相关参数或核对配置后全部写入"
        self._event(reason)

    def _start_write(self, records):
        if not self._connected:
            self._host("设备未连接，请连接后写入")
            return
        if self._speed_test:
            self._host("请先结束速度测试，再写入参数")
            return
        if self._write_steps:
            self._host("正在" + self._write_steps[-1][3] + "，请稍候")
            return
        if self._reads or self._position_limit_timer.isActive():
            self._host("正在读取参数或位置，请稍后写入")
            return
        missing = self._pending_params.difference(meta.id for meta, _ in records)
        if missing:
            names = "、".join(PARAMETERS[i].name for i in sorted(missing)[:3])
            self._event(f"上次写入未确认，请先重写 {names} 或核对配置后全部写入")
            return
        steps = []
        ack = bytes([FbId.FB_EXECUTE])
        try:
            values = {meta.id: value for meta, value in records}
            ratio = values.get(Pidx.PARAM_VSCHED_RATIO)
            if ratio is not None and not 0 < ratio <= 1:
                raise ValueError("高速 Kp 比例必须大于 0 且不超过 1")
            start = values.get(Pidx.PARAM_VSCHED_START)
            end = values.get(Pidx.PARAM_VSCHED_END)
            if ((start is not None and not start >= 0) or
                    (end is not None and not end > (start or 0))):
                raise ValueError("Kp 调度起始速度须非负，结束速度须更高")
            self._mit_values = {}
            for gain, limit in MIT_PAIRS:
                for key in (gain, limit):
                    if key in values:
                        _, value = codec.unpack_param(codec.pack_param(PARAMETERS[key], values[key]))
                        self._mit_values[key] = value
                if gain in values and limit in values:
                    check_mit_pair(gain, limit, self._mit_values)
                elif gain in values or limit in values:
                    other = PARAMETERS[limit if gain in values else gain]
                    steps.append((CmdId.CMD_PARAM_READ, codec.pack_param_read(other), None,
                                  "预检 " + other.name))
            node = values.get(Pidx.PARAM_CAN_ID, 0)
            if type(node) is not int or not 0 <= node <= CAN_NODE_MASK:
                raise ValueError(f"CAN 节点 ID 必须为 0～{CAN_NODE_MASK} 的整数")
            for key in (Pidx.PARAM_CAN_RATE, Pidx.PARAM_CAN_MODE):
                option = values.get(key, 0)
                if type(option) is not int or not any(option == value for _, value in PARAMETERS[key].options):
                    raise ValueError("CAN 速率和应答模式只能选择已有选项")
            rated = values.get(Pidx.PARAM_MOTOR_RATED_CURRENT)
            maximum = values.get(Pidx.PARAM_MOTOR_MAX_CURRENT)
            if maximum is not None and not self._fixed_limits:
                raise ValueError("独立过流阈值需要 0.3.0 或更新的固件")
            if rated is not None and not 0 < rated <= 60:
                raise ValueError("额定电流应大于 0 且不超过 60 A")
            if maximum is not None and not maximum > 0:
                raise ValueError("电机最大电流应大于 0")
            if values.get(Pidx.PARAM_UNDERVOLTAGE_THRESHOLD, 12) < 12 or values.get(Pidx.PARAM_OVERVOLTAGE_THRESHOLD, 30) > 30:
                raise ValueError("电压保护阈值需在 12~30 V 内")
            if not 0 < values.get(Pidx.PARAM_OVERTEMP_THRESHOLD, 80) <= 80:
                raise ValueError("过温阈值应大于 0 且不超过 80 ℃")
            if rated is not None and maximum is not None and maximum < rated:
                raise ValueError("电机最大电流不能低于额定电流")
            if values.get(Pidx.PARAM_UNDERVOLTAGE_THRESHOLD, 12) >= values.get(Pidx.PARAM_OVERVOLTAGE_THRESHOLD, 30):
                raise ValueError("欠压阈值必须小于过压阈值")
            for meta, value in records:
                if not self._voltage_pi and meta.id in VOLTAGE_PI_FIELDS:
                    raise ValueError("电压型电流环需要 0.2.0 或更新的固件")
                if meta.id == Pidx.PARAM_CLBW_COEF and not 0 < value <= 1:
                    raise ValueError("电流环带宽系数必须大于 0 且不超过 1")
                raw = codec.pack_param(meta, value)
                steps.append((CmdId.CMD_PARAM_WRITE, raw, ack, "写入 " + meta.name))
                steps.append((CmdId.CMD_PARAM_READ, codec.pack_param_read(meta), raw, "核对 " + meta.name))
        except (TypeError, ValueError, OverflowError, struct.error) as error:
            self._event(f"参数预检失败：{error}")
            return
        if not steps:
            return
        self._refresh_map = any(key in values for key in MAP_FIELDS)
        self._refresh_gains = any(meta.id in (
            Pidx.PARAM_CLBW_COEF, Pidx.PARAM_DCLBW, Pidx.PARAM_QCLBW,
            Pidx.PARAM_MOTOR_RS, Pidx.PARAM_MOTOR_LD, Pidx.PARAM_MOTOR_LQ,
        ) for meta, _ in records)
        steps.append((CmdId.CMD_PARAM_WRITE, codec.special_request("CMD_PARAM_WRITE", "apply"),
                      ack, "应用参数"))
        # A different reply type separates retries from late parameter ACKs.
        steps.insert(0, (CmdId.CMD_DATA_ASK, bytes([Didx.DATA_MOTOR_STATE]),
                         bytes([eMotorState.MOTOR_IDLE]), "检查电机状态"))
        self.config_page.set_write_busy(True)
        self._write_steps = steps[::-1]
        self._advance_write()

    def _advance_write(self, reply=None):
        self._write_timer.stop()
        if reply is not None:
            cmd, payload, expected, _ = self._write_steps[-1]
            if expected is None:
                try:
                    meta, value = codec.unpack_param(reply)
                    self._mit_values[meta.id] = value
                    for gain, limit in MIT_PAIRS:
                        if meta.id in (gain, limit):
                            check_mit_pair(gain, limit, self._mit_values)
                except (ValueError, struct.error) as exc:
                    self._abort_write(f"{exc}，本次未写入")
                    return
            elif reply != expected:
                if cmd == CmdId.CMD_DATA_ASK:
                    state = self._option_text(Didx.DATA_MOTOR_STATE, reply[0]) if len(reply) == 1 else "未知"
                    reason = f"当前状态为{state}，请先释放电机，再重新写入"
                elif cmd == CmdId.CMD_PARAM_READ:
                    reason = "回读值与写入值不一致，已取消应用"
                elif payload == b"\xff":
                    if len(reply) == 2 and reply[0] == FbId.FB_FAILURE and reply[1] in APPLY_ERRORS:
                        self._pending_params.clear()
                        reason = APPLY_ERRORS[reply[1]]
                        if reply[1] != 9:
                            reason += "。本次更改已撤销，可读取设备参数核对"
                    else:
                        reason = "设备拒绝应用，回读可能仍为暂存值，请核对参数组合"
                else:
                    if self._new_param and reply == bytes([FbId.FB_FAILURE]):
                        self._pending_params.discard(payload[0])
                    reason = "设备拒绝写入，请核对参数和固件版本"
                self._abort_write(reason)
                return
            self._write_steps.pop()
        if not self._write_steps:
            self._pending_params.clear()
            self.config_page.set_write_busy(False)
            self._event("参数回读一致，应用成功")
            if self._refresh_map:
                self._event("正在回读低速补偿，核对开关后可保存参数")
                for key in MAP_FIELDS:
                    self._read_parameter(key)
            if self._refresh_gains:
                for parameter in (Pidx.PARAM_CLBW_COEF, Pidx.PARAM_DCLKP, Pidx.PARAM_DCLKI,
                                  Pidx.PARAM_QCLKP, Pidx.PARAM_QCLKI, Pidx.PARAM_CFALPHA):
                    self._read_parameter(parameter)
            return
        cmd, payload, _, description = self._write_steps[-1]
        if self._send_payload(cmd, payload, description):
            if cmd == CmdId.CMD_PARAM_WRITE and len(payload) > 1:
                self._new_param = payload[0] not in self._pending_params
                self._pending_params.add(payload[0])
            self._write_timer.start(1500)
        else:
            self._abort_write("发送失败，请检查连接")

    def _write_parameter(self, protocol_id, value):
        if protocol_id == Pidx.PARAM_SINCOS_RATIO and not self._sc_ratio:
            self._host("SIN/COS \u6362\u76f8\u500d\u7387\u9700\u8981\u56fa\u4ef6 0.3.11+")
            return
        if protocol_id == Pidx.PARAM_SINCOS_CROSS and not self._sc_calibration:
            self._host("正交校正系数需要固件 0.3.7 或更新版本")
            return
        if protocol_id in COEFFICIENTS:
            try:
                records = [(PARAMETERS[k], value if k == protocol_id else self.config_page.get_parameter(k))
                           for k in COEFFICIENTS]
            except (ValueError, TypeError) as error:
                self._event(f"补偿输入无效，{error}")
                return
            self._start_write(records)
        elif protocol_id in PARAMETERS:
            self._start_write([(PARAMETERS[protocol_id], value)])

    def _read_all_parameters(self):
        if not self._connected:
            self._host("未连接，忽略：轮询读取全部参数")
            return
        if self._reads or self._write_steps:
            self._host("参数传输中，请稍后重试")
            return
        params = sorted(PARAMETERS.values(), key=lambda item: item.id)
        if not self._sc_ratio:
            params = [meta for meta in params if meta.id != Pidx.PARAM_SINCOS_RATIO]
        if not self._sc_calibration:
            params = [meta for meta in params if meta.id != Pidx.PARAM_SINCOS_CROSS]
        if not self._fixed_limits:
            params = [meta for meta in params if meta.id != Pidx.PARAM_MOTOR_MAX_CURRENT]
        self._host(f"开始轮询读取 {len(params)} 个参数")
        self._reads.update((meta.id, meta) for meta in params)
        self._next_read()

    def _write_all_parameters(self):
        if not self._connected:
            self._host("未连接，忽略：写入全部参数")
            return
        try:
            records = [(PARAMETERS[p.protocol_id], p.value())
                       for p in self.config_page.parameters.values()
                       if not p.read_only and p.protocol_id in PARAMETERS
                       and (self._sc_ratio or p.protocol_id != Pidx.PARAM_SINCOS_RATIO)
                       and (self._sc_calibration or p.protocol_id != Pidx.PARAM_SINCOS_CROSS)]
        except (ValueError, TypeError) as error:
            self._event(f"参数预检失败：{error}")
            return
        self._start_write(records)

    def _reload_all_parameters(self):
        if not self._connected:
            self._host("未连接，忽略：重置全部参数")
            return
        self._send_payload(
            CmdId.CMD_PARAM_RELOAD,
            codec.special_request("CMD_PARAM_RELOAD", "all"),
            "重置全部参数",
        )

    def _default_parameter(self, protocol_id):
        meta = PARAMETERS.get(protocol_id)
        if not meta:
            return
        self.config_page.set_protocol_parameter(protocol_id, meta.default)
        self._host(f"{meta.name} 已恢复协议默认值：{parameter_text(meta, meta.default)}")

    def _parameter_changed(self, protocol_id, value):
        # UI 本地变更不立即下发，由写入按钮/全部写入触发。
        pass

    def _validation_failed(self, protocol_id, error):
        self._host(f"参数 {protocol_id} 校验失败：{error}")

    # ---------- 本地 JSON 预设 ----------
    def _refresh_configs(self, initial=False):
        names = self.config_store.names()
        current = self.config_page.config_file.currentText() or "default"
        if current not in names and names:
            current = "default" if "default" in names else names[0]
        self.config_page.set_config_files(names, current=current)
        if initial and "default" in names:
            self._load_config("default", announce=False)

    def _collect_config_values(self):
        values = {}
        for parameter in self.config_page.parameters.values():
            if parameter.read_only:
                continue
            meta = PARAMETERS.get(parameter.protocol_id)
            if not meta:
                continue
            try:
                values[meta.id_name] = parameter.value()
            except (TypeError, ValueError) as error:
                raise ValueError(f"{meta.name} 无效，未保存配置") from error
        return values

    def _load_config(self, name, announce=True):
        self.mechanical.invalidate("连接或配置变化，请重新采集。")
        try:
            values = self.config_store.load(name)
            # Validate the entire preset before changing any visible control.
            for parameter in self.config_page.parameters.values():
                meta = PARAMETERS.get(parameter.protocol_id)
                if meta and meta.id_name in values:
                    parameter.validate_value(values[meta.id_name])
        except Exception as error:
            self._host(f"加载配置失败：{error}")
            return
        if announce and not any(values.get(PARAMETERS[key].id_name) for key in VOLTAGE_PI_FIELDS
                                if key != Pidx.PARAM_CURRENT_FEEDFORWARD):
            self._host("配置缺少电压型 PI 增益，需要有效的双轴带宽和 RL 参数或重新标定")
        applied = 0
        for id_name, value in values.items():
            meta = PARAM_BY_NAME.get(id_name)
            if not meta:
                continue
            if self.config_page.set_protocol_parameter(meta.id, value):
                applied += 1
        if announce:
            self._host(f"已加载配置 {name}：{applied} 项")
            if ("PARAM_ROTOR_ENC" in values
                    and int(values["PARAM_ROTOR_ENC"]) == eEncList.ENC_SINCOS
                    and abs(float(values["PARAM_SINCOS_CROSS"])) >= 1):
                self._host("此配置缺少有效的 SIN/COS 正交校正系数，请重新校准编码器后再闭环运行")

    def _save_config_as(self):
        current = self.config_page.config_file.currentText() or "default"
        dialog = TextInputDialog("保存配置", "配置名称：", current, self.window)
        if dialog.exec_() != QDialog.Accepted:
            return
        name = dialog.value()
        try:
            self.config_store.save(name, self._collect_config_values())
        except Exception as error:
            self._host(f"保存配置失败：{error}")
            return
        self._refresh_configs()
        index = self.config_page.config_file.findText(name)
        if index >= 0:
            self.config_page.config_file.setCurrentIndex(index)
        self._host(f"配置已保存：{name}")

    def _delete_config(self):
        name = self.config_page.config_file.currentText()
        if not name:
            return
        if name == "default":
            self._host("default 配置受保护，不能删除")
            return
        from app.services import device_service as _ds
        box = _ds.MessageBox("删除配置", f"确定删除配置“{name}”吗？", self.window)
        if box.exec_() != QDialog.Accepted:
            return
        try:
            self.config_store.delete(name)
        except Exception as error:
            self._host(f"删除配置失败：{error}")
            return
        self._refresh_configs()
        self._host(f"配置已删除：{name}")
