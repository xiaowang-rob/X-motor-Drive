"""设备业务层：把 UI 信号接到串口、配置和命令 ID。"""

from pathlib import Path
import struct
from time import monotonic

from PyQt5.QtWidgets import QDialog
from PyQt5.QtCore import QObject, QTimer, QProcess
from qfluentwidgets import FluentIcon as FIF, MessageBox
from app.mechanical import Capture

from protocol import (
    CAN_NODE_MASK,
    CmdId,
    FbId,
    PARAMETERS,
    PARAM_BY_NAME,
    Pidx,
    Didx,
    OBSDATA,
    eMotorState,
)
from app.dialogs import TextInputDialog
from app.parameter_input import parameter_text
from app.services.config_store import ConfigStore
from app.services.serial_service import SerialService
from app.services import payload_codec as codec

CONFIG_DIR = Path(__file__).resolve().parents[2] / "config"
STATUS_CHANNELS = (
    Didx.DATA_MOTOR_STATE,
    Didx.DATA_FAULT,
    Didx.DATA_VBUS,
    Didx.DATA_DRIVER_TEMP,
)


# 心跳位图中的非故障警告，可按固件协议扩展。
WARNING_FLAGS = {1: "电流满载", 2: "速度满载", 4: "位置限幅"}
VOLTAGE_PI_FIELDS = {Pidx.PARAM_DCLKP, Pidx.PARAM_DCLKI, Pidx.PARAM_QCLKP,
                     Pidx.PARAM_QCLKI, Pidx.PARAM_CURRENT_FEEDFORWARD}

# dfu-util 烧录超时保护：超时后终止进程，避免烧录按钮永久锁死。
FLASH_TIMEOUT_MS = 120_000


class DeviceService(QObject):
    def __init__(self, window):
        super().__init__(window)
        self.window = window
        self.status = window.top_area
        self.terminal = window.terminal_page
        self.config_page = window.config_page
        self.control_page = window.control_page
        self.mechanical = Capture()
        self._mechanical_rx = 0.
        self._read_model = False
        self._sweep_waiting = False
        self._sweep_fit = False
        self._sweep_timer = QTimer(self)
        self._sweep_timer.setSingleShot(True)
        self._sweep_timer.timeout.connect(lambda: self._abort_sweep("主动辨识超时"))
        self.pages = (self.config_page, self.control_page)

        self.serial = SerialService(self)
        self.config_store = ConfigStore(CONFIG_DIR)
        self._restart_on_save = False
        self._fixed_limits = False
        self._voltage_pi = False
        self._connected = False
        self._timed_stream = True
        self._paired_stream = self.serial.is_usb
        self._handshake = QTimer(self)
        self._handshake.setSingleShot(True)
        self._handshake.timeout.connect(lambda: self.serial.request_close("握手超时"))
        self._reads = {}
        self._read_timer = QTimer(self)
        self._read_timer.setSingleShot(True)
        self._read_timer.timeout.connect(lambda: self._cancel_reads("参数读取超时"))
        self._write_steps = []
        self._write_locked = False
        self._write_timer = QTimer(self)
        self._write_timer.setSingleShot(True)
        self._write_timer.timeout.connect(lambda: self._abort_write("参数响应超时"))
        self._cmd_names = self._build_cmd_names()
        self._wave_map = {}
        self._stream_channels = []
        self._rows_by_channel = {}
        self._stream_pending = None
        self._stream_active_layout = ()
        self._position_limit_target = None
        self._position_limit_timer = QTimer(self)
        self._position_limit_timer.setSingleShot(True)
        self._position_limit_timer.timeout.connect(self._position_limit_timed_out)

        self._rate_start = (monotonic(), 0)
        self._stream_timer = QTimer(self)
        self._stream_timer.setInterval(16)
        self._stream_timer.timeout.connect(self._drain_stream)
        self._stream_reply_timer = QTimer(self)
        self._stream_reply_timer.setSingleShot(True)
        self._stream_reply_timer.timeout.connect(self._stream_subscription_timed_out)
        self._psif_deadline = 0.0
        self._psif_timer = QTimer(self)
        self._psif_timer.setInterval(100)
        self._psif_timer.timeout.connect(self._poll_psif)
        self._flash_process = None
        self._flash_timer = QTimer(self)
        self._flash_timer.setSingleShot(True)
        self._flash_timer.timeout.connect(self._flash_timed_out)
        self._wire()
        self._refresh_configs(initial=True)
        self._enable_controls()
        self._host("上位机就绪")

    def _enable_controls(self):
        """UI 操作始终可用；未连接时业务层记录并忽略，避免按钮全灰。"""
        for page in self.pages:
            page.set_device_enabled(True)
        self.status.system_reset_button.setEnabled(True)
        self.status.reset_button.setEnabled(True)

    @staticmethod
    def _build_cmd_names():
        names = {}
        for name in dir(CmdId):
            if name.startswith("_"):
                continue
            value = getattr(CmdId, name)
            if isinstance(value, int):
                names.setdefault(value, name)
        return names

    # ---------- 信号连接 ----------
    def _wire(self):
        self.status.connect_but.clicked.connect(self._toggle_connection)
        self.status.action_requested.connect(self._handle_status_action)
        self.status.com_port.currentIndexChanged.connect(self._sync_connect_button)
        self.status.firmware_file.file_selected.connect(
            lambda path: self._host(f"已选择固件：{path}")
        )

        self.serial.ports_changed.connect(self._on_ports_changed)
        self.serial.busy_changed.connect(self._transition_changed)
        self.serial.connected.connect(self._on_connected)
        self.serial.disconnected.connect(self._on_disconnected)
        self.serial.frame_received.connect(self._on_frame)
        self.serial.log.connect(self._host)
        self.serial.error.connect(self._event)

        for page in self.pages:
            page.parameter_read_requested.connect(self._read_parameter)
            page.parameter_write_requested.connect(self._write_parameter)
            page.parameter_default_requested.connect(self._default_parameter)
            page.parameter_changed.connect(self._parameter_changed)
            page.validation_failed.connect(self._validation_failed)
            page.action_requested.connect(
                lambda action, payload, p=page: self._handle_action(p, action, payload)
            )

    # ---------- 连接 ----------
    def _on_ports_changed(self, entries):
        combo = self.status.com_port
        current = combo.currentData()
        current_device = current.get("device") if isinstance(current, dict) else None
        combo.blockSignals(True)
        combo.clear()
        if entries:
            for entry in entries:
                combo.addItem(entry["display"], userData=entry)
            if current_device:
                for index in range(combo.count()):
                    data = combo.itemData(index)
                    if isinstance(data, dict) and data.get("device") == current_device:
                        combo.setCurrentIndex(index)
                        break
        else:
            combo.addItem("未选择端口", userData=None)
        combo.blockSignals(False)
        self._sync_connect_button()

    def _sync_connect_button(self):
        if self._connected:
            self.status.connect_but.setEnabled(True)
            return
        data = self.status.com_port.currentData()
        self.status.connect_but.setEnabled(isinstance(data, dict))

    def _transition_changed(self, busy):
        if busy:
            self.status.connect_but.setEnabled(False)
        else:
            self._sync_connect_button()

    def _toggle_connection(self):
        if self.serial.is_connected:
            self.serial.request_close("手动断开")
            return
        entry = self.status.com_port.currentData()
        if not isinstance(entry, dict):
            self._host("请选择可用设备")
            return
        self.serial.request_open(entry)

    def _on_connected(self, entry):
        self._restart_on_save = False
        self._handshake.start(1500)
        self._timed_stream = True
        self._paired_stream = self.serial.is_usb
        self.status.connect_but.setIcon(FIF.CLOSE)
        self.status.connect_but.setToolTip("断开设备")
        self.status.connect_but.setAccessibleName("断开设备")
        self.status.com_port.setEnabled(False)
        self.status.connect_but.setEnabled(True)
        self._enable_controls()
        self._host(f"正在握手：{entry.get('display', entry.get('device'))}")

    def _on_disconnected(self, reason):
        self._sweep_timer.stop()
        self._sweep_fit = False
        self._read_model = False
        self.mechanical.invalidate("连接或配置变化，请重新采集。")
        self._handshake.stop()
        self._cancel_reads()
        self._write_timer.stop()
        self._write_steps.clear()
        self._write_locked = False
        self._set_psif_running(False)
        self._connected = False
        self._position_limit_timer.stop()
        self._position_limit_target = None
        self._wave_map = {}
        self._stream_channels = []
        self._rows_by_channel = {}
        self._stream_pending = None
        self._stream_active_layout = ()
        self._stream_timer.stop()
        self._stream_reply_timer.stop()
        self.control_page.reset_stream()
        self._clear_status()
        self._fixed_limits = False
        self._voltage_pi = False
        self.status.set_firmware_version("—")
        self.status.connect_but.setIcon(FIF.LINK)
        self.status.connect_but.setToolTip("连接设备")
        self.status.connect_but.setAccessibleName("连接设备")
        self.status.com_port.setEnabled(True)
        self._enable_controls()
        self._sync_connect_button()
        self._event(f"已断开：{reason}")

    # ---------- 接收 ----------
    def _on_frame(self, cmd_id, payload):
        if cmd_id == CmdId.CMD_MECH_TUNNING and self._sweep_timer.isActive():
            if self._sweep_waiting:
                self._abort_sweep("校准响应时序异常")
                return
            try:
                failure = codec.unpack_calibration_feedback(payload)
            except ValueError as error:
                self._abort_sweep(str(error))
                return
            self._sweep_timer.stop()
            if failure:
                self.mechanical.invalidate(failure)
                self._event(f"主动辨识失败：{failure}")
            else:
                self._drain_stream()
                self._sweep_fit = True
            self._wave_map = {}
            self._set_subscription()
            return
        if cmd_id == CmdId.CMD_FAULT_LOG:
            text = self._decode_text(payload)
            self._terminal(text)
            self._host(text)
            return
        if cmd_id == CmdId.CMD_CORE_NRST:
            ok = payload == bytes([FbId.FB_EXECUTE])
            self._event("错误已清除" if ok else "清除失败，请检查故障和电机状态")
            return
        name = self._cmd_names.get(cmd_id, f"0x{cmd_id:02X}")
        try:
            if cmd_id == CmdId.CMD_SPEED_RIPPLE:
                self.control_page.ripple_reply(payload)
                return
            if cmd_id == CmdId.CMD_DATA_STREAM:
                return
            if cmd_id == CmdId.CMD_HEARTBEAT:
                self._handle_heartbeat(payload)
                return

            if cmd_id == CmdId.CMD_DATA_STREAM_SET:
                self._finish_subscription(payload)
                return

            if cmd_id == CmdId.CMD_DATA_ASK and self._position_limit_target is not None:
                self._receive_position_limit(payload)
                return

            if self._write_steps and cmd_id == self._write_steps[-1][0]:
                expected = self._write_steps[-1][2]
                if cmd_id != CmdId.CMD_PARAM_READ or payload[:1] == expected[:1]:
                    self._advance_write(payload)
                    return

            if cmd_id == CmdId.CMD_PARAM_READ:
                if not self._reads or payload[:1] != bytes([next(iter(self._reads))]):
                    return
                try:
                    meta, value = codec.unpack_param(payload)
                    if not self._voltage_pi and meta.id in VOLTAGE_PI_FIELDS:
                        self._host("旧固件的归一化增益不导入电压环参数")
                        return
                    self.config_page.set_protocol_parameter(meta.id, value)
                    self._host(f"读取 {meta.name} = {parameter_text(meta, value)}")
                finally:
                    if self._reads:
                        self._reads.pop(next(iter(self._reads)))
                        self._next_read()
                return

            if cmd_id in (
                CmdId.CMD_PARAM_WRITE,
                CmdId.CMD_PARAM_SAVE,
                CmdId.CMD_PARAM_RELOAD,
            ):
                if payload:
                    ok = payload[0] == FbId.FB_EXECUTE
                    if ok and cmd_id == CmdId.CMD_PARAM_RELOAD:
                        self._load_config("default", announce=True)
                    if ok and cmd_id != CmdId.CMD_PARAM_WRITE and self._restart_on_save:
                        self.serial.request_close(f"{name}成功，设备重启后请手动连接")
                        return
                    report = self._host if ok and cmd_id == CmdId.CMD_PARAM_WRITE else self._event
                    report(f"{name}：{'成功' if ok else '失败'}")
                return

            if cmd_id == CmdId.CMD_RL_DIAGNOSTIC:
                (failure, flags, r_status, l_status, rs, l0, resid, stage, peak,
                 limit) = codec.unpack_rl_diagnostic(payload)
                if flags & 4:
                    r_failure = {2: "交流电流不足", 3: "两半窗不一致", 4: "电阻或残差超限"}
                    r_quality = "有效" if flags & 1 else r_failure.get(r_status, f"未通过（{r_status}）")
                    l_quality = "有效" if flags & 2 else f"未通过（{l_status}）"
                    self._event(
                        f"RL 参数诊断  上限={limit:g} A，Rs={rs * 1000:.2f} mΩ / {r_quality}，"
                        f"L0={l0 * 1e6:.1f} µH / {l_quality}，R 残差={resid:.1%}，峰值={peak:.2f} A"
                    )
                elif failure:
                    if peak > 0:
                        stages = ("激励前", "R 建立", "R 测量", "L 等待", "L 750 Hz", "L 1000 Hz")
                        stage_name = stages[stage] if stage < len(stages) else str(stage)
                        failure += f"，阶段 {stage_name}，相电流 {peak:.2f} A，上限 {limit:g} A"
                    self._event(f"RL 参数诊断失败：{failure}")
                return

            if cmd_id == CmdId.CMD_PSIF_TUNNING and payload[1:2] == b"\xb6":
                self._receive_psif(payload)
                return

            if cmd_id in codec.CALIBRATION_FIELDS:
                failure = codec.unpack_calibration_feedback(payload)
                if failure is not None:
                    self._event(f"{name} 失败：{failure}")
                elif cmd_id == CmdId.CMD_PID_TUNNING:
                    self._event("控制器校准完成，已应用到 RAM，正在回读增益和滤波系数")
                    for parameter in (Pidx.PARAM_DCLKP, Pidx.PARAM_DCLKI,
                                      Pidx.PARAM_QCLKP, Pidx.PARAM_QCLKI,
                                      Pidx.PARAM_CFALPHA, Pidx.PARAM_VLKP, Pidx.PARAM_VLKI):
                        self._read_parameter(parameter)
                    if self._read_model:
                        self._read_model = False
                        self._read_parameter(Pidx.PARAM_MOTOR_J)
                        self._read_parameter(Pidx.PARAM_MOTOR_B)
                elif cmd_id == CmdId.CMD_RL_TUNNING:
                    self._event("RL 校准完成，Rs、电感和电流环增益已应用，可核对后保存")
                    for parameter in (
                        Pidx.PARAM_MOTOR_RS, Pidx.PARAM_MOTOR_LD, Pidx.PARAM_MOTOR_LQ,
                        Pidx.PARAM_CLBW_COEF, Pidx.PARAM_DCLBW, Pidx.PARAM_QCLBW,
                        Pidx.PARAM_DCLKP, Pidx.PARAM_DCLKI, Pidx.PARAM_QCLKP,
                        Pidx.PARAM_QCLKI, Pidx.PARAM_CFALPHA,
                    ):
                        self._read_parameter(parameter)
                elif cmd_id == CmdId.CMD_OBS_TUNNING:
                    self._event("SPI 编码器校准完成，方向和零偏已应用，可核对后保存")
                    self._read_parameter(Pidx.PARAM_THETA_OFFSET)
                    self._read_parameter(Pidx.PARAM_POSITIVE_DIR)
                else:
                    self._event(f"{name} 成功")
                return

            if cmd_id == CmdId.CMD_ASK_DEVICE_MESSAGE:
                text = self._decode_text(payload)
                if text:
                    self._host(f"{name}: {text}")
                return

            if cmd_id == CmdId.CMD_CONNECT:
                app, hw_min, hw_max = codec.unpack_connect_versions(payload)
                if self._handshake.isActive():
                    versions = struct.unpack("<III", payload)
                    if max(versions) > 0xFFFFFF or versions[1] > versions[2]:
                        self.serial.request_close("握手版本范围无效")
                        return
                    self._handshake.stop()
                    self._restart_on_save = versions[0] >= 0x000301
                    self._fixed_limits = versions[0] >= 0x000300
                    self._connected = self.serial.confirm_handshake(limit_flags=self._fixed_limits)
                    self._set_subscription()
                self._voltage_pi = struct.unpack_from("<I", payload)[0] >= 0x000200
                self.status.set_firmware_version(app)
                self._event(f"固件版本 {app}，支持硬件版本 {hw_min} ~ {hw_max}")
                return

            if payload and payload[0] in (FbId.FB_EXECUTE, FbId.FB_FAILURE):
                result = "成功" if payload[0] == FbId.FB_EXECUTE else "失败"
                report = self._event if payload[0] == FbId.FB_FAILURE else self._host
                report(f"{name}：{result}")
                return

        except (TypeError, ValueError, struct.error) as error:
            self._event(f"解析 {name} 失败：{error}")

    @staticmethod
    def _decode_text(payload):
        return payload.rstrip(b"\x00\xff").decode("utf-8", errors="ignore").strip()

    def _handle_heartbeat(self, payload):
        """传输层独立检查心跳，界面只更新状态。"""
        status_values = codec.unpack_heartbeat(payload)
        if status_values[1] and self.mechanical.kt is not None:
            self.mechanical.invalidate("检测到设备故障，请重新采集。")
        for channel_id, value in zip(STATUS_CHANNELS, status_values):
            self._update_observed(channel_id, value)
        self.status.set_motor_output(*status_values[5:8])
        flags = status_values[8] if len(status_values) > 8 else 0
        labels = [label for bit, label in WARNING_FLAGS.items() if flags & bit]
        self.status.update_status({"warnings": "/".join(labels) if labels else "—"})

    def _drain_stream(self):
        if self._stream_pending is not None:
            return
        frames, dropped = self.serial.take_stream_frames()
        now = monotonic()
        since, initial = self._rate_start
        if now - since >= 0.5:
            received, overruns, errors, seq, tick, gaps = self.serial.stream_stats()
            rate = (received - initial) / (now - since)
            self._rate_start = (now, received)
            self.control_page.set_stream_rate(rate)
            mode = "A2 双采样" if self._paired_stream else "A1 单采样" if self._timed_stream else "基础格式"
            self.control_page.stream_status.setToolTip(
                f"{mode} · 有效接收 {rate:.1f} 点/秒/通道\n"
                f"本次连接累计序号缺口 {gaps} 点（基础格式无法统计）\n"
                f"电脑缓存溢出 {overruns} 点，解码异常 {errors} 包\n"
                "横轴按接收点排列，缺点不占位"
                + (f"\n设备序号 {seq}，调度时刻 {tick} ms" if seq is not None else ""))
        if self._stream_channels == self.mechanical.channels and self.mechanical.kt is not None:
            self.mechanical.append(frames, dropped)
            if self._sweep_timer.isActive():
                self._sweep_samples(frames)
            return
        if self._sweep_timer.isActive() and self.mechanical.error:
            self._abort_sweep(self.mechanical.error)
            return
        if dropped:
            self.control_page.record_stream_loss(dropped)
        if not frames or not self._stream_channels:
            return
        if self.serial.is_usb and self._timed_stream and self.control_page.ripple_capture is not None:
            from app.ripple import CHANNELS
            if self._stream_channels == CHANNELS:
                self.control_page.ripple_capture.extend(frames)
        for channel, values in zip(self._stream_channels, zip(*frames)):
            self.control_page.add_wave_batch(self._rows_by_channel[channel], values)

    def _update_observed(self, channel_id, value):
        if channel_id == Didx.DATA_MOTOR_STATE:
            self.status.update_status({"state": self._option_text(channel_id, value)})
        elif channel_id == Didx.DATA_FAULT:
            fault = self._option_text(channel_id, value)
            if value and fault != self.status.error:
                self._terminal(f"电机故障：{fault}")
            self.status.update_status({"error": fault})
        elif channel_id == Didx.DATA_VBUS:
            self.status.update_status({"voltage": f"{float(value):.2f} V"})
        elif channel_id == Didx.DATA_DRIVER_TEMP:
            text = "无效" if value == 255 else f"{float(value):.1f} °C"
            self.status.update_status({"temperature": text})

    @staticmethod
    def _option_text(channel_id, value):
        meta = OBSDATA.get(channel_id)
        if meta and meta.options:
            for text, option_value in meta.options:
                if option_value == value:
                    return text
        return str(value)

    # ---------- 参数 ----------
    def _capture_position_limit(self, protocol_id):
        if protocol_id not in (Pidx.PARAM_POS_MIN_LIMIT, Pidx.PARAM_POS_MAX_LIMIT):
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
        if protocol_id not in PARAMETERS or not self._connected:
            return
        if self._write_steps:
            self._host("参数写入期间无法单独读取")
            return
        self._reads[protocol_id] = PARAMETERS[protocol_id]
        if not self._read_timer.isActive():
            self._next_read()

    def _cancel_reads(self, reason=None):
        self._read_timer.stop()
        if reason and self._reads:
            self._event(f"{reason}，尚有 {len(self._reads)} 项未确认")
        self._reads.clear()

    def _next_read(self):
        # Keep one request outstanding, including refreshes after calibration.
        self._read_timer.stop()
        if not self._reads:
            return
        meta = next(iter(self._reads.values()))
        if self._send_payload(CmdId.CMD_PARAM_READ, codec.pack_param_read(meta), f"读取参数 {meta.name}"):
            self._read_timer.start(1500)
        else:
            self._cancel_reads("参数读取入队失败")

    def _abort_write(self, reason):
        self._write_timer.stop()
        self._write_steps.clear()
        self._write_locked = True
        self._event(f"{reason}，设备可能已部分写入，请重连并核对参数")

    def _start_write(self, records):
        if self._reads:
            self._host("正在读取参数，请稍后写入")
            return
        if not self._connected or self._write_steps or self._write_locked:
            self._host("参数写入不可用，请检查连接及当前写入状态")
            return
        steps = []
        ack = bytes([FbId.FB_EXECUTE])
        try:
            values = {meta.id: value for meta, value in records}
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
        self._refresh_gains = any(meta.id in (
            Pidx.PARAM_CLBW_COEF, Pidx.PARAM_DCLBW, Pidx.PARAM_QCLBW,
            Pidx.PARAM_MOTOR_RS, Pidx.PARAM_MOTOR_LD, Pidx.PARAM_MOTOR_LQ,
        ) for meta, _ in records)
        steps.append((CmdId.CMD_PARAM_WRITE, codec.special_request("CMD_PARAM_WRITE", "apply"),
                      ack, "应用参数"))
        self._write_steps = steps[::-1]
        self._advance_write()

    def _advance_write(self, reply=None):
        self._write_timer.stop()
        if reply is not None:
            _, _, expected, description = self._write_steps.pop()
            if reply != expected:
                self._abort_write(description + "失败")
                return
        if not self._write_steps:
            self._event("参数回读一致，应用成功")
            if self._refresh_gains:
                for parameter in (Pidx.PARAM_CLBW_COEF, Pidx.PARAM_DCLKP, Pidx.PARAM_DCLKI,
                                  Pidx.PARAM_QCLKP, Pidx.PARAM_QCLKI, Pidx.PARAM_CFALPHA):
                    self._read_parameter(parameter)
            return
        cmd, payload, _, description = self._write_steps[-1]
        if self._send_payload(cmd, payload, description):
            self._write_timer.start(1500)
        else:
            self._abort_write(description + "入队失败")

    def _write_parameter(self, protocol_id, value):
        if protocol_id in PARAMETERS:
            self._start_write([(PARAMETERS[protocol_id], value)])

    def _read_all_parameters(self):
        if not self._connected:
            self._host("未连接，忽略：轮询读取全部参数")
            return
        if self._reads or self._write_steps:
            self._host("参数传输中，请稍后重试")
            return
        params = sorted(PARAMETERS.values(), key=lambda item: item.id)
        if not self._fixed_limits:
            params = [meta for meta in params if meta.id != Pidx.PARAM_MOTOR_MAX_CURRENT]
        self._host(f"开始轮询读取 {len(params)} 个参数")
        self._reads.update((meta.id, meta) for meta in params)
        self._next_read()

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

    # ---------- 页面动作 ----------
    def _handle_action(self, page, action, payload):
        payload = payload or {}
        if page is self.config_page:
            self._handle_config_action(action, payload)
        elif page is self.control_page:
            self._handle_control_action(action, payload)

    def _abort_sweep(self, reason):
        self._sweep_timer.stop()
        self._sweep_fit = False
        self.mechanical.invalidate(reason)
        if not self._sweep_waiting:
            self._send_empty(CmdId.CMD_DISABLE, "中止主动辨识")
        self._wave_map = {}
        self._set_subscription()
        self._event(reason + "，请确认电机已释放。")

    def _start_sweep(self, current, *, low_speed=False):
        if not self._timed_stream or self._stream_channels or self._stream_pending is not None or self._wave_map:
            raise ValueError("请先暂停波形并确认 USB 定时采样可用。")
        if self._reads or self._write_steps or self._sweep_timer.isActive():
            raise ValueError("请等待当前操作完成。")
        kt = self.config_page.get_parameter(Pidx.PARAM_MOTOR_KE)
        self._verify_low_speed = low_speed
        self._sweep_request = codec.pack_mechanical_sweep(kt, current, low_speed=low_speed)
        self.mechanical.start(kt, low_speed=low_speed)
        self._sweep_waiting = True
        self._sweep_fit = False
        self._mechanical_rx = monotonic()
        self._wave_map = dict(enumerate(self.mechanical.channels))
        self._sweep_timer.start(1500)
        self._set_subscription()
        if self._stream_pending is None:
            self._abort_sweep("未能订阅辨识波形")

    def _sweep_samples(self, frames):
        capture = self.mechanical
        now = monotonic()
        if capture.error or now - self._mechanical_rx > .25:
            self._abort_sweep(capture.error or "主动辨识波形超时")
            return
        if frames:
            self._mechanical_rx = now
        if not self._sweep_waiting or len(capture.frames) < 100:
            return
        try:
            if (any(abs(v) > 1 for v, _, _ in capture.frames) or
                    capture.kt != self.config_page.get_parameter(Pidx.PARAM_MOTOR_KE)):
                raise ValueError("请先停机并核对 Kt")
            request = self._sweep_request
        except ValueError as error:
            self._abort_sweep(str(error))
            return
        capture.frames.clear()
        if not self._send_payload(CmdId.CMD_MECH_TUNNING, request, "主动机械辨识"):
            self._abort_sweep("启动辨识失败")
            return
        self._sweep_waiting = False
        self._sweep_timer.start(5500)
        self._event("控制器校准中，可用释放电机中止。")

    def _confirm_sweep(self):
        page = self.config_page
        kt = page.get_parameter(Pidx.PARAM_MOTOR_KE)
        if self._verify_low_speed:
            from app.mechanical import low_speed_report, order_fit, compensation_candidate
            if not self.mechanical.ready or self.mechanical.error:
                raise ValueError(self.mechanical.error or "低速验证采集未完成")
            report = low_speed_report(self.mechanical.frames, self.mechanical.dt)
            for target, mean, ripple, minimum, freq, order, ok in report:
                if order:
                    self._event(f"{target} rad/s 速度波动主频 {freq} Hz，约每转 {order:.1f} 次")
                self._event(f"低速验证 {target} rad/s · 均值 {mean:.2f} · 标准差 {ripple:.2f} · "
                            f"最低百毫秒均速 {minimum:.2f} · {'通过' if ok else '未通过'}")
            try:
                terms = order_fit(self.mechanical.frames, self.mechanical.dt,
                                  page.get_parameter(Pidx.PARAM_MOTOR_POLEPAIRS), kt,
                                  page.get_parameter(Pidx.PARAM_MOTOR_J),
                                  page.get_parameter(Pidx.PARAM_MOTOR_B))
                for term in terms:
                    self._event(f"{term.target} rad/s · {term.order} 阶等效扰动电流 · "
                                f"cos {term.cosine*1000:.1f} / sin {term.sine*1000:.1f} mA · "
                                f"前后半段差 {term.spread*1000:.1f} mA")
                candidate = compensation_candidate(terms)
                self._event(f"补偿候选（阶次、cos mA、sin mA）{candidate}，未装载")
            except ValueError as error:
                self._event(f"未生成补偿候选：{error}")
            self._event("低速验证" + ("通过" if all(r[-1] for r in report) else "未通过") + "，详见日志，参数未修改。")
            return
        fit = self.mechanical.fit(kt)
        box = MessageBox("机械参数辨识",
                         f"转子侧 J = {fit.j:.6g} kg·m²\nB = {fit.b:.6g} N·m·s/rad\n"
                         f"Kt = {kt:.6g} N·m/A，残差 {fit.residual:.1%}，跨轮误差 {fit.prediction_error:.1%}\n"
                         f"Id 有效值 {fit.id_rms:.3f} A，峰值 {fit.id_peak:.3f} A，10 ms 均值峰值 {fit.id_filtered_peak:.3f} A\n"
                         + ("Id 原始纹波偏高，请核对反馈。\n" if fit.id_rms > .1 or fit.id_peak > .5 else "") +
                         "确认后将 J、B 和两环 PI 一起应用到设备 RAM。", self.window)
        box.yesButton.setText("整定并应用")
        box.cancelButton.setText("取消")
        if box.exec_():
            if not self.mechanical.ready or page.get_parameter(Pidx.PARAM_MOTOR_KE) != kt:
                raise ValueError("采集已失效，请重新校准。")
            data = codec.pack_calibration(CmdId.CMD_PID_TUNNING,
                                          dict(scope=2, kt=kt, j=fit.j, b=fit.b))
            self._send_payload(CmdId.CMD_PID_TUNNING, data, "控制器校准")

    def _handle_config_action(self, action, payload):
        if action == "load_config":
            self._load_config(self.config_page.config_file.currentText())
        elif action == "save_config_as":
            self._save_config_as()
        elif action == "delete_config":
            self._delete_config()
        elif action == "capture_position_limit":
            self._capture_position_limit(payload.get("id"))
        elif action == "read_parameters":
            self._read_all_parameters()
        elif action == "write_parameters":
            self._write_all_parameters()
        elif action == "save_to_device":
            self._send_empty(CmdId.CMD_PARAM_SAVE, "保存参数")
        elif action == "restore_defaults":
            self._reload_all_parameters()
        elif action == "calibrate":
            command = payload.get("command")
            if command in ("psif_start", "psif_status", "psif_stop"):
                self._psif_action(command)
                return
            try:
                if command == CmdId.CMD_PID_TUNNING and not (self._connected and self.serial.is_usb):
                    self._host("控制器校准需要 USB 连接")
                    return
                if command == CmdId.CMD_PID_TUNNING and payload.get("values", {}).get("scope") == 3:
                    self._start_sweep(payload["values"]["tune_current"], low_speed=True)
                    return
                if command == CmdId.CMD_PID_TUNNING and payload.get("values", {}).get("scope") == 2:
                    self._start_sweep(payload["values"]["tune_current"])
                    return
                precise = command == "rl_precision"
                if precise:
                    if not self._connected or not self.serial.is_usb:
                        self._host("精确RL校准需要 USB 连接")
                        return
                    command = CmdId.CMD_RL_TUNNING
                data = codec.pack_calibration(command, payload.get("values") or {})
                if precise:
                    data = b"\xa1" + data
            except (KeyError, TypeError, ValueError, OverflowError, struct.error) as error:
                self._host(f"校准输入无效：{error}")
                return
            self._send_payload(
                command, data,
                f"校准 {payload.get('scope')} / {payload.get('operation')}",
            )
        elif action == "calibration_invalid":
            self._host(f"校准输入无效：{payload.get('error')}")

    def _set_psif_running(self, running):
        if running:
            self._psif_timer.start()
        else:
            self._psif_timer.stop()
        self.config_page.motor_calibration.set_psif_running(running)

    def _psif_action(self, action):
        if not self._connected or not self.serial.is_usb:
            self._host("ψf 校准需要通过 USB 连接 XDr-S")
            return
        if action == "psif_start" and self._psif_timer.isActive():
            return
        request = {
            "psif_start": b"\xb6\x06",
            "psif_status": b"\xb6\x00",
            "psif_stop": b"\xb6\x03",
        }[action]
        if action == "psif_stop":
            self._set_psif_running(False)
        if self._send_payload(CmdId.CMD_PSIF_TUNNING, request, "ψf 校准"):
            if action == "psif_start":
                self._psif_deadline = monotonic() + 0.35
                self._set_psif_running(True)

    def _poll_psif(self):
        if monotonic() >= self._psif_deadline:
            self._psif_action("psif_stop")
            self._event("ψf 状态超时，已请求停止")
        elif not self.serial.send(CmdId.CMD_PSIF_TUNNING, b"\xb6\x00"):
            self._psif_action("psif_stop")

    def _receive_psif(self, payload):
        ack, _, result, mode, state, stage, windows, reason, *values = struct.unpack(
            "<8B10f", payload
        )
        psi, request, speed, frames, missed, peak, vdc, id_fb, iq_fb, _ = values
        if ack != FbId.FB_EXECUTE:
            self._set_psif_running(False)
            self._event(f"ψf 请求被拒绝（校准状态 {result}）")
            return
        if mode:
            self._psif_deadline = monotonic() + 0.35
            self._host(
                f"ψf 第 {stage + 1} 档（最多 4 档），窗口 {windows}，"
                f"ωe {speed:.1f} rad/s，iq {iq_fb:.2f}/{request:.2f} A"
            )
            return
        self._set_psif_running(False)
        states = ("已释放", "候选", "配置无效", "保护停机", "反馈无效",
                  "测量超时", "拟合失败", "已中止", "扫速完成", "校准完成")
        reasons = ("", "相电流超限", "母线电压超限", "超速", "母线数据过期", "配对帧缺失")
        status = states[state] if state < len(states) else str(state)
        detail = reasons[reason] if reason < len(reasons) else str(reason)
        if state == 9:
            detail = f"{psi * 1000:.4f} mWb（已应用到 RAM，核对后可保存）"
            self._read_parameter(Pidx.PARAM_MOTOR_PSIF)
        elif state == 1:
            detail = f"{psi:.6g} Wb（采集 {windows} 个窗口，未写入）"
        message = (
            f"ψf {status} {detail}，峰值 {peak:.2f} A，母线 {vdc:.2f} V，"
            f"id {id_fb:.2f} A，采样 {frames:.0f}，缺帧 {missed:.0f}"
        )
        self._event(message)

    def _handle_control_action(self, action, payload):
        if action == "ripple":
            if not self.serial.is_usb or not self._send_payload(CmdId.CMD_SPEED_RIPPLE, payload, "低速补偿 RAM"):
                self.control_page.ripple_reply(b"")
            return
        if action == "send_target":
            channel = payload.get("channel")
            command, data = self._build_target_payload(
                channel, payload.get("value", 0.0)
            )
            if command is None:
                self._host(f"未知目标通道：{channel}")
            else:
                self._send_payload(
                    command, data, f"发送目标 {channel} = {payload.get('value')}"
                )
        elif action == "wave_start":
            channels = payload.get("channels", [])
            self._wave_map = {int(row): int(channel_id) for row, channel_id in channels}
            self._set_subscription()
        elif action == "wave_stop":
            self._wave_map = {}
            self._set_subscription()
        elif action == "disable":
            self._send_empty(CmdId.CMD_DISABLE, "释放电机")
        elif action == "enable":
            self._send_enable_control()
        elif action == "set_zero":
            self._send_empty(CmdId.CMD_SET_ZERO_POS, "设置零点")

    def _build_target_payload(self, channel, value):
        mode = self.control_page.get_mode()
        value = float(value)
        if channel == "位置":
            if mode == eMotorState.MOTOR_MIT_MODE:
                return CmdId.CMD_MIT_CTRL, codec.pack_mit_ctrl(value)
            return CmdId.CMD_PID_POS_CTRL, codec.pack_single(value)
        if channel == "速度":
            return CmdId.CMD_PID_VEL_CTRL, codec.pack_single(value)
        if channel in ("电流", "力矩"):
            return CmdId.CMD_CUR_TAU_CTRL, codec.pack_current_torque(value)
        if channel in ("开环角度", "开环速度", "占空比"):
            if channel == "占空比":
                duty = value
                angle_or_velocity = self.control_page.openloop_control.value()
            else:
                duty = self.control_page.openloop_duty.value()
                angle_or_velocity = value
            return CmdId.CMD_OPENLOOP_CTRL, codec.pack_openloop_ctrl(
                duty, angle_or_velocity
            )
        return None, b""

    def _ctrl_config_payload(self, mode):
        """普通模式发送模式和子控制字节，MIT 另带刚度和阻尼。"""
        if mode == eMotorState.MOTOR_OPENLOOP:
            return codec.pack_ctrl_config(
                mode, self.control_page.openloop_kind.currentData()
            )
        if mode == eMotorState.MOTOR_CURRENT_MODE:
            return codec.pack_ctrl_config(
                mode, self.control_page.current_torque_kind.currentData()
            )
        if mode in (eMotorState.MOTOR_SPEED_MODE, eMotorState.MOTOR_POSITION_MODE):
            return codec.pack_ctrl_config(mode, 0)
        if mode == eMotorState.MOTOR_MIT_MODE:
            kp = self.config_page.get_parameter(Pidx.PARAM_MIT_KP)
            kd = self.config_page.get_parameter(Pidx.PARAM_MIT_KD)
            if kp < 0 or kd < 0:
                raise ValueError("刚度和阻尼必须非负")
            return codec.pack_ctrl_config_mit(kp, kd)
        return None

    def _send_enable_control(self):
        """使能：只发一次 CMD_CTRL_CONFIG 配置模式，不再补发目标值。"""
        mode = self.control_page.get_mode()
        try:
            payload = self._ctrl_config_payload(mode)
        except (KeyError, ValueError, TypeError, OverflowError, struct.error) as error:
            self._event(f"控制参数无效，未使能：{error}")
            return
        if payload is None:
            self._host("当前模式不支持使能，请选择控制模式")
            return
        self._send_payload(CmdId.CMD_CTRL_CONFIG, payload, "使能/配置控制模式")

    def _write_all_parameters(self):
        if not self._connected:
            self._host("未连接，忽略：写入全部参数")
            return
        try:
            records = [(PARAMETERS[p.protocol_id], p.value())
                       for p in self.config_page.parameters.values()
                       if not p.read_only and p.protocol_id in PARAMETERS]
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

    def _set_subscription(self):
        if self._sweep_timer.isActive() and self._wave_map != dict(enumerate(self.mechanical.channels)):
            self._abort_sweep("波形订阅已变化")
            return
        desired = tuple(self._wave_map.items())
        if not self._connected or self._stream_pending is not None or desired == self._stream_active_layout:
            return
        channels = tuple(dict.fromkeys(channel for _, channel in desired))[:codec.MAX_STREAM_CHANNELS]
        request = codec.pack_stream_set(channels)
        if channels and self._timed_stream:
            request += codec.STREAM_PAIR if self._paired_stream else codec.STREAM_TIMED
        if not self._send_payload(CmdId.CMD_DATA_STREAM_SET, request,
                                  f"订阅示波数据流 {len(channels)} 通道"):
            return
        self._stream_pending = (desired, channels)
        self._stream_timer.stop()
        self._stream_reply_timer.start(1000)
        self.control_page.set_stream_status("等待设备确认")

    def _stream_subscription_timed_out(self):
        self.control_page.set_stream_status("订阅超时")
        # Without a transaction ID a late ACK cannot be safely reused.
        self.serial.request_close("示波订阅超时，请重新连接")

    def _finish_subscription(self, payload):
        if self._stream_pending is None:
            return
        self._stream_reply_timer.stop()
        layout, channels = self._stream_pending
        self._stream_pending = None
        if channels and self._timed_stream and payload == bytes([FbId.FB_FAILURE]):
            if self._paired_stream:
                self._paired_stream = False
                self._host("设备不支持双采样，回退到单采样示波")
            else:
                self._timed_stream = False
                self._host("扩展示波订阅被拒绝，尝试基础格式")
            self._stream_active_layout = None
            self._set_subscription()
            return
        if payload != bytes((FbId.FB_EXECUTE,)):
            self._event("设备拒绝示波订阅")
            self.mechanical.invalidate("设备拒绝订阅，请重新采集。")
            self.control_page.set_stream_status("订阅未生效")
            self._stream_active_layout = None
            self._stream_channels = []
            return
        self._stream_active_layout = layout
        self._stream_channels = channels
        self.mechanical.subscription(channels, self._timed_stream, self._paired_stream)
        self._rows_by_channel = {
            channel: [row for row, selected in layout if selected == channel]
            for channel in channels
        }
        if tuple(self._wave_map.items()) != layout:
            self._set_subscription()
        elif channels:
            interval = 0.5 if self._paired_stream else 1
            if self._timed_stream and not self.serial.is_usb:
                interval = 4
            self.control_page.wave_canvas.set_sample_interval(interval)
            self.control_page.set_stream_status("采样中")
            self._rate_start = (monotonic(), self.serial.stream_stats()[0])
            self._stream_timer.start()
        else:
            self.control_page.set_stream_status("已暂停")
            if self._sweep_fit:
                self._sweep_fit = False
                try:
                    self._confirm_sweep()
                except ValueError as error:
                    self._event(str(error))

    # ---------- 本地配置 ----------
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
        box = MessageBox("删除配置", f"确定删除配置“{name}”吗？", self.window)
        if box.exec_() != QDialog.Accepted:
            return
        try:
            self.config_store.delete(name)
        except Exception as error:
            self._host(f"删除配置失败：{error}")
            return
        self._refresh_configs()
        self._host(f"配置已删除：{name}")

    # ---------- 状态栏动作 ----------
    def _handle_status_action(self, action):
        if action == "system_reset":
            self._send_empty(CmdId.CMD_SYSTEM_RESET, "系统复位")
        elif action == "core_reset":
            self._send_empty(CmdId.CMD_CORE_NRST, "清除错误")
        elif action == "flash_firmware":
            self._flash_firmware()

    # ---------- 固件烧录 ----------
    def _flash_firmware(self):
        """调用 dfu-util 烧录所选固件；设备需先进入 DFU/BL 模式。"""
        if self._flash_process is not None:
            self._host("烧录进行中，请等待完成")
            return
        path = self.status.firmware_file.firmware_path
        if not path:
            self._host("请先点击固件栏选择固件文件")
            return
        if not Path(path).is_file():
            self._host(f"固件文件不存在：{path}")
            return
        args = ["-a", "0", "-D", path]
        target = "自动搜索 DFU 设备"
        entry = self.status.com_port.currentData()
        if (
            isinstance(entry, dict)
            and entry.get("transport") == "usb"
            and str(entry.get("type", "")).endswith(" BL")
        ):
            target = f"{entry['vid']:04x}:{entry['pid']:04x}"
            args = ["-d", target, *args]
        process = QProcess(self)
        process.setProgram("dfu-util")
        process.setArguments(args)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(
            lambda p=process: self._read_flash_output(p)
        )
        process.finished.connect(
            lambda code, status, p=process: self._flash_finished(p, code, status)
        )
        process.errorOccurred.connect(
            lambda error, p=process: self._flash_error(p, error)
        )
        self._flash_process = process
        self._flash_timer.start(FLASH_TIMEOUT_MS)
        self.status.flash_but.setEnabled(False)
        self._event(f"开始烧录 {Path(path).name}（{target}）")
        process.start()

    def _read_flash_output(self, process):
        if process is not self._flash_process:
            return
        data = bytes(process.readAllStandardOutput()).decode("utf-8", errors="replace")
        for line in data.splitlines():
            if any(word in line.lower() for word in ("error", "fail", "cannot", "warning")):
                self.terminal.append_log(line, source="烧录")

    def _flash_error(self, process, error):
        if process is not self._flash_process:
            return
        if error == QProcess.FailedToStart:
            self._event("dfu-util 启动失败，请确认已安装并加入 PATH")
            self._finish_flash(process)

    def _flash_finished(self, process, code, exit_status):
        if process is not self._flash_process:
            return
        if exit_status == QProcess.NormalExit and code == 0:
            self._event("烧录完成")
        else:
            self._event(f"烧录失败（退出码 {code}）")
        self._finish_flash(process)

    def _flash_timed_out(self):
        process = self._flash_process
        if process is None:
            return
        self._event("烧录超时，已终止 dfu-util")
        process.kill()
        self._finish_flash(process)

    def _finish_flash(self, process):
        if process is not self._flash_process:
            return
        self._flash_timer.stop()
        self._flash_process = None
        process.deleteLater()
        self.status.flash_but.setEnabled(bool(self.status.firmware_file.firmware_path))

    def _clear_status(self):
        self.status.set_motor_output()
        self.status.update_status(
            {
                "voltage": "—",
                "temperature": "—",
                "state": "—",
                "error": "—",
                "warnings": "—",
            }
        )

    # ---------- 发送辅助 ----------
    def _send_empty(self, cmd_id, description):
        return self._send_payload(cmd_id, b"", description)

    def _send_payload(self, cmd_id, payload, description):
        if self._sweep_timer.isActive() and cmd_id != CmdId.CMD_DATA_STREAM_SET and not (
                self._sweep_waiting and cmd_id == CmdId.CMD_MECH_TUNNING):
            if cmd_id != CmdId.CMD_DISABLE:
                self._host("主动辨识中，请先释放电机")
                return False
            self._sweep_timer.stop()
            self.mechanical.invalidate("主动辨识已取消")
            self._wave_map = {}
            QTimer.singleShot(0, self._set_subscription)
        name = self._cmd_names.get(cmd_id, f"0x{cmd_id:02X}")
        if not self._connected:
            self._host(f"未连接，忽略：{description} ({name})")
            return False
        if cmd_id == CmdId.CMD_DISABLE:
            self._cancel_reads("释放中断了参数读取")
        if (cmd_id in codec.CALIBRATION_FIELDS and
                not (cmd_id == CmdId.CMD_PSIF_TUNNING and payload in (b"\xb6\x00", b"\xb6\x03")) and
                (self._reads or self._write_steps or self._write_locked)):
            self._host("参数传输未完成，校准未启动")
            return False
        if self._reads and cmd_id in (CmdId.CMD_PARAM_SAVE, CmdId.CMD_PARAM_RELOAD):
            self._host("参数读取中，请稍后保存或重置")
            return False
        if cmd_id == CmdId.CMD_DISABLE and self._write_steps:
            self._abort_write("释放中断了参数写入")
        if (self._write_steps or self._write_locked) and cmd_id in (
                CmdId.CMD_PARAM_SAVE, CmdId.CMD_PARAM_RELOAD, CmdId.CMD_CTRL_CONFIG,
                CmdId.CMD_OPENLOOP_CTRL, CmdId.CMD_CUR_TAU_CTRL, CmdId.CMD_PID_VEL_CTRL,
                CmdId.CMD_PID_POS_CTRL, CmdId.CMD_MIT_CTRL, CmdId.CMD_SPEED_RIPPLE):
            self._host("参数尚未核对完成，操作未发送")
            return False
        sent = self.serial.send(cmd_id, payload)
        if sent and cmd_id == CmdId.CMD_PID_TUNNING:
            self._read_model = payload[0] == 2
        self._host(
            f"已入队 {name}：{description} ({len(payload)}B)"
            if sent
            else f"发送失败：{description}"
        )
        return sent

    # ---------- 输出 ----------
    def _event(self, text):
        """关键事件保留在日志页，常规收发仅更新状态栏。"""
        self._host(text)
        self.terminal.append_host_log(text)

    def _host(self, text):
        self.status.set_host_text(str(text))

    def _terminal(self, text):
        self.terminal.append_log(str(text))
