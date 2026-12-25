"""设备业务层：把 UI 信号接到串口、配置和命令 ID。

本模块保留连接生命周期、协议帧总分发、状态栏/DFU 与底层发送；
具体业务按职责拆分为三个 Mixin：
- TelemetryMixin (telemetry_mixin.py)：心跳、示波订阅、数据流消费、速度阶跃测试
- ParameterMixin (parameter_mixin.py)：参数读写事务、校验应用、位置限位、本地 JSON 预设
- CalibrationMotionMixin (calibration_motion_mixin.py)：校准依赖链、机械扫频/低速补偿、控制使能与目标下发
"""

from pathlib import Path
import struct
from time import monotonic

from PyQt5.QtCore import QObject, QTimer, QProcess
from qfluentwidgets import FluentIcon as FIF, MessageBox
from app.mechanical import Capture
from app.ripple_trial import RippleTrial
from app.ripple import MAP_FIELDS

from protocol import (
    CmdId,
    FbId,
    PARAMETERS,
    Pidx,
    Didx,
    eMotorState,
    eCalibrationResult,
    eEncList,
)
from app.parameter_input import parameter_text
from app.services.config_store import ConfigStore
from app.services.serial_service import SerialService
from app.services import payload_codec as codec
from app.services.telemetry_mixin import TelemetryMixin, STATUS_CHANNELS, WARNING_FLAGS
from app.services.parameter_mixin import (
    ParameterMixin,
    MIT_PAIRS,
    APPLY_ERRORS,
    VOLTAGE_PI_FIELDS,
    check_mit_pair,
)
from app.services.calibration_motion_mixin import CalibrationMotionMixin

ENABLE_ERRORS = {
    "ENABLE=FAULT": "故障尚未清除，请核对设备错误",
    "ENABLE=BUSY": "电机未释放，请先释放再切换模式",
    "ENABLE=UV": "母线电压低于欠压阈值",
    "ENABLE=GATE": "驱动未就绪，请检查采样、供电和保护参数",
    "ENABLE=ENC": "编码器反馈未就绪",
    "ENABLE=KT": "设备转矩常数 Kt 必须大于 0，请校准磁链或写入实测 Kt",
    "ENABLE=CONFIG": "请检查电流环增益、编码器配置及当前模式参数",
}

CONFIG_DIR = Path(__file__).resolve().parents[2] / "config"

# dfu-util 烧录超时保护：超时后终止进程，避免烧录按钮永久锁死。
FLASH_TIMEOUT_MS = 120_000


class DeviceService(TelemetryMixin, ParameterMixin, CalibrationMotionMixin, QObject):
    def _message_box(self, title, content):
        return MessageBox(title, content, self.window)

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
        self._trial = None
        self._map_timer = QTimer(self)
        self._map_timer.setSingleShot(True)
        self._map_timer.timeout.connect(self._map_timeout)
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
        self._sc_calibration = False
        self._fixed_scan = False
        self._sc_ratio = False
        self._psif_trip_snapshot = False
        self._refresh_encoder = False
        self._voltage_pi = False
        self._connected = False
        self._timed_stream = True
        self._paired_stream = self.serial.is_usb
        self._speed_test = None
        self._speed_ready = 0
        self._speed_timer = QTimer(self)
        self._speed_timer.setInterval(50)
        self._speed_timer.timeout.connect(self._check_speed_test)
        self._handshake = QTimer(self)
        self._handshake.setSingleShot(True)
        self._handshake.timeout.connect(lambda: self.serial.request_close("握手超时"))
        self._reads = {}
        self._read_timer = QTimer(self)
        self._read_timer.setSingleShot(True)
        self._read_timer.timeout.connect(lambda: self._cancel_reads("参数读取超时"))
        self._write_steps = []
        self._pending_params = set()
        self._cal_done = set()
        self._cal_queue = []
        self._write_timer = QTimer(self)
        self._write_timer.setSingleShot(True)
        self._write_timer.timeout.connect(lambda: self._abort_write("响应超时"))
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
        self._clear_trial()
        self._sweep_timer.stop()
        self._sweep_fit = False
        self._read_model = False
        self.mechanical.invalidate("连接或配置变化，请重新采集。")
        self._handshake.stop()
        self._cancel_reads()
        self._write_timer.stop()
        self._write_steps.clear()
        self._pending_params.clear()
        self._cal_done.clear()
        self._cal_queue.clear()
        self.config_page.set_write_busy(False)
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
        self._speed_ready = 0
        if self._speed_test:
            self._finish_speed_test("连接中断，无法确认释放，请检查电机")
        self.control_page.reset_stream()
        self._clear_status()
        self._fixed_limits = False
        self._sc_calibration = False
        self._fixed_scan = False
        self._sc_ratio = False
        self._psif_trip_snapshot = False
        self._refresh_encoder = False
        self._voltage_pi = False
        self.status.set_firmware_version("—")
        self.config_page.set_adaptive_psif(False)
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
                self._clear_trial()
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
            if text in ENABLE_ERRORS:
                self._event("使能失败 · " + ENABLE_ERRORS[text])
                return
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
                if self._trial is not None:
                    self._trial_reply(payload)
                    return
                self.control_page.ripple_reply(payload)
                return
            if self._speed_test and cmd_id == CmdId.CMD_PID_VEL_CTRL and payload == bytes([FbId.FB_FAILURE]):
                self._finish_speed_test("设备拒绝速度指令")
                return
            if cmd_id == CmdId.CMD_DATA_STREAM:
                return
            if cmd_id == CmdId.CMD_HEARTBEAT:
                self._handle_heartbeat(payload)
                return

            if cmd_id == CmdId.CMD_DATA_STREAM_SET:
                self._finish_subscription(payload)
                return

            if cmd_id == CmdId.CMD_DATA_ASK and self._position_limit_target is not None and len(payload) == 4:
                self._receive_position_limit(payload)
                return

            if self._write_steps and cmd_id == self._write_steps[-1][0]:
                request = self._write_steps[-1][1]
                if cmd_id != CmdId.CMD_PARAM_READ or payload[:1] == request[:1]:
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
                    gains = getattr(self, "_tuned_schedule", None)
                    if gains is not None and meta.id in gains:
                        gains[meta.id] = value
                        if None not in gains.values():
                            self._tuned_schedule = None
                            kp = gains[Pidx.PARAM_VLKP]
                            if gains[Pidx.PARAM_VSCHED_ENABLE]:
                                high = kp * gains[Pidx.PARAM_VSCHED_RATIO]
                                start = gains[Pidx.PARAM_VSCHED_START]
                                end = gains[Pidx.PARAM_VSCHED_END]
                                self._event(f"速度环 Kp 在 {start:g}～{end:g} rad/s 从 {kp:.6g} 线性降至 {high:.6g}，Ki 按电机模型限幅，仅降低过高的积分增益")
                            else:
                                self._event(f"速度环 Kp 固定为 {kp:.6g}，调度关闭")
                    if self._refresh_encoder and meta.id == Pidx.PARAM_ROTOR_ENC:
                        self._refresh_encoder = False
                        if value == eEncList.ENC_SINCOS:
                            for field in (Pidx.PARAM_SIN_AMP, Pidx.PARAM_COS_AMP,
                                          Pidx.PARAM_SIN_OFFSET, Pidx.PARAM_COS_OFFSET,
                                          Pidx.PARAM_SINCOS_CROSS):
                                self._reads[field] = PARAMETERS[field]
                            if self._sc_ratio:
                                self._reads[Pidx.PARAM_SINCOS_RATIO] = PARAMETERS[Pidx.PARAM_SINCOS_RATIO]
                                self._reads[Pidx.PARAM_SINCOS_FL] = PARAMETERS[Pidx.PARAM_SINCOS_FL]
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
                        f"RL 参数诊断  校准设定={limit:g} A，Rs={rs * 1000:.2f} mΩ / {r_quality}，"
                        f"L0={l0 * 1e6:.1f} µH / {l_quality}，R 残差={resid:.1%}，峰值={peak:.2f} A"
                    )
                elif failure:
                    if peak > 0:
                        stages = ("激励前", "R 建立", "R 测量", "L 等待", "L 750 Hz", "L 1000 Hz")
                        stage_name = stages[stage] if stage < len(stages) else str(stage)
                        failure += f"，阶段 {stage_name}，相电流 {peak:.2f} A，校准设定 {limit:g} A"
                    self._event(f"RL 参数诊断失败：{failure}")
                return

            if cmd_id == CmdId.CMD_PSIF_TUNNING and payload[1:2] == b"\xb6":
                self._receive_psif(payload)
                return

            if cmd_id in codec.CALIBRATION_FIELDS:
                if cmd_id == CmdId.CMD_RL_TUNNING:
                    failure, phases = codec.unpack_rl_feedback(payload)
                    if phases:
                        from app.config_page import phase_report
                        detail = "，".join(f"R{x}={r*1000:.3f} mΩ" for x,r in zip("uvw",phases))
                        self._event(f"本次精确 RL · {detail} · {phase_report(phases)}")
                    if failure and payload[1] == eCalibrationResult.CAL_IMBALANCE:
                        failure += "，未应用。请检查绕组、接线及驱动硬件"
                elif cmd_id == CmdId.CMD_OBS_TUNNING:
                    report = codec.unpack_encoder_feedback(payload)
                    failure = report["failure"]
                else:
                    failure = codec.unpack_calibration_feedback(payload)
                if failure is not None:
                    self._cal_queue.clear()
                    self._event(f"{name} 失败：{failure}")
                elif cmd_id == CmdId.CMD_PID_TUNNING:
                    self._event("控制器校准完成，已应用到 RAM，正在回读增益和滤波系数")
                    schedule = (Pidx.PARAM_VSCHED_ENABLE, Pidx.PARAM_VSCHED_START,
                                Pidx.PARAM_VSCHED_END, Pidx.PARAM_VSCHED_RATIO) if self._read_model else ()
                    self._tuned_schedule = dict.fromkeys((*schedule, Pidx.PARAM_VLKP)) if schedule else None
                    for parameter in (Pidx.PARAM_DCLKP, Pidx.PARAM_DCLKI,
                                      Pidx.PARAM_QCLKP, Pidx.PARAM_QCLKI,
                                      Pidx.PARAM_CFALPHA, Pidx.PARAM_VLKP, Pidx.PARAM_VLKI, *schedule):
                        self._read_parameter(parameter)
                    if self._read_model:
                        self._read_model = False
                        self._read_parameter(Pidx.PARAM_MOTOR_J)
                        self._read_parameter(Pidx.PARAM_MOTOR_B)
                elif cmd_id == CmdId.CMD_RL_TUNNING:
                    self._cal_done.add("rl")
                    self._event("RL 校准完成，Rs、电感和电流环增益已应用，可核对后保存")
                    for parameter in (
                        Pidx.PARAM_MOTOR_RS, Pidx.PARAM_MOTOR_LD, Pidx.PARAM_MOTOR_LQ,
                        Pidx.PARAM_MOTOR_RU, Pidx.PARAM_MOTOR_RV, Pidx.PARAM_MOTOR_RW,
                        Pidx.PARAM_PHASE_R_ENABLE, *MAP_FIELDS,
                        Pidx.PARAM_CLBW_COEF, Pidx.PARAM_DCLBW, Pidx.PARAM_QCLBW,
                        Pidx.PARAM_DCLKP, Pidx.PARAM_DCLKI, Pidx.PARAM_QCLKP,
                        Pidx.PARAM_QCLKI, Pidx.PARAM_CFALPHA,
                    ):
                        self._read_parameter(parameter)
                elif cmd_id == CmdId.CMD_OBS_TUNNING:
                    self._cal_done.add("obs")
                    detail = report["detail"]
                    self._event("观测器校准通过，" + (detail + "，" if detail else "") +
                                "结果已应用到 RAM，请核对后保存")
                    if self._sc_calibration:
                        self._refresh_encoder = True
                        self._read_parameter(Pidx.PARAM_ROTOR_ENC)
                    self._read_parameter(Pidx.PARAM_THETA_OFFSET)
                    self._read_parameter(Pidx.PARAM_POSITIVE_DIR)
                    for key in (
                        Pidx.PARAM_HFI_SMO_THRESHOLD,
                        Pidx.PARAM_SL_HFI_VOLT,
                        Pidx.PARAM_SL_POL_VOLT,
                    ):
                        self._read_parameter(key)
                    for key in MAP_FIELDS:
                        self._read_parameter(key)
                else:
                    self._event(f"{name} 成功")
                return

            if cmd_id == CmdId.CMD_ASK_DEVICE_MESSAGE:
                text = self._decode_text(payload)
                if text:
                    self._host(f"{name}: {text}")
                return

            if cmd_id == CmdId.CMD_CONNECT:
                try:
                    versions = codec.connect_version_codes(payload)
                except ValueError as error:
                    if self._handshake.isActive():
                        self._handshake.stop()
                        self.serial.request_close(str(error))
                    raise
                # All compatibility flags belong to the same handshake.
                if not self._handshake.isActive():
                    return
                self._handshake.stop()
                version = versions[0]
                fixed_limits = version >= 0x000300
                if not self.serial.confirm_handshake(limit_flags=fixed_limits):
                    return
                self._connected = True
                self._voltage_pi = version >= 0x000200
                self._fixed_limits = fixed_limits
                self._restart_on_save = version >= 0x000301
                self._sc_calibration = version >= 0x000307
                self._fixed_scan = version >= 0x000309
                self._sc_ratio = version >= 0x00030B
                self._psif_trip_snapshot = version >= 0x00030F
                self.config_page.set_adaptive_psif(version >= 0x000310, version >= 0x000311)
                self._set_subscription()
                app, hw_min, hw_max = map(codec.format_version, versions)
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

    # ---------- 页面动作总分发 ----------
    def _handle_action(self, page, action, payload):
        payload = payload or {}
        if page is self.config_page:
            self._handle_config_action(action, payload)
        elif page is self.control_page:
            self._handle_control_action(action, payload)

    # ---------- 状态栏动作 ----------
    def _handle_status_action(self, action):
        if self._speed_test:
            self._finish_speed_test("测试中止，请确认释放后再操作")
            return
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
        trial = getattr(self, "_trial", None)
        if isinstance(trial, RippleTrial):
            if cmd_id == CmdId.CMD_DISABLE:
                self._clear_trial()
                self._sweep_fit = False
            elif not (cmd_id == CmdId.CMD_DATA_STREAM_SET or
                      (cmd_id == CmdId.CMD_MECH_TUNNING and self._sweep_waiting and self._sweep_timer.isActive()) or
                      (cmd_id == CmdId.CMD_SPEED_RIPPLE and payload is trial.pending)):
                self._host("补偿辨识期间请先释放电机")
                return False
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
        if self._speed_test and cmd_id not in (CmdId.CMD_DISABLE, CmdId.CMD_PID_VEL_CTRL,
                                               CmdId.CMD_DATA_STREAM_SET):
            self._host("请先结束速度测试")
            return False
        if cmd_id == CmdId.CMD_DISABLE:
            self._speed_ready = 0
            self._cancel_reads("释放中断了参数读取")
        if (cmd_id in codec.CALIBRATION_FIELDS and
                not (cmd_id == CmdId.CMD_PSIF_TUNNING and payload in (b"\xb6\x00", b"\xb6\x03")) and
                (self._reads or self._write_steps or self._pending_params)):
            self._host("参数传输未完成，校准未启动")
            return False
        if self._reads and cmd_id in (CmdId.CMD_PARAM_SAVE, CmdId.CMD_PARAM_RELOAD):
            self._host("参数读取中，请稍后保存或重置")
            return False
        if cmd_id == CmdId.CMD_DISABLE and self._write_steps:
            self._abort_write("释放中断了参数写入")
        if (self._write_steps or self._pending_params) and cmd_id in (
                CmdId.CMD_PARAM_SAVE, CmdId.CMD_PARAM_RELOAD, CmdId.CMD_CTRL_CONFIG,
                CmdId.CMD_OPENLOOP_CTRL, CmdId.CMD_CUR_TAU_CTRL, CmdId.CMD_PID_VEL_CTRL,
                CmdId.CMD_PID_POS_CTRL, CmdId.CMD_MIT_CTRL, CmdId.CMD_SPEED_RIPPLE):
            self._host("正在写入参数，请稍候" if self._write_steps else "上次写入未确认，请重新写入相关参数后再操作")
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
