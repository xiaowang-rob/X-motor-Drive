"""设备业务层：把 UI 信号接到串口、配置和命令 ID。"""

from pathlib import Path
import math
import struct
from time import monotonic

from PyQt5.QtWidgets import QDialog
from PyQt5.QtCore import QObject, QTimer, QProcess
from qfluentwidgets import FluentIcon as FIF, MessageBox
from app.mechanical import Capture
from app.ripple_trial import RippleTrial
from app.ripple import COEFFICIENTS, MAP_FIELDS, map_values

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
    eCalibrationResult,
    eEncList,
)
from app.speed_response import SpeedTest
from app.dialogs import TextInputDialog
from app.parameter_input import parameter_text
from app.services.config_store import ConfigStore
from app.services.serial_service import SerialService
from app.services import payload_codec as codec

ENABLE_ERRORS = {
    "ENABLE=FAULT": "故障尚未清除，请核对设备错误",
    "ENABLE=BUSY": "电机未释放，请先释放再切换模式",
    "ENABLE=UV": "母线电压低于欠压阈值",
    "ENABLE=GATE": "驱动未就绪，请检查采样、供电和保护参数",
    "ENABLE=ENC": "编码器反馈未就绪",
    "ENABLE=KT": "设备转矩常数 Kt 必须大于 0，请校准磁链或写入实测 Kt",
    "ENABLE=CONFIG": "请检查电流环增益、编码器配置及当前模式参数",
}

MIT_PAIRS = ((Pidx.PARAM_MIT_KP, Pidx.PARAM_MIT_KPMAX),
             (Pidx.PARAM_MIT_KD, Pidx.PARAM_MIT_KDMAX))
APPLY_ERRORS = {
    1: "电机或 PWM 未释放", 2: "电流环自动整定失败，请检查 R、L 和带宽",
    3: "驱动保护参数无效", 4: "编码器配置无效", 5: "CAN 配置无效",
    6: "电机或控制器参数组合无效",
    7: "MIT 刚度 Kp 必须在 0 和最大刚度之间",
    8: "MIT 阻尼 Kd 必须在 0 和最大阻尼之间",
    9: "没有待应用参数，请重新写入",
    10: "检查补偿阶次、系数和 200 mA 总幅值。改电机或编码器前请关闭并清零两组补偿",
}


def check_mit_pair(gain, limit, values):
    value, maximum = values[gain], values[limit]
    if not 0 <= value <= maximum:
        raise ValueError(f"{PARAMETERS[gain].name} {value:g} 需在 0 到 {PARAMETERS[limit].name} "
                         f"{maximum:g} 之间，请先调整上限或降低增益")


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

    def _handle_heartbeat(self, payload):
        """传输层独立检查心跳，界面只更新状态。"""
        status_values = codec.unpack_heartbeat(payload)
        if status_values[1] and self.mechanical.kt is not None:
            self.mechanical.invalidate("检测到设备故障，请重新采集。")
        state, fault = status_values[:2]
        self._speed_ready = monotonic() if state == eMotorState.MOTOR_SPEED_MODE and not fault else 0
        if self._speed_test and not self._speed_ready:
            self._finish_speed_test("设备故障或已退出速度模式")
        if state == eMotorState.MOTOR_IDLE and not getattr(self.serial, "_calibration_link", None):
            self.serial.release_on_close = False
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
            if self._speed_test:
                self._finish_speed_test("采样丢点，请检查连接后重测")
                return
        if not frames or not self._stream_channels:
            return
        if self.serial.is_usb and self._timed_stream and self.control_page.ripple_capture is not None:
            from app.ripple import CHANNELS
            if self._stream_channels == CHANNELS:
                self.control_page.ripple_capture.extend(frames)
        for channel, values in zip(self._stream_channels, zip(*frames)):
            self.control_page.add_wave_batch(self._rows_by_channel[channel], values)

        if self._speed_test:
            self._check_speed_test(len(frames))

    def _start_speed_test(self, targets):
        page = self.control_page
        now = monotonic()
        if not self._connected or page.get_mode() != eMotorState.MOTOR_SPEED_MODE or not (
                self._speed_ready and now - self._speed_ready < .6):
            page.speed_message("请连接设备，使能速度模式，等状态显示速度模式后再开始。")
            return
        if self._pending_params:
            page.speed_message("参数尚未确认，请先重新写入并应用。")
            return
        if self._write_steps or self._reads or self._stream_pending or self._flash_process:
            page.speed_message("请等待参数传输和波形订阅完成。")
            return
        try:
            limit = self.config_page.get_parameter(Pidx.PARAM_VELOCITY_LIMIT)
            test = SpeedTest(targets, limit, now)
        except (ValueError, KeyError, TypeError) as exc:
            page.speed_message(str(exc))
            return
        self.serial.release_on_close = True
        page._start_preset((Didx.DATA_VELOCITY_REF, Didx.DATA_VELOCITY, Didx.DATA_CURRENT))
        self._speed_test = test
        page.set_speed_testing(True, "正在检查速度反馈，收到波形后开始运行…")
        self._speed_timer.start()

    def _check_speed_test(self, count=0):
        test = self._speed_test
        if not test:
            return
        page = self.control_page
        now = monotonic()
        try:
            if now - self._speed_ready > .6 or page.get_mode() != eMotorState.MOTOR_SPEED_MODE:
                raise ValueError("速度模式状态失效")
            test.check(now)
            if not count:
                return
            canvas = page.wave_canvas
            target = test.advance(now, canvas._channel_view(0), canvas._channel_view(1),
                                  count, canvas.sample_interval_ms)
            if target is not None:
                if not self._send_payload(CmdId.CMD_PID_VEL_CTRL, codec.pack_single(target),
                                          f"速度测试 {target:g} rad/s"):
                    raise ValueError("速度指令发送失败")
                action = "等待起速稳定" if test.stage == 1 else "记录速度响应"
                page.speed_message(f"{test.stage}/2  {action} · {target:g} rad/s · 完成后自动释放")
            elif test.report:
                self._finish_speed_test(test.summary, test.report)
        except ValueError as exc:
            self._finish_speed_test(str(exc))

    def _finish_speed_test(self, reason, report=""):
        self._speed_test = None
        self._speed_timer.stop()
        self._speed_ready = 0
        if self._connected:
            sent = self._send_empty(CmdId.CMD_DISABLE, "结束速度测试")
            reason += " · 已发送释放指令" if sent else " · 释放发送失败，请立即检查电机"
        self.control_page._pause_all_waves()
        self.control_page.set_speed_testing(False, reason, report)
        self._host(reason)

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

    def _clear_trial(self):
        self._trial = None
        self._map_timer.stop()

    def _map_timeout(self):
        self._clear_trial()
        self.serial.request_close("补偿回读超时，后续测试已取消，请重连核对 RAM")

    def _trial_model(self):
        return tuple(self.config_page.get_parameter(key) for key in (
            Pidx.PARAM_MOTOR_POLEPAIRS, Pidx.PARAM_MOTOR_KE,
            Pidx.PARAM_MOTOR_J, Pidx.PARAM_MOTOR_B))

    def _trial_reply(self, payload):
        self._map_timer.stop()
        trial = self._trial
        try:
            if self.mechanical.error or trial.model != self._trial_model():
                raise ValueError("设备状态或电机参数已变化")
            trial.acknowledge(payload)
            self._start_sweep(trial.current, low_speed=True, ripple_run="trial")
        except (ValueError, TypeError) as error:
            self._abort_sweep(str(error))

    def _trial_result(self):
        trial = self._trial
        if trial.model != self._trial_model():
            raise ValueError("电机参数已变化")
        packet = trial.collect(self.mechanical.frames, self.mechanical.dt)
        a, b = trial.reports[-1]
        self._event(f"补偿辨识第 {trial.stage+1} 轮，5、10 rad/s 波动率 {a[2]/5:.2%}、{b[2]/10:.2%}")
        if packet is None:
            self._clear_trial()
            if not trial.passed():
                self._event("补偿复验未通过，试验表关闭，未改补偿参数")
                return
            values = map_values(trial.terms)
            self._event(f"补偿复验通过，正在写入 RAM（默认关闭）{trial.terms}")
            self._start_write([(PARAMETERS[k], v) for k,v in values.items()])
            return
        if not self._send_payload(CmdId.CMD_SPEED_RIPPLE, packet, "装载关闭状态的试验表"):
            raise ValueError("试验表发送失败")
        self._map_timer.start(1500)

    def _abort_sweep(self, reason):
        self._clear_trial()
        self._sweep_timer.stop()
        self._sweep_fit = False
        self.mechanical.invalidate(reason)
        if not self._sweep_waiting:
            self._send_empty(CmdId.CMD_DISABLE, "中止主动辨识")
        self._wave_map = {}
        self._set_subscription()
        self._event(reason + "，请确认电机已释放。")

    def _start_sweep(self, current, *, low_speed=False, ripple_run=None):
        if isinstance(getattr(self, "_trial", None), RippleTrial) and ripple_run != "trial":
            raise ValueError("低速补偿辨识正在进行")
        if ripple_run and (self._speed_test or self._pending_params or
                           getattr(self.control_page, "_ripple_request", None)):
            raise ValueError("请等待参数、速度测试或补偿操作完成")
        if not self._timed_stream or self._stream_channels or self._stream_pending is not None or self._wave_map:
            raise ValueError("请先暂停波形并确认 USB 定时采样可用。")
        if self._reads or self._write_steps or self._sweep_timer.isActive():
            raise ValueError("请等待当前操作完成。")
        kt = self.config_page.get_parameter(Pidx.PARAM_MOTOR_KE)
        self._verify_low_speed = low_speed
        self._sweep_request = codec.pack_mechanical_sweep(kt, current, low_speed=low_speed, ripple_run=ripple_run)
        if ripple_run == "baseline":
            model = self._trial_model()
            if not (model[0] > 0 and model[1] > 0 and model[2] > 0 and model[3] >= 0):
                raise ValueError("请先完成机械辨识并回读参数")
            self._trial = RippleTrial(current, model)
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
            if isinstance(getattr(self, "_trial", None), RippleTrial):
                if self._trial.model != self._trial_model():
                    raise ValueError("配置已变化，已取消补偿辨识")
            if (any(not (-1 <= v <= 1) for v, _, _ in capture.frames) or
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
            if isinstance(getattr(self, "_trial", None), RippleTrial):
                self._trial_result()
                return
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
                                  page.get_parameter(Pidx.PARAM_MOTOR_B), orders="auto")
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
                         "确认后将 J、B 和两环 PI 一起应用到设备 RAM。若设备已开启速度调度，将采用低速抗扰整定，保留高速比例和速度区间。关闭调度后如需恢复固定增益整定，请重新校准。", self.window)
        box.yesButton.setText("整定并应用")
        box.cancelButton.setText("取消")
        if box.exec_():
            if not self.mechanical.ready or page.get_parameter(Pidx.PARAM_MOTOR_KE) != kt:
                raise ValueError("采集已失效，请重新校准。")
            data = codec.pack_calibration(CmdId.CMD_PID_TUNNING,
                                          dict(scope=2, kt=kt, j=fit.j, b=fit.b))
            self._send_payload(CmdId.CMD_PID_TUNNING, data, "控制器校准")

    def check_anticog_ready(self):
        if not self._connected or not self.serial.is_usb or not self._timed_stream:
            raise ValueError("整圈补偿需要已连接的 USB 和定时采样固件")
        if (self._trial or self._speed_test or self._sweep_timer.isActive() or self._psif_timer.isActive()
                or self._reads or self._write_steps or self._pending_params or self._flash_process
                or self._position_limit_target is not None or self._stream_channels
                or self._stream_pending is not None or self._wave_map
                or getattr(self.control_page, "_ripple_request", None)):
            raise ValueError("请先暂停波形，等待参数和校准操作完成")

    def _handle_config_action(self, action, payload):
        if action == "anticog":
            from app.anticog_dialog import AnticogDialog
            try:
                self.check_anticog_ready()
            except ValueError as error:
                self._event(str(error))
                return
            dialog = AnticogDialog(self, payload.get("current", ""))
            dialog.exec_()
            dialog.deleteLater()
            return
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
                if command == "psif_stop":
                    self._cal_queue.clear()
                    self._psif_action(command)
                    return
                if command == "psif_start" and self._connected and self.serial.is_usb:
                    missing = [s for s in ("rl", "obs") if s not in self._cal_done]
                    if missing:
                        cur = self._cal_card_current()
                        if not (cur > 0.0):
                            self._event("本次尚未完成前置校准（RL / 观测器），请先填写校准电流（A）")
                            return
                        self._cal_queue = [(s, cur) for s in missing[1:]] + [("psif", cur)]
                        names = " → ".join({"rl": "RL", "obs": "观测器"}[s] for s in missing)
                        self._event(f"自动按依赖推进校准：{names} → PSIF")
                        self._run_cal_step(missing[0], cur)
                        return
                self._psif_action(command)
                return
            try:
                if command == CmdId.CMD_PID_TUNNING and not (self._connected and self.serial.is_usb):
                    self._host("控制器校准需要 USB 连接")
                    return
                if command == CmdId.CMD_PID_TUNNING and payload.get("values", {}).get("scope") == 4:
                    self._start_sweep(payload["values"]["tune_current"], low_speed=True, ripple_run="baseline")
                    return
                if command == CmdId.CMD_PID_TUNNING and payload.get("values", {}).get("scope") == 3:
                    self._start_sweep(payload["values"]["tune_current"], low_speed=True)
                    return
                if command == CmdId.CMD_PID_TUNNING and payload.get("values", {}).get("scope") == 2:
                    self._start_sweep(payload["values"]["tune_current"])
                    return
                if command == CmdId.CMD_OBS_TUNNING and self._connected and "rl" not in self._cal_done:
                    cur = float((payload.get("values") or {}).get("tune_current", 0.0))
                    if not (math.isfinite(cur) and cur > 0.0):
                        self._event("本次尚未完成 RL 校准，请先填写校准电流（A）")
                        return
                    self._cal_queue = [("obs", cur)]
                    self._event("本次尚未完成 RL 校准，自动先执行 RL → 观测器校准")
                    self._run_cal_step("rl", cur)
                    return
                if command == CmdId.CMD_RL_TUNNING:
                    self._cal_queue.clear()
                precise = command == "rl_precision"
                if precise:
                    if not self._connected or not self.serial.is_usb:
                        self._host("精确RL校准需要 USB 连接")
                        return
                    command = CmdId.CMD_RL_TUNNING
                data = codec.pack_calibration(command, payload.get("values") or {})
                if precise:
                    data = b"\xa2" + data  # Free-shaft RL. Reject the locked-rotor firmware.
                if command == CmdId.CMD_OBS_TUNNING and not self._fixed_scan:
                    # 0.3.8 及更早固件仍要求机械速度字段。
                    data += struct.pack("<f", 1.0)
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

    def _cal_card_current(self):
        editor = self.config_page.motor_calibration.inputs.get("tune_current")
        if editor is None:
            return 0.0
        try:
            cur = float(editor.text().strip())
            return cur if math.isfinite(cur) and cur > 0.0 else 0.0
        except (ValueError, TypeError, AttributeError):
            return 0.0

    def _run_cal_step(self, step, current):
        if not self._connected:
            self._cal_queue.clear()
            return
        if step == "rl":
            data = codec.pack_calibration(CmdId.CMD_RL_TUNNING, {"tune_current": current})
            self._send_payload(CmdId.CMD_RL_TUNNING, data, "自动前置校准 / RL校准")
        elif step == "obs":
            data = codec.pack_calibration(CmdId.CMD_OBS_TUNNING, {"tune_current": current})
            if not self._fixed_scan:
                data += struct.pack("<f", 1.0)
            self._send_payload(CmdId.CMD_OBS_TUNNING, data, "自动接续校准 / 观测器校准")
        elif step == "psif":
            self._psif_action("psif_start")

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
        if state == 3 and reason == 3:
            detail += f"，第 {stage + 1} 档，已采集 {windows} 个窗口"
            if self._psif_trip_snapshot:
                detail += f"，触发时电角速度 {speed:.1f} rad/s，Iq 指令 {request:.2f} A，反馈 {iq_fb:.2f} A"
        if state == 9:
            self._cal_done.add("psif")
            detail = f"{psi * 1000:.4f} mWb（已应用到 RAM，核对后可保存）"
            self._read_parameter(Pidx.PARAM_MOTOR_PSIF)
            self._read_parameter(Pidx.PARAM_MOTOR_KE)
            detail += "，正在回读磁链和转矩常数 Kt"
        elif state == 1:
            detail = f"{psi:.6g} Wb（采集 {windows} 个窗口，未写入）"
        message = (
            f"ψf {status} {detail}，峰值 {peak:.2f} A，母线 {vdc:.2f} V，"
            f"id {id_fb:.2f} A，采样 {frames:.0f}，缺帧 {missed:.0f}"
        )
        self._event(message)

    def _handle_control_action(self, action, payload):
        if self._speed_test:
            if action == "disable":
                self._finish_speed_test("测试已中止")
            return
        if action == "speed_test":
            self._start_speed_test(payload)
            return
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
            self._cal_queue.clear()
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
                mode, 1 if self.control_page.is_torque_mode() else 0
            )
        if mode == eMotorState.MOTOR_SPEED_MODE:
            return codec.pack_ctrl_config(mode, 0)
        if mode == eMotorState.MOTOR_POSITION_MODE:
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
            pure_sensorless = (
                int(self.config_page.get_parameter(Pidx.PARAM_SENSORLESS)) != 0
                and int(self.config_page.get_parameter(Pidx.PARAM_ROTOR_ENC)) == eEncList.ENC_NONE
            )
        except (KeyError, ValueError, TypeError):
            pure_sensorless = False
        if pure_sensorless and mode in (
            eMotorState.MOTOR_POSITION_MODE,
            eMotorState.MOTOR_MIT_MODE,
        ):
            self._event("纯无感 HFI+SMO 模式仅支持速度模式或电流/力矩模式，请先切换控制模式")
            return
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

    def _set_subscription(self):
        if self._trial and not self._sweep_timer.isActive() and self._wave_map:
            self._clear_trial()
            self._sweep_fit = False
            self._event("波形订阅已变化，已取消补偿辨识")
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
        if self._speed_test:
            self._finish_speed_test("订阅超时")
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
            self._clear_trial()
            self._sweep_fit = False
            self._event("设备拒绝示波订阅")
            self.mechanical.invalidate("设备拒绝订阅，请重新采集。")
            if self._speed_test:
                self._finish_speed_test("设备拒绝采样订阅")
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
                except (ValueError, TypeError, ArithmeticError) as error:
                    self._clear_trial()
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
