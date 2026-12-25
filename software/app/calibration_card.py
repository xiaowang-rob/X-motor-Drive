"""校准卡片：独立电流/速度输入、校准指令按钮与 help 说明弹窗。"""

from dataclasses import dataclass
import math

from PyQt5.QtCore import pyqtSignal
from PyQt5.QtWidgets import QHBoxLayout
from qfluentwidgets import (BodyLabel, CheckBox, LineEdit, FluentIcon as FIF,
                            MessageBoxBase, SubtitleLabel, PlainTextEdit)

from app.services.payload_codec import CALIBRATION_FIELDS
from protocol import CmdId
from app.ui_components import PlainCard, icon_action, preview_button


@dataclass(frozen=True)
class CalibrationSpec:
    """一组校准配置；输入仅供本次命令使用，不参与参数读写。"""

    scope: str
    with_inputs: bool = False
    actions: tuple = ()
    help_text: str = ""


class CalibrationCard(PlainCard):
    """输入框与指令处于同一行，help 按钮始终可用。"""

    action_requested = pyqtSignal(str, object)

    def __init__(self, spec: CalibrationSpec, parent=None):
        super().__init__(spec.scope, parent)
        self.spec = spec

        row = QHBoxLayout()
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(8)

        self.help_button = icon_action(FIF.INFO, f"{spec.scope}说明")
        self.help_button.clicked.connect(self._show_help)
        row.addWidget(self.help_button)

        self.inputs = {}
        if spec.with_inputs:
            for key, name, unit, default in (
                ("tune_current", "校准电流", "A", "0"),
                ("tune_vel", "校准速度", "rad/s", "0"),
            ):
                if not any(key in CALIBRATION_FIELDS.get(cmd, ()) for cmd, _ in spec.actions):
                    continue
                label = BodyLabel(f"{name}（{unit}）")
                editor = LineEdit()
                editor.setText(default)
                editor.setFixedHeight(32)
                editor.setMinimumWidth(80)
                editor.setAccessibleName(label.text())
                label.setBuddy(editor)
                row.addWidget(label)
                row.addWidget(editor, 1)
                self.inputs[key] = editor

        for command, text in spec.actions:
            button = preview_button(text)
            if command == "controller":
                button.setToolTip("可辨识 J、B 并整定速度环，或执行低速验证与补偿。设备参数只更新 RAM")
            if command == "psif_start":
                self.psif_button = button
            if command == "rl_precision":
                button.setToolTip("先完成基础 RL 和观测器校准，使用 USB。固定外壳，转子空载可自由转动，校准时会自动定位")
            button.setProperty("calibrationScope", spec.scope)
            button.setProperty("calibrationCommand", command)
            button.clicked.connect(lambda _=False, b=button: self._emit_action(b))
            row.addWidget(button)

        self.content.setContentsMargins(12, 8, 12, 8)
        self.content.setSpacing(4)
        self.content.addLayout(row)

    def set_psif_running(self, running):
        self.psif_button.setText("停止PSIF" if running else "PSIF校准")
        self.psif_button.setProperty("calibrationCommand", "psif_stop" if running else "psif_start")

    def _controller_scope(self):
        dialog = MessageBoxBase(self.window())
        dialog.viewLayout.addWidget(SubtitleLabel("控制器校准"))
        dialog.viewLayout.addWidget(BodyLabel(
            "请停机并确认已应用最新参数（电流环已在 RL 校准中自动整定）。\n"
            "结果应用到 RAM，核对后可手动保存。"))
        speed = CheckBox("辨识 J、B 并整定速度环（电机会转动）")
        speed.setChecked(True)
        dialog.viewLayout.addWidget(speed)
        verify = CheckBox("仅验证低速稳定性（电机会转动，不改参数）")
        dialog.viewLayout.addWidget(verify)
        trial = CheckBox("低速补偿辨识（5、10 rad/s，连续三轮）")
        dialog.viewLayout.addWidget(trial)
        whole = CheckBox("整圈补偿（1～2 rad/s） · 校准、加载与关闭")
        dialog.viewLayout.addWidget(whole)
        dialog.viewLayout.addWidget(BodyLabel(
            "速度环需要稳定的初始速度 PI。请核对 Kt、关闭弱磁并暂停波形。\n"
            "请固定电机并确保可自由转动。每轮正转约 4.25 秒。\n"
            "辨识最高 60 rad/s，不受控制指令限速约束。低速验证为 5、10 rad/s。\n"
            f"校准电流 {self.inputs['tune_current'].text().strip()} A，Iq 指令同时受额定电流限制。\n"
            "加减速度最高 80 rad/s²，可用“释放电机”中止。\n"
            "切换速度调度后请重新整定速度环。补偿辨识前请回读整定参数并关闭补偿。\n"
            "基线、试补偿、复验之间会自动再启动，通过后写入系数并关闭补偿，不写 Flash。"))
        dialog.yesButton.setText("启动电机并校准")
        choices = (speed, verify, trial, whole)
        def select(choice, enabled):
            if enabled:
                for widget in choices:
                    if widget is not choice:
                        widget.setChecked(False)
            elif not any(widget.isChecked() for widget in choices):
                choice.setChecked(True)
                return
            dialog.yesButton.setText("打开整圈补偿" if whole.isChecked() else "启动三轮补偿辨识" if trial.isChecked() else
                                     "启动低速验证" if verify.isChecked() else "启动电机并校准")
        for widget in choices:
            widget.toggled.connect(lambda on, choice=widget: select(choice, on))
        dialog.cancelButton.setText("取消")
        if not dialog.exec_():
            return None
        return 5 if whole.isChecked() else 4 if trial.isChecked() else 3 if verify.isChecked() else 2

    def _emit_action(self, button):
        command = button.property("calibrationCommand")
        values = {}
        if command == "controller":
            scope = self._controller_scope()
            if scope is None:
                return
            if scope == 5:
                self.action_requested.emit("anticog", {"current": self.inputs["tune_current"].text().strip()})
                return
            command = CmdId.CMD_PID_TUNNING
            values["scope"] = scope
        try:
            for key, editor in self.inputs.items():
                if command == "rl_precision" or (command == CmdId.CMD_PID_TUNNING and values["scope"] in (2, 3, 4)):
                    fields = ("tune_current",)
                else:
                    fields = CALIBRATION_FIELDS.get(command, ())
                if key not in fields:
                    continue
                try:
                    value = float(editor.text().strip())
                except ValueError:
                    raise ValueError(
                        f"{editor.accessibleName()}请输入有效数值"
                    ) from None
                if not math.isfinite(value) or abs(value) > 3.4028234663852886e38:
                    raise ValueError(
                        f"{editor.accessibleName()}超出 float32 有限数范围"
                    )
                if command == CmdId.CMD_OBS_TUNNING:
                    if value < 0:
                        raise ValueError(f"{editor.accessibleName()}不能为负数")
                elif value <= 0:
                    raise ValueError(f"{editor.accessibleName()}必须大于 0")
                values[key] = value
        except (TypeError, ValueError) as error:
            self.action_requested.emit(
                "calibration_invalid",
                {"scope": self.spec.scope, "error": str(error)},
            )
            return

        self.action_requested.emit(
            "calibrate",
            {
                "scope": self.spec.scope,
                "command": command,
                "operation": button.text(),
                "values": values,
            },
        )

    def _show_help(self):
        dialog = MessageBoxBase(self.window())
        dialog.viewLayout.addWidget(SubtitleLabel(f"{self.spec.scope}说明"))
        notes = PlainTextEdit()
        notes.setReadOnly(True)
        notes.setPlainText(self.spec.help_text or "暂无说明。")
        notes.setFixedSize(720, 440)
        dialog.viewLayout.addWidget(notes)
        dialog.cancelButton.hide()
        dialog.yesButton.setText("关闭")
        dialog.exec_()
