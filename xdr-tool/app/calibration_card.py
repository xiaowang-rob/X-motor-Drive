"""校准卡片：独立电流/速度输入、校准指令按钮与 help 说明弹窗。"""

from dataclasses import dataclass
import math

from PyQt5.QtCore import pyqtSignal
from PyQt5.QtWidgets import QHBoxLayout
from qfluentwidgets import (BodyLabel, CheckBox, LineEdit, FluentIcon as FIF,
                            MessageBoxBase, SubtitleLabel, MessageBox)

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
        row.setSpacing(5)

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
                editor.setMinimumWidth(54)
                editor.setAccessibleName(label.text())
                label.setBuddy(editor)
                row.addWidget(label)
                row.addWidget(editor, 1)
                self.inputs[key] = editor

        for command, text in spec.actions:
            button = preview_button(text)
            if command == "controller":
                button.setToolTip("停机整定电流环，可选速度环。只更新设备 RAM")
            if command == "psif_start":
                self.psif_button = button
            if command == "rl_precision":
                button.setToolTip("先完成观测器校准，固定转子，使用 USB 和 3～5 A 校准电流")
            button.setProperty("calibrationScope", spec.scope)
            button.setProperty("calibrationCommand", command)
            button.clicked.connect(lambda _=False, b=button: self._emit_action(b))
            row.addWidget(button)

        self.content.addLayout(row)

    def set_psif_running(self, running):
        self.psif_button.setText("停止PSIF" if running else "PSIF校准")
        self.psif_button.setProperty("calibrationCommand", "psif_stop" if running else "psif_start")

    def _controller_scope(self):
        dialog = MessageBoxBase(self.window())
        dialog.viewLayout.addWidget(SubtitleLabel("控制器校准"))
        dialog.viewLayout.addWidget(BodyLabel(
            "请停机并确认已应用最新参数。默认仅整定电流环，不转动电机。\n"
            "结果应用到 RAM，核对后可手动保存。"))
        speed = CheckBox("同时辨识 J、B 并整定速度环（电机会转动）")
        dialog.viewLayout.addWidget(speed)
        verify = CheckBox("仅验证低速稳定性（电机会转动，不改参数）")
        dialog.viewLayout.addWidget(verify)
        dialog.viewLayout.addWidget(BodyLabel(
            "速度环需要稳定的初始速度 PI。请核对 Kt、关闭弱磁并暂停波形。\n"
            "请固定电机并确保可自由转动。两种测试均正向运行约 4.25 秒。\n"
            "辨识最高 60 rad/s，不受控制指令限速约束。低速验证为 5、10 rad/s。\n"
            f"校准电流 {self.inputs['tune_current'].text().strip()} A，Iq 指令同时受额定电流限制。\n"
            "加减速度最高 80 rad/s²，可用“释放电机”中止。\n"
            "仅辨识模式会在确认结果后应用 J、B 和两环 PI。"))
        dialog.yesButton.setText("整定电流环")
        def select(other, enabled):
            if enabled:
                other.setChecked(False)
            dialog.yesButton.setText("启动低速验证" if verify.isChecked() else
                                     "启动电机并校准" if speed.isChecked() else "整定电流环")
        speed.toggled.connect(lambda on: select(verify, on))
        verify.toggled.connect(lambda on: select(speed, on))
        dialog.cancelButton.setText("取消")
        if not dialog.exec_():
            return None
        return 3 if verify.isChecked() else 2 if speed.isChecked() else 1

    def _emit_action(self, button):
        command = button.property("calibrationCommand")
        values = {}
        if command == "controller":
            scope = self._controller_scope()
            if scope is None:
                return
            command = CmdId.CMD_PID_TUNNING
            values["scope"] = scope
        try:
            for key, editor in self.inputs.items():
                if command == "rl_precision" or (command == CmdId.CMD_PID_TUNNING and values["scope"] in (2, 3)):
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
                if value <= 0:
                    raise ValueError(f"{editor.accessibleName()}必须大于 0")
                if command == "rl_precision" and not 3 <= value <= 5:
                    raise ValueError("精确RL校准需要 3～5 A 的校准电流")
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
        # 以所在的电机/观测器/控制器等页面为父级，遮罩覆盖整个页面；
        # 若校准卡片尚未挂到页面，再退回到窗口。
        parent = self.parentWidget() or self.window()
        MessageBox(
            f"{self.spec.scope}说明",
            self.spec.help_text or "暂无说明。",
            parent,
        ).exec_()
