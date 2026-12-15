"""常驻全局状态栏；连接、固件烧录与设备状态分行呈现。"""

from pathlib import Path

from PyQt5.QtWidgets import QWidget, QHBoxLayout, QVBoxLayout, QSizePolicy, QFileDialog
from PyQt5.QtCore import Qt, pyqtSignal
from qfluentwidgets import (
    ComboBox,
    CaptionLabel,
    StrongBodyLabel,
    PushButton,
    ToolButton,
    LineEdit,
    ProgressBar,
    HorizontalSeparator,
    VerticalSeparator,
    FluentIcon as FIF,
    Theme,
    setTheme,
    isDarkTheme,
)
from app.ui_components import preview_button, SurfaceCard, style_console_line

# 上位机软件版本；固件版本由 CMD_CONNECT 回包回填。
TOOL_VERSION = "0.3.0"


class FirmwareFileEdit(LineEdit):
    """只读固件栏，点击直接弹出文件选择对话框。"""

    file_selected = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.firmware_path = ""
        self._directory = ""
        self.setReadOnly(True)
        self.setFixedHeight(32)
        self.setMinimumWidth(150)
        self.setPlaceholderText("选择固件文件")
        self.setFocusPolicy(Qt.NoFocus)
        self.setCursor(Qt.PointingHandCursor)
        self.setAccessibleName("选择固件文件")
        self.setToolTip("点击选择固件文件")

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.choose_file()
        super().mousePressEvent(event)

    def choose_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "选择固件", self._directory,
            "固件文件 (*.bin *.dfu);;所有文件 (*)",
        )
        if path:
            self.set_firmware(path)

    def set_firmware(self, path):
        self._directory = str(Path(path).parent)
        self.firmware_path = path
        self.setText(Path(path).name)
        self.setToolTip(path)
        self.file_selected.emit(path)


class StatusBar(QWidget):
    status_changed = pyqtSignal(object, object)
    action_requested = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        main = QVBoxLayout(self)
        main.setContentsMargins(0, 0, 0, 0)
        self.card = SurfaceCard()
        content = QVBoxLayout(self.card)
        content.setContentsMargins(16, 12, 16, 12)
        content.setSpacing(10)

        controls = QHBoxLayout()
        controls.setSpacing(8)
        self.com_port = ComboBox()
        self.com_port.addItem("未选择端口")
        self.com_port.setFixedSize(180, 32)
        self.com_port.setToolTip("选择连接端口")
        self.connect_but = ToolButton(FIF.LINK)
        self.connect_but.setFixedSize(32, 32)
        self.connect_but.setToolTip("连接设备")
        self.connect_but.setAccessibleName("连接设备")
        self.connect_but.setProperty("deviceAction", True)
        self.connect_but.setEnabled(False)
        controls.addWidget(self.com_port)
        controls.addWidget(self.connect_but)
        self._add_separator(controls)

        self.fw_version = StrongBodyLabel("—")
        self.fw_version.setMinimumWidth(52)
        self.fw_version.setAccessibleName("固件版本")
        self.sw_version = StrongBodyLabel(TOOL_VERSION)
        self.sw_version.setMinimumWidth(52)
        self.sw_version.setAccessibleName("软件版本")
        for title, label in (
            ("固件版本", self.fw_version), ("软件版本", self.sw_version),
        ):
            group = QHBoxLayout()
            group.setSpacing(6)
            group.addWidget(CaptionLabel(title))
            group.addWidget(label)
            controls.addLayout(group)

        self.firmware_file = FirmwareFileEdit()
        controls.addWidget(self.firmware_file, 1)
        self.flash_but = PushButton("烧录")
        self.flash_but.setFixedHeight(32)
        self.flash_but.setEnabled(False)
        self.flash_but.setAccessibleName("烧录固件")
        self.flash_but.setToolTip("设备进入 DFU 模式后，用 dfu-util 烧录所选固件")
        self.flash_but.clicked.connect(
            lambda: self.action_requested.emit("flash_firmware")
        )
        self.firmware_file.file_selected.connect(
            lambda _: self.flash_but.setEnabled(True)
        )
        controls.addWidget(self.flash_but)
        self._add_separator(controls)

        self.host_output = LineEdit()
        self.host_output.setReadOnly(True)
        self.host_output.setFixedHeight(32)
        self.host_output.setMinimumWidth(140)
        self.host_output.setPlaceholderText("上位机执行输出")
        self.host_output.setFocusPolicy(Qt.NoFocus)
        style_console_line(self.host_output)
        self.host_output.setAccessibleName("日志终端")
        self.host_output.setToolTip("日志终端：上位机最新执行输出")
        controls.addWidget(self.host_output, 2)
        self._add_separator(controls)

        self.theme_toggle = ToolButton(FIF.BRIGHTNESS)
        self.theme_toggle.setFixedSize(32, 32)
        self.theme_toggle.clicked.connect(self._toggle_theme)
        self._update_theme_hint()
        controls.addWidget(self.theme_toggle)
        content.addLayout(controls)
        content.addWidget(HorizontalSeparator())

        status = QHBoxLayout()
        status.setSpacing(16)
        self.indicators = {}
        items = [
            ("voltage", "母线电压", "—"),
            ("temperature", "设备温度", "—"),
            ("state", "电机状态", "—"),
            ("limits", "限幅", "—"),
            ("error", "错误", "—"),
        ]
        for index, (key, title, value) in enumerate(items):
            if index:
                divider = VerticalSeparator()
                divider.setFixedHeight(16)
                status.addWidget(divider)
            group = QHBoxLayout()
            group.setSpacing(10)
            group.addWidget(CaptionLabel(title))
            label = StrongBodyLabel(value)
            label.setAccessibleName(title)
            group.addWidget(label)
            group.addStretch()
            self.indicators[key] = label
            status.addLayout(group, 1)
        self.system_reset_button = preview_button("系统复位")
        self.reset_button = preview_button("清除错误")
        status.addWidget(self.system_reset_button)
        status.addWidget(self.reset_button)
        self.system_reset_button.clicked.connect(
            lambda: self.action_requested.emit("system_reset")
        )
        self.reset_button.clicked.connect(
            lambda: self.action_requested.emit("core_reset")
        )
        content.addLayout(status)
        output = QHBoxLayout()
        output.setSpacing(24)
        self.motor_output = {}
        for key, title in (("current", "当前电流"), ("duty", "输出占空比")):
            gauge = QHBoxLayout()
            gauge.setSpacing(10)
            caption = CaptionLabel(title)
            caption.setFixedWidth(88)
            gauge.addWidget(caption)
            bar = ProgressBar(self.card)
            bar.setFixedHeight(10)
            bar.setRange(0, 1000)
            bar.setValue(0)
            bar.setAccessibleName(title)
            gauge.addWidget(bar, 1)
            value = StrongBodyLabel("—")
            value.setFixedWidth(80)
            value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            value.setAccessibleName(title)
            gauge.addWidget(value)
            output.addLayout(gauge, 1)
            self.motor_output[key] = (value, bar)
        content.addLayout(output)
        main.addWidget(self.card)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

    @staticmethod
    def _add_separator(layout):
        layout.addSpacing(4)
        separator = VerticalSeparator()
        separator.setFixedHeight(20)
        layout.addWidget(separator)
        layout.addSpacing(4)

    def set_motor_output(self, current=None, duty=None, rated_current=None):
        current_ratio = 0.0
        if current is not None and rated_current is not None and rated_current > 0:
            current_ratio = abs(current) / rated_current
        for key, text, ratio in (
            ("current", f"{current:.2f} A" if current is not None else "—", current_ratio),
            ("duty", f"{duty:.1%}" if duty is not None else "—", duty or 0.0),
        ):
            value, bar = self.motor_output[key]
            if value.text() != text:
                value.setText(text)
            position = round(1000 * min(1.0, max(0.0, ratio)))
            if bar.value() != position:
                bar.setValue(position)

    def update_status(self, values):
        """由设备数据层回填状态值，values 的 key 对应 voltage 等固定字段。"""
        for key, value in values.items():
            if key in self.indicators:
                label = self.indicators[key]
                display = str(value)
                if label.text() != display:
                    if key == "limits":
                        label.setStyleSheet("color: #e59a25;" if display != "—" else "")
                    label.setText(display)
                self.status_changed.emit(key, value)

    def set_host_text(self, text):
        """日志终端只保留当前一行输出。"""
        self.host_output.setText(str(text))
        self.host_output.setCursorPosition(0)

    def set_firmware_version(self, text):
        """固件版本由连接回包回填，断开时复位为占位符。"""
        self.fw_version.setText(str(text))

    def set_device_enabled(self, enabled):
        self.connect_but.setEnabled(enabled)
        for button in (self.system_reset_button, self.reset_button):
            button.setEnabled(enabled)

    def _update_theme_hint(self):
        hint = "切换为浅色主题" if isDarkTheme() else "切换为深色主题"
        self.theme_toggle.setToolTip(hint)
        self.theme_toggle.setAccessibleName(hint)

    def _toggle_theme(self):
        setTheme(Theme.LIGHT if isDarkTheme() else Theme.DARK, save=False)
        self._update_theme_hint()
