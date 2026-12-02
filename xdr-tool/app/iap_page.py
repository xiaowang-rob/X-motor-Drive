"""固件维护 UI：设备信息、驱动信息终端、DFU 升级说明。"""
from PyQt5.QtWidgets import QHBoxLayout, QVBoxLayout, QWidget
from qfluentwidgets import (
    BodyLabel, PlainTextEdit,
)
from app.ui_components import (
    ContentPage, PlainCard, style_console,
)


class IAPPage(ContentPage):
    def __init__(self):
        super().__init__("iap_page")
        self.scroll, content = self.add_scroll("firmware_content")
        self.main_layout.addWidget(self.scroll)

        # 左列：设备版本信息与固件升级说明，纵向排列成一条窄栏。
        left = QVBoxLayout()
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(12)

        self.device_card = PlainCard("设备版本信息")
        self.device_card.add_fields([
            ("设备型号", ""),
            ("最低支持硬件版本", ""),
            ("最高支持硬件版本", ""),
            ("Application 版本", ""),
        ], read_only=True, data_type="str", show_actions=False)
        left.addWidget(self.device_card)

        upgrade_card = PlainCard("DFU 固件升级")
        hint = BodyLabel("设备进入 DFU 模式后，可使用 dfu-util 下载固件。")
        hint.setWordWrap(True)
        upgrade_card.content.addWidget(hint)
        left.addWidget(upgrade_card)

        left.addStretch(1)
        left_column = QWidget()
        left_column.setLayout(left)

        # 右列：驱动器信息终端，占满剩余宽度与高度。
        self.driver_card = PlainCard("驱动器信息")
        self.driver_output = PlainTextEdit()
        self.driver_output.setReadOnly(True)
        style_console(self.driver_output)
        self.driver_output.setAccessibleName("驱动器信息输出")
        self.driver_output.setToolTip("驱动器信息输出")
        self.driver_output.document().setMaximumBlockCount(500)
        self.driver_output.setMinimumHeight(240)
        self.driver_card.content.addWidget(self.driver_output, 1)

        body = QHBoxLayout()
        body.setSpacing(12)
        # 左右两列等宽。
        body.addWidget(left_column, 1)
        body.addWidget(self.driver_card, 1)
        content.addLayout(body, 1)

        self.bind_parameters()

    def set_device_info(self, values):
        for name, value in values.items():
            if name in self.device_card.parameters:
                self.device_card.parameters[name].set_value(value)

    def append_driver_log(self, text):
        self.driver_output.appendPlainText(str(text))

    def set_driver_log(self, text):
        self.driver_output.setPlainText(str(text))

    def clear_driver_log(self):
        self.driver_output.clear()

    def set_driver_info(self, values):
        self.set_driver_log("\n".join(f"{name}: {value}" for name, value in values.items()))
