"""通讯页的 CAN 监听区域。"""

from qfluentwidgets import CaptionLabel, StrongBodyLabel
from app.ui_components import PlainCard


class CanMonitor(PlainCard):
    def __init__(self):
        super().__init__("CAN 监听")
        self.content.addWidget(StrongBodyLabel("CAN 监听"))
        self.content.addWidget(CaptionLabel("尚未接入 CAN 报文流"))
        self.content.addStretch()
