"""XDr 主窗口，状态栏下方可展开全局控制面板。"""

from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import QWidget, QVBoxLayout
from qfluentwidgets import (
    FluentWindow,
    FluentIcon as FIF,
    Theme,
    setTheme,
    setThemeColor,
)
from app.status_bar import StatusBar
from app.config_page import ConfigPage
from app.monitor_page import MonitorPage
from app.control_page import ControlPage
from app.terminal_page import TerminalPage
from app.services.device_service import DeviceService


class MainWindow(FluentWindow):
    def __init__(self):
        setTheme(Theme.DARK, save=False)
        setThemeColor(QColor("#4f9cf9"), save=False)
        super().__init__()
        self.setWindowTitle("XDr · Tool")
        self.resize(1440, 960)
        self.setMinimumSize(1180, 800)

        self.config_page = ConfigPage()
        self.monitor_page = MonitorPage()
        self.control_page = ControlPage()
        self.terminal_page = TerminalPage()
        self.top_area = StatusBar(self)
        self._embed_status_bar()
        for page, icon, title in [
            (self.config_page, FIF.SETTING, "配置"),
            (self.monitor_page, FIF.CHAT, "监听"),
            (self.terminal_page, FIF.COMMAND_PROMPT, "日志"),
        ]:
            self.addSubInterface(page, icon, title)
        self.navigationInterface.setExpandWidth(176)
        self.navigationInterface.setCurrentItem(self.config_page.objectName())
        self.switchTo(self.config_page)
        self.device_service = DeviceService(self)

    def _embed_status_bar(self):
        self.widgetLayout.removeWidget(self.stackedWidget)
        container = QWidget(self)
        layout = QVBoxLayout(container)
        # 顶部与页面共享同一条左右边界，间距由外层统一管理。
        layout.setContentsMargins(24, 12, 24, 0)
        layout.setSpacing(24)
        self.stackedWidget.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.top_area)
        self.top_area.attach_controls(self.control_page)
        layout.addWidget(self.stackedWidget, 1)
        self.widgetLayout.addWidget(container)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, "top_area"):
            self.top_area.fit_controls(self.height())
