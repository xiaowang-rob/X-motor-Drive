"""同屏显示波形与手动控制，不连接设备。"""

from collections import deque
from app import ripple
from PyQt5.QtCore import Qt, QTimer, QSignalBlocker
from PyQt5.QtWidgets import (
    QDialog,
    QMenu,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QSizePolicy,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)
from qfluentwidgets import (
    BodyLabel,
    CaptionLabel,
    StrongBodyLabel,
    CheckBox,
    ComboBox,
    FluentIcon as FIF,
    HorizontalSeparator,
    LineEdit,
    PushButton,
    Slider,
    ToolButton,
    VerticalSeparator,
    setCustomStyleSheet,
)


from protocol import Didx, OBSDATA, eMotorState
from app.ui_components import ContentPage, icon_action, preview_button
from app.waveform_widget import CHANNEL_COLORS, CHANNEL_COUNT, WaveformWidget

# Keep the customer list explicit. New protocol signals are developer-only.
CUSTOMER_CHANNELS = (
    Didx.DATA_CURRENT, Didx.DATA_CURRENT_REF, Didx.DATA_VELOCITY,
    Didx.DATA_VELOCITY_REF, Didx.DATA_POSITION, Didx.DATA_POSITION_REF,
    Didx.DATA_DUTY, Didx.DATA_VBUS,
)
WAVE_CHANNEL_COUNT = CHANNEL_COUNT


MODE_PAGE_MODES = (
    ("开环模式", eMotorState.MOTOR_OPENLOOP),
    ("电流/力矩模式", eMotorState.MOTOR_CURRENT_MODE),
    ("速度模式", eMotorState.MOTOR_SPEED_MODE),
    ("位置模式", eMotorState.MOTOR_POSITION_MODE),
    ("MIT", eMotorState.MOTOR_MIT_MODE),
)
MODE_STACK_HEIGHT = 100


class TargetControl(QWidget):
    """按起点到终点映射滑条，支持终点小于起点及零跨度。"""

    def __init__(self, name, unit, endpoint, parent=None, *, label_width=100):
        super().__init__(parent)
        self.name = name
        self.unit = unit
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(8)
        self.label = BodyLabel(self._title(name, unit))
        self.label.setFixedWidth(label_width)
        row.addWidget(self.label)
        self.minimum = CaptionLabel("0")
        self.minimum.setFixedWidth(28)
        self.minimum.setAlignment(Qt.AlignCenter)
        self.minimum.setAccessibleName(name + "最小值")
        self.minimum.setToolTip("最小值")
        self.maximum = self._line_edit(name + "最大值", str(endpoint), 96)
        self.maximum.setToolTip("最大值")
        self.target = self._line_edit(name + "目标值", "0", 96)
        self.target.setToolTip("目标值 / " + unit)
        setCustomStyleSheet(
            self.target,
            "LineEdit { background-color: #edf4ff; border: 1px solid #9ebce8; }",
            "LineEdit { background-color: #223349; border: 1px solid #42658e; }",
        )
        self.slider = Slider(Qt.Horizontal)
        self.slider.setRange(0, 10000)
        self.slider.setAccessibleName(name + "目标滑条")
        # qfluentwidgets 的圆点是覆盖在轨道上的子控件，会吞掉按下与拖动事件：
        # 数值变大后圆点右移，再想抓它往左拖就完全没反应（只增不减）。
        # 让圆点对鼠标透明，事件直接落到滑条本身，拖动两个方向都生效。
        handle = getattr(self.slider, "handle", None)
        if handle is not None:
            handle.setAttribute(Qt.WA_TransparentForMouseEvents, True)
        row.addWidget(self.minimum)
        scale = QVBoxLayout()
        scale.setSpacing(0)
        self.slider_value = CaptionLabel("0.00")
        self.slider_value.setAlignment(Qt.AlignCenter)
        scale.addWidget(self.slider_value)
        scale.addWidget(self.slider)
        row.addLayout(scale, 1)
        row.addWidget(self.maximum)
        row.addWidget(self.target)
        self.send_button = icon_action(FIF.SEND, f"发送{name}目标")
        self.send_button.setProperty("deviceAction", True)
        self.send_button.setEnabled(False)
        row.addWidget(self.send_button)
        self.slider.valueChanged.connect(self._from_slider)
        self.target.editingFinished.connect(self._from_target)
        self.maximum.editingFinished.connect(self._update_range)
        # 程序化回写滑条时置位：阻止再次下发，但不能用 blockSignals
        # ——qfluentwidgets 的指示标正是靠 valueChanged 跟随位置的。
        self._syncing = False
        self._update_range()

    @staticmethod
    def _title(name, unit):
        return f"{name}({unit})" if unit else name

    def set_spec(self, name, unit, endpoint):
        """切换同一滑条代表的控制量（开环角度/速度、电流/力矩）。"""
        self.name = name
        self.unit = unit
        self.label.setText(self._title(name, unit))
        self.minimum.setAccessibleName(name + "最小值")
        self.maximum.setAccessibleName(name + "最大值")
        self.maximum.setToolTip("最大值")
        self.target.setAccessibleName(name + "目标值")
        self.target.setToolTip("目标值 / " + unit)
        self.slider.setAccessibleName(name + "目标滑条")
        self.send_button.setAccessibleName(f"发送{name}目标")
        self.send_button.setToolTip(f"发送{name}目标")
        self.maximum.setText(f"{endpoint:g}")
        self.target.setText("0.00")
        self._update_range()

    @staticmethod
    def _line_edit(name, value, width=96):
        edit = LineEdit()
        edit.setText(value)
        edit.setFixedSize(width, 32)
        edit.setAccessibleName(name)
        return edit

    @staticmethod
    def _number(edit, fallback=0.0):
        try:
            return float(edit.text().strip())
        except (TypeError, ValueError):
            edit.setText(f"{fallback:g}")
            return fallback

    def _update_range(self):
        end = self._number(self.maximum, 0.0)
        self.maximum.setText(f"{end:g}")
        self.slider.setEnabled(end != 0.0)
        if end == 0.0:
            self.target.setText("0.00")
            self.slider_value.setText("0.00")
            self._syncing = True
            try:
                self.slider.setValue(0)
            finally:
                self._syncing = False
        else:
            self._from_target()

    def sync_slider(self):
        """把滑条位置对齐到当前目标值文本，并回填规范化的数值。

        只在点击“发送”时调用：滑条自身拖动会实时下发，若在滑条信号里
        再回写位置，低分辨率区间会因文本取两位小数把滑条拉回旧位置。
        """
        self._from_target()

    def _from_slider(self, position):
        if self._syncing:
            return
        end = self._number(self.maximum, 0.0)
        value = end * position / 10000
        self.slider_value.setText(f"{value:.2f}")
        self.target.blockSignals(True)
        self.target.setText(f"{value:.2f}")
        self.target.blockSignals(False)

    def _from_target(self):
        end = self._number(self.maximum, 0.0)
        value = self._number(self.target, 0.0)
        if end != 0.0:
            value = max(min(value, max(0.0, end)), min(0.0, end))
        self.target.setText(f"{value:.2f}")
        self.slider_value.setText(f"{value:.2f}")
        position = round(value / end * 10000) if end != 0.0 else 0
        # 不能 blockSignals：指示标位置靠 valueChanged 跟随。
        # 用标志位让本类跳过下发，库侧照常收到信号更新绘制。
        self._syncing = True
        try:
            self.slider.setValue(position)
        finally:
            self._syncing = False

    @property
    def is_syncing(self):
        """程序化回写滑条期间为 True，调用方据此跳过下发。"""
        return self._syncing

    def value(self):
        return self._number(self.target, 0.0)


class ControlPage(ContentPage):
    def __init__(self):
        super().__init__("control_page")
        content = self.main_layout
        content.setContentsMargins(0, 0, 0, 0)
        content.setSpacing(10)
        content.addWidget(HorizontalSeparator())
        row = QHBoxLayout()
        row.setSpacing(16)
        wave_colors = CHANNEL_COLORS[:WAVE_CHANNEL_COUNT]
        self.wave_canvas = WaveformWidget(colors=wave_colors)
        row.addWidget(self.wave_canvas, 1)
        self.channel_card = QWidget()
        self.channel_card.setFixedWidth(244)
        channels = QVBoxLayout(self.channel_card)
        channels.setContentsMargins(0, 0, 0, 0)
        channels.setSpacing(4)
        heading = QHBoxLayout()
        self.developer_mode = CheckBox("开发者模式")
        self.developer_mode.setToolTip("显示全部观测量，仅本次启动有效")
        heading.addSpacing(12)
        heading.addWidget(self.developer_mode)
        heading.setSpacing(0)
        self._stream_state = "待采样"
        self.stream_status = CaptionLabel(self._stream_state)
        heading.addWidget(self.stream_status)
        channels.addLayout(heading)
        self.wave_ch, self.wave_badges = [], []
        self.wave_toggles, self.wave_values = [], []
        for index in range(1, WAVE_CHANNEL_COUNT + 1):
            color = wave_colors[index - 1]
            badge = QLabel()
            badge.setFixedSize(4, 48)
            badge.setAccessibleName(f"通道 {index} 颜色")
            badge.setStyleSheet(f"background-color: {color}; border-radius: 2px;")
            combo = ComboBox()
            combo.setMinimumWidth(0)
            combo.setFixedHeight(28)
            self._fill_channels(combo, CUSTOMER_CHANNELS)
            combo.setAccessibleName(f"通道 {index} 信号")
            channel = QHBoxLayout()
            channel.setSpacing(8)
            channel.addWidget(badge)
            column = QVBoxLayout()
            column.setSpacing(0)
            column.setAlignment(Qt.AlignVCenter)
            column.addWidget(combo)
            reading = QHBoxLayout()
            reading.addWidget(CaptionLabel(f"CH {index}"))
            value = StrongBodyLabel("--")
            value.setTextInteractionFlags(Qt.TextSelectableByMouse)
            value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            value.setFixedHeight(22)
            reading.addWidget(value, 1)
            column.addLayout(reading)
            channel.addLayout(column, 1)
            value.setAccessibleName(f"通道 {index} 当前值")
            value.setToolTip(f"通道 {index} 当前值")
            toggle = ToolButton(FIF.PLAY)
            toggle.setFixedSize(28, 28)
            toggle.setEnabled(False)
            toggle.setAccessibleName(f"通道 {index} 采样")
            toggle.setToolTip(f"通道 {index} 开始采样")
            channel.addWidget(toggle, 0, Qt.AlignVCenter)
            channels.addLayout(channel)
            self.wave_ch.append(combo)
            self.wave_badges.append(badge)
            self.wave_toggles.append(toggle)
            self.wave_values.append(value)
            toggle.clicked.connect(
                lambda _=False, row=index - 1: self._toggle_wave_row(row)
            )
        # 原“自动 X/Y 轴”开关已移除：自动缩放始终开启，
        # 手动拖动或滚轮会自动让出控制权，双击波形恢复自动。
        self.wave_canvas.set_auto_x_scale(True)
        self.wave_canvas.set_auto_y_scale(True)
        buttons = QHBoxLayout()
        buttons.setSpacing(6)
        self.wave_start_all_button = preview_button("一键开始", primary=True)
        self.wave_pause_all_button = PushButton("一键暂停")
        self.wave_clear_button = PushButton("清空")
        for button in (
            self.wave_start_all_button,
            self.wave_pause_all_button,
            self.wave_clear_button,
        ):
            button.setFixedHeight(32)
            buttons.addWidget(button, 0 if button is self.wave_clear_button else 1)
        channels.addLayout(buttons)
        row.addWidget(self.channel_card)
        content.addLayout(row, 1)
        self.wave_start_all_button.clicked.connect(self._start_all_waves)
        self.wave_pause_all_button.clicked.connect(self._pause_all_waves)
        self.wave_clear_button.clicked.connect(self._clear_wave)
        # 每行是否在采样；按钮图标与订阅都以此为准。
        # 必须在连接信号之前就绪：构造期若触发 currentIndexChanged 也要能安全处理。
        self._wave_rows = [False] * WAVE_CHANNEL_COUNT
        self._latest_values = [None] * WAVE_CHANNEL_COUNT
        self._stream_loss = 0
        self.ripple_capture = None
        self._ripple_runs = {}
        self._ripple_state = None
        self.developer_mode.toggled.connect(self._set_developer_mode)
        self._sync_wave_buttons()
        for row, combo in enumerate(self.wave_ch):
            combo.currentIndexChanged.connect(
                lambda _index, r=row: self._on_wave_channel_changed(r)
            )
        # 示波数据流不直接刷界面：按 10Hz 把最新值同步到读数标签。
        self._value_timer = QTimer(self)
        self._value_timer.timeout.connect(self._refresh_wave_values)
        self._value_timer.start(100)

        content.insertWidget(1, HorizontalSeparator())
        self.control_card = QWidget()
        self.control_card.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        control_body = QHBoxLayout(self.control_card)
        control_body.setContentsMargins(0, 0, 0, 0)
        control_body.setSpacing(12)

        self.action_buttons = [preview_button(text) for text in ("释放电机", "设置零点")]
        self.selectors = QStackedWidget()
        self.selectors.setFixedSize(144, 32)
        mode = QVBoxLayout()
        mode.setSpacing(8)
        self.mode_combo = ComboBox()
        self.mode_combo.setAccessibleName("控制模式")
        self.mode_combo.setFixedSize(144, 32)
        mode.addWidget(self.mode_combo)
        self.enable_button = preview_button("使能", primary=True)
        self.enable_button.setFixedSize(144, 32)
        self.enable_button.setAccessibleName("使能电机")
        self.enable_button.clicked.connect(lambda: self.action_requested.emit("enable", None))
        mode.addWidget(self.selectors)
        mode.addStretch()
        self.mode_stack = QStackedWidget()
        self.mode_stack.setFixedHeight(MODE_STACK_HEIGHT)
        builders = (
            self._build_openloop_page,
            self._build_current_torque_page,
            self._build_pid_speed_page,
            self._build_pid_position_page,
            self._build_mit_page,
        )
        for (label, _), builder in zip(MODE_PAGE_MODES, builders):
            self.mode_combo.addItem(label)
            self.mode_stack.addWidget(builder())
        control_body.addWidget(self.mode_stack, 1)
        control_body.addLayout(mode)
        control_body.addWidget(self.enable_button, 0, Qt.AlignTop)
        content.insertWidget(1, self.control_card)

        # 对外暴露的三个目标控件：位置 / 速度 / 电流
        self.target_controls = [
            self.position_control,
            self.speed_control,
            self.current_control,
        ]
        self.targets = [control.target for control in self.target_controls]

        self.mode_combo.currentIndexChanged.connect(self._apply_mode)
        self._apply_mode(0)

        self.bind_parameters()
        for button, action in zip(
            self.action_buttons, ("disable", "set_zero")
        ):
            self.bind_action(button, action)

    def _make_target(self, name, unit, endpoint, label_width=100):
        control = TargetControl(name, unit, endpoint, label_width=label_width)
        control.send_button.clicked.connect(
            lambda _=False, c=control: self._send_from_button(c)
        )
        # 拖动滑条立即下发；_from_slider 先接上，目标值文本已同步。
        # 程序化回写滑条期间 is_syncing 为真，跳过下发避免重复发送。
        control.slider.valueChanged.connect(
            lambda _position, c=control: None if c.is_syncing else self._send_target(c)
        )
        return control

    def _mode_page(self, selector, *controls):
        self.selectors.addWidget(selector if selector is not None else QWidget())
        page = QWidget()
        row = QHBoxLayout(page)
        row.setContentsMargins(0, 0, 0, 0)
        right = QVBoxLayout()
        right.setContentsMargins(0, 0, 0, 0)
        right.setSpacing(8)
        for control in controls:
            right.addWidget(control)
        right.addStretch()
        row.addLayout(right, 1)
        return page

    @staticmethod
    def _page(*items):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)
        for item in items:
            if isinstance(item, QHBoxLayout):
                layout.addLayout(item)
            else:
                layout.addWidget(item)
        layout.addStretch()
        return page

    def _build_openloop_page(self):
        self.openloop_kind = ComboBox()
        self.openloop_kind.setFixedHeight(32)
        self.openloop_kind.addItem("开环角度", userData=0)
        self.openloop_kind.addItem("开环速度", userData=1)
        self.openloop_kind.setAccessibleName("开环输入")
        self.openloop_duty = self._make_target("占空比", "%", 100)
        self.openloop_control = self._make_target("开环角度", "rad", 6.28)
        self.openloop_kind.currentIndexChanged.connect(self._on_openloop_kind_changed)
        return self._mode_page(
            self.openloop_kind, self.openloop_duty, self.openloop_control
        )

    def _on_openloop_kind_changed(self, index):
        if index == 0:
            self.openloop_control.set_spec("开环角度", "rad", 6.28)
        else:
            self.openloop_control.set_spec("开环速度", "rad/s", 200)

    def _build_current_torque_page(self):
        self.current_torque_kind = ComboBox()
        self.current_torque_kind.setFixedHeight(32)
        self.current_torque_kind.addItem("电流", userData=0)
        self.current_torque_kind.addItem("力矩", userData=1)
        self.current_torque_kind.setAccessibleName("控制量")
        self.current_torque_control = self._make_target("电流", "A", 10)
        self.current_control = self.current_torque_control
        self.current_torque_kind.currentIndexChanged.connect(
            self._on_current_torque_kind_changed
        )
        return self._mode_page(self.current_torque_kind, self.current_torque_control)

    def _on_current_torque_kind_changed(self, index):
        if index == 0:
            self.current_torque_control.set_spec("电流", "A", 10)
        else:
            self.current_torque_control.set_spec("力矩", "N·m", 5)

    def _build_pid_speed_page(self):
        self.speed_control = self._make_target("速度", "rad/s", 100)
        tools = QHBoxLayout()
        self.speed_from = TargetControl._line_edit("起始速度", "", 76)
        self.speed_to = TargetControl._line_edit("结束速度", "", 76)
        self.speed_watch = PushButton("开始测试")
        self.speed_watch.setToolTip("收到采样后运行起速，稳定 200 ms 后切换目标，参考到达后再采 600 ms 并释放。")
        self.speed_watch.clicked.connect(self._request_speed_test)
        self.speed_hint = CaptionLabel("先使能速度模式。测试会清空波形，依次运行两个速度，完成后自动释放。")
        self.speed_hint.setMinimumWidth(0)
        self.speed_hint.setTextFormat(Qt.PlainText)
        self.speed_hint.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.speed_analysis = PushButton("查看结果")
        self.speed_analysis.setEnabled(False)
        self.speed_analysis.clicked.connect(lambda: QMessageBox.information(
            self, "速度响应", self._speed_result))
        self.speed_more = PushButton("调试工具 ▾")
        self.speed_more.clicked.connect(self._speed_menu)
        self.speed_testing = False
        self._speed_result = ""
        for item in (BodyLabel("起速"), self.speed_from, BodyLabel("→ 目标"),
                     self.speed_to, CaptionLabel("rad/s"), self.speed_watch,
                     self.speed_analysis, self.speed_more):
            tools.addWidget(item)
        tools.addStretch()
        return self._mode_page(None, self.speed_control,
                               self._page(tools, self.speed_hint))

    def _speed_menu(self):
        menu = QMenu(self)
        menu.addAction("只看速度跟踪波形", lambda: self._speed_preset(False))
        if self.developer_mode.isChecked():
            menu.addAction("对比转矩电流指令与反馈（Iq）", lambda: self._speed_preset(True))
            menu.addAction("低速波动补偿…", self._show_ripple)
        menu.addAction("如何调整速度 PI？", lambda: QMessageBox.information(
            self, "速度环调参",
            "先确认限流与机械行程，在实际负载下从小幅速度变化开始。\n"
            "逐步提高 Kp 改善跟踪，出现振荡就回退。再逐步增加 Ki 消除持续误差。\n"
            "电流长期满载时先检查负载与加速度。速度参考包含加减速规划。"))
        menu.exec_(self.speed_more.mapToGlobal(self.speed_more.rect().bottomLeft()))
        menu.deleteLater()

    def _request_speed_test(self):
        if self.speed_testing:
            self.action_requested.emit("disable", None)
        else:
            self.action_requested.emit("speed_test", (self.speed_from.text(), self.speed_to.text()))

    def speed_message(self, text):
        self.speed_hint.setText(text)
        self.speed_hint.setToolTip(text)

    def set_speed_testing(self, active, text, result=""):
        self.speed_testing = active
        if active and hasattr(self, "_ripple_dialog"):
            self._ripple_dialog.hide()
        self.speed_watch.setText("中止并释放" if active else "开始测试")
        for widget in (self.speed_from, self.speed_to, self.speed_control, self.speed_more,
                       self.channel_card, self.enable_button,
                       self.mode_combo, self.action_buttons[1]):
            widget.setEnabled(not active)
        self._speed_result = result
        self.speed_analysis.setEnabled(bool(result))
        self.speed_message(text)

    def _show_ripple(self):
        if not hasattr(self,"_ripple_dialog"):
            dialog = self._ripple_dialog = QDialog(self)
            dialog.setWindowTitle("低速补偿 · USB 开发验证")
            layout = QVBoxLayout(dialog)
            layout.addWidget(QLabel("先关闭补偿。在速度模式手动正反转，建议 ±2 rad/s。\n"
                "每个方向点击重新采样，稳定三圈后在运行中取样。\n"
                "取样不会停机。手动释放后再换向或装载。仅写 RAM，装载后默认关闭。"))
            self._ripple_label = QLabel()
            layout.addWidget(self._ripple_label)
            for buttons in [(("重新采样",self._capture_ripple),("取正转",lambda:self._take_ripple(1)),
                             ("取反转",lambda:self._take_ripple(-1))),
                            (("回读",lambda:self._ripple_send(0)),("装载",lambda:self._ripple_send(1)),
                             ("开启",lambda:self._ripple_send(2)),("关闭",lambda:self._ripple_send(3)))]:
                row = QHBoxLayout()
                for title,fn in buttons:
                    button = PushButton(title)
                    button.clicked.connect(fn)
                    row.addWidget(button)
                layout.addLayout(row)
            self._ripple_timer = QTimer(dialog)
            self._ripple_timer.setSingleShot(True)
            self._ripple_timer.timeout.connect(lambda:self.ripple_reply(b""))
        self._ripple_dialog.show()
        self._ripple_send(0)

    def _ripple_send(self, action):
        if self._ripple_timer.isActive():
            return
        if action == 2 and self._ripple_state != 1:
            self._ripple_label.setText("开启前请先回读并核对已装载的系数。")
            return
        try:
            terms = ripple.harmonics(self._ripple_runs[1],self._ripple_runs[-1]) if action==1 else ()
            data = ripple.pack(action, terms)
        except (KeyError,ValueError) as exc:
            self._ripple_label.setText("需要正反两组采样。" if isinstance(exc,KeyError) else str(exc))
            return
        self.ripple_capture = self._ripple_state = None
        self._ripple_request = data
        self._ripple_label.setText("等待读回…")
        self._ripple_timer.start(1500)
        self.action_requested.emit("ripple",data)

    def ripple_reply(self,payload):
        if not hasattr(self,"_ripple_dialog") or self._ripple_request is None:
            return
        self._ripple_timer.stop()
        request, self._ripple_request = self._ripple_request, None
        try:
            state,terms = ripple.unpack(payload)
            if request[0] == 1 and (state != 1 or request[1:] != payload[2:]):
                raise ValueError("装载回读不一致，请检查设备参数。")
            if (request[0] == 2 and state != 2) or (request[0] == 3 and state == 2):
                raise ValueError("补偿开关回读不一致，请重新查询。")
        except ValueError as exc:
            self._ripple_state = None
            self._ripple_label.setText(str(exc))
            return
        self._ripple_state = state
        if request[0] == 1 or state == 2:
            self._ripple_runs.clear()
        self._ripple_label.setText(("未装载","已关闭","已开启")[state] + "  ·  余弦 / 正弦 (mA)" +
            ("\n双向表 · 4～5 rad/s 全量，≤3 或 ≥6 关闭" if len(terms)==8 else "") +
            "".join((("\n正向" if i==0 else "\n反向" if i==4 else "") if len(terms)==8 else "") +
                    f"\n{n} 阶   {a} / {b}" for i,(n,a,b) in enumerate(terms)))

    def _capture_ripple(self):
        if self._ripple_state not in (0,1):
            self._ripple_label.setText("请先关闭并回读补偿。")
            return
        self._start_preset(ripple.CHANNELS)
        self.ripple_capture = deque(maxlen=60000)
        self._ripple_label.setText("采样中，请保持同向匀速至少三圈。")

    def _take_ripple(self,sign):
        self._ripple_runs.pop(sign,None)
        try:
            self._ripple_runs[sign] = ripple.estimate(list(self.ripple_capture or ()),sign)
        except ValueError as exc:
            self._ripple_label.setText(str(exc))
            return
        self.ripple_capture = None
        self._ripple_label.setText("已取得 " + "、".join("正转" if k==1 else "反转" for k in self._ripple_runs))

    def _speed_preset(self, iq):
        channels = ((Didx.DATA_VELOCITY, Didx.DATA_CURRENT_Q_REF, Didx.DATA_CURRENT_Q)
                    if iq else (Didx.DATA_VELOCITY_REF, Didx.DATA_VELOCITY, Didx.DATA_CURRENT))
        if iq and not self.developer_mode.isChecked():
            return
        self._start_preset(channels)
        self.speed_message("观察 Iq 指令和实际电流能否跟上。这里只切换波形，暂停采样不会停机。" if iq else
                           "观察速度参考、实际速度和电流。这里只切换波形，暂停采样不会停机。")

    def _start_preset(self,channels):
        self._clear_wave()
        for combo, channel in zip(self.wave_ch, channels):
            with QSignalBlocker(combo):
                combo.setCurrentIndex(combo.findData(channel))
        self._wave_rows = [True] * WAVE_CHANNEL_COUNT
        self._sync_wave_buttons()
        self._resubscribe()

    def _build_pid_position_page(self):
        self.position_control = self._make_target("位置", "rad", 180)
        return self._mode_page(None, self.position_control)

    def _build_mit_page(self):
        self.mit_position = self._make_target("位置", "rad", 180)

        hint = BodyLabel("使能时应用配置页的 MIT 刚度和阻尼。位置限幅仅约束指令，转子可能越过目标。")
        hint.setWordWrap(True)
        return self._mode_page(None, self.mit_position, hint)

    def _apply_mode(self, index):
        if not 0 <= index < len(MODE_PAGE_MODES):
            return
        self.current_mode = MODE_PAGE_MODES[index][1]
        speed_mode = self.current_mode == eMotorState.MOTOR_SPEED_MODE
        height = MODE_STACK_HEIGHT if index == 0 else 76
        self.mode_stack.setFixedHeight(120 if speed_mode else height)
        self.mode_stack.setCurrentIndex(index)
        self.selectors.setCurrentIndex(index)
        with QSignalBlocker(self.mode_combo):
            self.mode_combo.setCurrentIndex(index)

    def set_mode(self, core_state):
        for index, (_, state) in enumerate(MODE_PAGE_MODES):
            if state == core_state:
                self._apply_mode(index)
                return
        if core_state == eMotorState.MOTOR_IDLE:
            self.current_mode = eMotorState.MOTOR_IDLE
            return
        raise ValueError(f"未知控制模式：{core_state}")

    def get_mode(self):
        return self.current_mode

    @staticmethod
    def _fill_channels(combo, channels, selected=None):
        with QSignalBlocker(combo):
            combo.clear()
            combo.addItem("未选择", userData=None)
            for channel in channels:
                combo.addItem(OBSDATA[channel].name, userData=channel)
            combo.setCurrentIndex(channels.index(selected) + 1 if selected in channels else 0)

    def _set_developer_mode(self, enabled):
        if not enabled and hasattr(self,"_ripple_dialog"):
            self._ripple_dialog.hide()
            self._ripple_runs.clear()
            self.ripple_capture = None
        channels = tuple(OBSDATA) if enabled else CUSTOMER_CHANNELS
        before = self._selected_wave_channels()
        for row, combo in enumerate(self.wave_ch):
            selected = combo.currentData()
            self._fill_channels(combo, channels, selected)
            if selected is not None and selected not in channels:
                self._wave_rows[row] = False
                self.wave_canvas.clear_row(row)
                self._latest_values[row] = None
                self.wave_values[row].setText("--")
        self._sync_wave_buttons()
        if before != self._selected_wave_channels():
            self._resubscribe()

    def _selected_wave_channels(self):
        """返回已选中且处于采样状态的行：(行号, 信号 ID)。"""
        return [
            (index, combo.currentData())
            for index, combo in enumerate(self.wave_ch)
            if self._wave_rows[index] and combo.currentData() is not None
        ]

    def _sync_wave_buttons(self):
        """按钮图标与可用状态跟随选择框和采样状态。"""
        for index, combo in enumerate(self.wave_ch):
            toggle = self.wave_toggles[index]
            has_channel = combo.currentData() is not None
            toggle.setEnabled(has_channel)
            running = self._wave_rows[index] and has_channel
            toggle.setIcon(FIF.PAUSE if running else FIF.PLAY)
            toggle.setToolTip(
                f"通道 {index + 1} {'暂停采样' if running else '开始采样'}"
            )

    def _resubscribe(self):
        """按当前各行状态重新订阅；全部停止时通知业务层退订。"""
        self.ripple_capture = None
        channels = self._selected_wave_channels()
        if channels:
            self.wave_canvas.start()
            self.action_requested.emit("wave_start", {"channels": channels})
        else:
            self.wave_canvas.pause()
            self._refresh_wave_values()
            self.action_requested.emit("wave_stop", None)

    def _toggle_wave_row(self, row):
        """单行启停：暂停只停止写入，已采集的波形与读数保留。"""
        if self.wave_ch[row].currentData() is None:
            return
        self._wave_rows[row] = not self._wave_rows[row]
        if self._wave_rows[row]:
            # 与正在显示的通道共用同一条时间轴，避免从 0 重新起跑。
            self.wave_canvas.align_row(row)
        self._sync_wave_buttons()
        self._resubscribe()

    def _start_all_waves(self):
        """一键开始：所有已选信号的通道同时采样。"""
        if not any(combo.currentData() is not None for combo in self.wave_ch):
            return
        for index, combo in enumerate(self.wave_ch):
            if combo.currentData() is None or self._wave_rows[index]:
                continue
            self._wave_rows[index] = True
            self.wave_canvas.align_row(index)
        self._sync_wave_buttons()
        self._resubscribe()

    def _pause_all_waves(self):
        """一键暂停：停止写入但保留已采集的波形。"""
        if not any(self._wave_rows):
            return
        self._wave_rows = [False] * WAVE_CHANNEL_COUNT
        self._sync_wave_buttons()
        self._resubscribe()

    def _on_wave_channel_changed(self, row):
        """选择信号立即订阅，取消选择仅停止该行。"""
        was_running = self._wave_rows[row]
        combo = self.wave_ch[row]
        # 换了信号就丢掉旧曲线，避免不同量纲的数据接在一起。
        self.wave_canvas.clear_row(row)
        self._latest_values[row] = None
        self.wave_values[row].setText("--")
        self._wave_rows[row] = combo.currentData() is not None
        if self._wave_rows[row]:
            self.wave_canvas.align_row(row)
        self._sync_wave_buttons()
        if was_running or self._wave_rows[row]:
            self._resubscribe()

    def _refresh_wave_values(self):
        """把 示波数据流的最新值按 10Hz 同步到读数标签。"""
        for index, value in enumerate(self._latest_values):
            if value is None:
                continue
            display = f"{value:.6g}"
            if self.wave_values[index].text() != display:
                self.wave_values[index].setText(display)

    def _clear_wave(self):
        self.wave_canvas.clear_waveforms()
        for index in range(WAVE_CHANNEL_COUNT):
            self.wave_values[index].setText("--")
            self._latest_values[index] = None

    def add_wave_data(self, rows, value):
        """rows 为单个行号或行号集合：同一信号可以同时显示在多行。"""
        if not self.wave_canvas.is_running:
            return
        self.wave_canvas.add_waveform_data(rows, value)
        # 界面读数走 10Hz 定时器刷新，这里只记录最新值，避免逐点刷新控件。
        if isinstance(rows, int):
            rows = (rows,)
        for row in rows:
            if 0 <= row < WAVE_CHANNEL_COUNT:
                self._latest_values[row] = float(value)

    def add_wave_batch(self, rows, values):
        if not self.wave_canvas.is_running or not len(values):
            return
        self.wave_canvas.add_waveform_data(rows, values)
        for row in rows:
            self._latest_values[row] = values[-1]

    def record_stream_loss(self, count):
        if count:
            self.ripple_capture = None
        self._stream_loss += count
        self.set_stream_status(self._stream_state)

    def set_stream_status(self, state):
        self._stream_state = state
        suffix = f" · 丢点 {self._stream_loss}" if self._stream_loss else ""
        self.stream_status.setText(state + suffix)

    def set_stream_rate(self, rate):
        self.set_stream_status(f"{rate:.0f} Hz")

    def reset_stream(self):
        self._ripple_state = self.ripple_capture = None
        self._ripple_request = None
        self._ripple_runs.clear()
        if hasattr(self,"_ripple_dialog"):
            self._ripple_dialog.hide()
        self._pause_all_waves()
        self._stream_loss = 0
        self.set_stream_status("待采样")

    def _send_from_button(self, control):
        """点击发送：先把滑条对齐到目标值文本，再下发同一个值。"""
        control.sync_slider()
        self._send_target(control)

    def _send_target(self, control):
        channel = control.target.accessibleName().replace("目标值", "")
        self.action_requested.emit(
            "send_target", {"channel": channel, "value": control.value()}
        )

    def set_targets(self, values):
        for control in self.target_controls:
            key = control.target.accessibleName().replace("目标值", "")
            if key in values:
                control.target.setText(str(values[key]))
                control.target.editingFinished.emit()
