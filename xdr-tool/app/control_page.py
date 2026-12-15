"""同屏显示波形与手动控制，不连接设备。"""

from PyQt5.QtCore import Qt, QTimer, QSignalBlocker
from PyQt5.QtWidgets import (
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QSizePolicy,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)
from qfluentwidgets import (
    BodyLabel,
    CheckBox,
    ComboBox,
    DoubleSpinBox,
    FluentIcon as FIF,
    HorizontalSeparator,
    LineEdit,
    PushButton,
    Slider,
    ToolButton,
    VerticalSeparator,
    setCustomStyleSheet,
)
from qfluentwidgets.components.navigation import SegmentedWidget

from protocol import Didx, OBSDATA, eMotorState
from app.ui_components import ContentPage, SectionCard, icon_action, preview_button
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
MODE_STACK_HEIGHT = 96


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
        self.minimum = QLabel("0")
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
        row.addWidget(self.slider, 1)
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
        self.target.blockSignals(True)
        self.target.setText(f"{value:.2f}")
        self.target.blockSignals(False)

    def _from_target(self):
        end = self._number(self.maximum, 0.0)
        value = self._number(self.target, 0.0)
        if end != 0.0:
            value = max(min(value, max(0.0, end)), min(0.0, end))
        self.target.setText(f"{value:.2f}")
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
        content_widget = QWidget()
        content = QVBoxLayout(content_widget)
        content.setContentsMargins(0, 0, 0, 4)
        content.setSpacing(12)
        self.main_layout.addWidget(content_widget, 1)
        self.control_content = content_widget
        row = QHBoxLayout()
        row.setSpacing(12)
        wave_colors = tuple(
            CHANNEL_COLORS[index % len(CHANNEL_COLORS)]
            for index in range(WAVE_CHANNEL_COUNT)
        )
        # 波形区在左并占据主要宽度，通道列在右单独一条。
        plot = SectionCard("波形")
        self.wave_canvas = WaveformWidget(colors=wave_colors)
        plot.content.addWidget(self.wave_canvas, 1)
        row.addWidget(plot, 1)

        self.channel_card = SectionCard("采样通道")
        self.channel_card.setFixedWidth(180)
        self.channel_card.content.setSpacing(8)
        self.developer_mode = CheckBox("开发者模式")
        self.developer_mode.setToolTip("显示全部观测量，仅本次启动有效")
        self.channel_card.content.addWidget(self.developer_mode)
        self.wave_ch, self.wave_badges = [], []
        self.wave_toggles, self.wave_values = [], []
        for index in range(1, WAVE_CHANNEL_COUNT + 1):
            color = wave_colors[index - 1]
            channel = QVBoxLayout()
            channel.setContentsMargins(0, 0, 0, 0)
            channel.setSpacing(4)

            badge = QLabel()
            badge.setFixedSize(4, 28)
            badge.setAccessibleName(f"通道 {index} 颜色")
            badge.setStyleSheet(f"background-color: {color}; border-radius: 2px;")
            combo = ComboBox()
            combo.setMinimumWidth(0)
            combo.setFixedHeight(32)
            self._fill_channels(combo, CUSTOMER_CHANNELS)
            combo.setAccessibleName(f"通道 {index} 信号")
            select_row = QHBoxLayout()
            select_row.setContentsMargins(0, 0, 0, 0)
            select_row.setSpacing(6)
            select_row.addWidget(badge)
            select_row.addWidget(combo, 1)
            channel.addLayout(select_row)

            value = LineEdit()
            value.setReadOnly(True)
            value.setFixedHeight(32)
            value.setText("--")
            value.setAlignment(Qt.AlignCenter)
            value.setAccessibleName(f"通道 {index} 当前值")
            value.setToolTip(f"通道 {index} 当前值")
            toggle = ToolButton(FIF.PLAY)
            toggle.setFixedSize(32, 32)
            toggle.setEnabled(False)
            toggle.setAccessibleName(f"通道 {index} 采样")
            toggle.setToolTip(f"通道 {index} 开始采样")
            control_row = QHBoxLayout()
            control_row.setContentsMargins(0, 0, 0, 0)
            control_row.setSpacing(6)
            control_row.addWidget(value, 1)
            control_row.addWidget(toggle)
            channel.addLayout(control_row)

            self.channel_card.content.addLayout(channel)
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
        self.channel_card.content.addWidget(HorizontalSeparator())
        # 三个全局按钮竖排：开始、暂停、清空。
        self.wave_start_all_button = preview_button("开始采样", primary=True)
        self.wave_pause_all_button = PushButton("暂停采样")
        self.wave_clear_button = PushButton("清空")
        for button in (
            self.wave_start_all_button,
            self.wave_pause_all_button,
            self.wave_clear_button,
        ):
            button.setFixedHeight(32)
            self.channel_card.content.addWidget(button)
        self.stream_status = BodyLabel("待采样")
        self.channel_card.content.addWidget(self.stream_status)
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
        self.developer_mode.toggled.connect(self._set_developer_mode)
        self._sync_wave_buttons()
        for row, combo in enumerate(self.wave_ch):
            combo.currentIndexChanged.connect(
                lambda _index, r=row: self._on_wave_channel_changed(r)
            )
        # 1kHz 数据流不直接刷界面：按 10Hz 把最新值同步到数值框。
        self._value_timer = QTimer(self)
        self._value_timer.timeout.connect(self._refresh_wave_values)
        self._value_timer.start(100)

        self.control_card = SectionCard("手动控制")
        self.control_card.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.control_card.content.setContentsMargins(12, 10, 12, 12)
        control_body = QHBoxLayout()
        control_body.setSpacing(12)

        self.control_side = QWidget()
        self.control_side.setFixedWidth(120)
        side = QVBoxLayout(self.control_side)
        side.setContentsMargins(0, 0, 0, 0)
        side.setSpacing(8)
        self.action_buttons = []
        for text in ["释放电机", "设置零点"]:
            button = preview_button(text)
            button.setFixedWidth(120)
            side.addWidget(button)
            self.action_buttons.append(button)
        side.addStretch()
        control_body.addWidget(self.control_side)

        divider = VerticalSeparator()
        divider.setFixedWidth(1)
        divider.setMinimumHeight(140)
        control_body.addWidget(divider)

        self.enable_buttons = []
        self.mode_nav = SegmentedWidget()
        self.mode_stack = QStackedWidget()
        self.mode_stack.setFixedHeight(MODE_STACK_HEIGHT)
        self.mode_routes = []
        self._mode_syncing = False
        builders = (
            self._build_openloop_page,
            self._build_current_torque_page,
            self._build_pid_speed_page,
            self._build_pid_position_page,
            self._build_mit_page,
        )
        for index, ((label, _), builder) in enumerate(zip(MODE_PAGE_MODES, builders)):
            route = f"control_mode_{index}"
            self.mode_routes.append(route)
            self.mode_nav.addItem(route, label)
            self.mode_stack.addWidget(builder())

        right = QVBoxLayout()
        right.setContentsMargins(0, 0, 0, 0)
        right.setSpacing(8)
        right.addWidget(self.mode_nav)
        right.addWidget(self.mode_stack, 1)
        control_body.addLayout(right, 1)
        self.control_card.content.addLayout(control_body)
        content.addWidget(self.control_card)

        # 对外暴露的三个目标控件：位置 / 速度 / 电流
        self.target_controls = [
            self.position_control,
            self.speed_control,
            self.current_control,
        ]
        self.targets = [control.target for control in self.target_controls]

        self.mode_nav.currentItemChanged.connect(self._on_mode_route_changed)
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
        """模式页：左侧使能/选择列，右侧滑条或 CSV 控制。"""
        page = QWidget()
        row = QHBoxLayout(page)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(10)

        left = QVBoxLayout()
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(8)
        enable = preview_button("使能", primary=True)
        enable.setFixedWidth(100)
        enable.setAccessibleName("使能电机")
        enable.clicked.connect(lambda: self.action_requested.emit("enable", None))
        left.addWidget(enable)
        self.enable_buttons.append(enable)
        if selector is not None:
            selector.setFixedWidth(100)
            selector.setFixedHeight(32)
            left.addWidget(selector)
        left.addStretch()
        row.addLayout(left)

        divider = VerticalSeparator()
        divider.setFixedWidth(1)
        divider.setMinimumHeight(60)
        row.addWidget(divider)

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
        self.field_weakening_kind = ComboBox()
        self.field_weakening_kind.setFixedHeight(32)
        self.field_weakening_kind.addItem("禁用弱磁", userData=0)
        self.field_weakening_kind.addItem("启用弱磁", userData=1)
        self.field_weakening_kind.setAccessibleName("模式")
        self.speed_control = self._make_target("速度", "rad/s", 100)
        return self._mode_page(self.field_weakening_kind, self.speed_control)

    def _build_pid_position_page(self):
        self.position_control = self._make_target("位置", "rad", 180)
        return self._mode_page(None, self.position_control)

    def _build_mit_page(self):
        self.mit_position = self._make_target("位置", "rad", 180)

        execution = QHBoxLayout()
        execution.setContentsMargins(0, 0, 0, 0)
        execution.setSpacing(8)
        execution.addWidget(BodyLabel("CSV"))
        self.mit_csv_path = LineEdit()
        self.mit_csv_path.setReadOnly(True)
        self.mit_csv_path.setFixedHeight(32)
        self.mit_csv_path.setPlaceholderText("选择 CSV 轨迹文件")
        self.mit_csv_button = icon_action(FIF.FOLDER, "选择 CSV 文件")
        self.mit_csv_button.clicked.connect(self._choose_mit_csv)
        execution.addWidget(self.mit_csv_path, 1)
        execution.addWidget(self.mit_csv_button)

        execution.addWidget(BodyLabel("周期(ms)"))
        self.mit_period = DoubleSpinBox()
        self.mit_period.setRange(1, 60000)
        self.mit_period.setDecimals(0)
        self.mit_period.setValue(100)
        self.mit_period.setFixedSize(120, 32)
        execution.addWidget(self.mit_period)

        self.mit_config_send = preview_button("开始执行", primary=True)
        self.mit_config_send.setIcon(FIF.PLAY)
        self.mit_config_send.setFixedHeight(32)
        self.mit_config_send.clicked.connect(self._send_mit_config)
        execution.addWidget(self.mit_config_send)

        self.mit_kind = ComboBox()
        self.mit_kind.setFixedHeight(32)
        self.mit_kind.addItem("滑条控制", userData=0)
        self.mit_kind.addItem("CSV控制", userData=1)
        self.mit_kind.setAccessibleName("MIT 控制方式")

        self.mit_stack = QStackedWidget()
        self.mit_stack.setFixedHeight(72)
        self.mit_stack.addWidget(self._page(self.mit_position))
        self.mit_stack.addWidget(self._page(execution))
        self.mit_kind.currentIndexChanged.connect(self.mit_stack.setCurrentIndex)

        return self._mode_page(self.mit_kind, self.mit_stack)

    def _choose_mit_csv(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "选择 MIT CSV 轨迹", "", "CSV 文件 (*.csv)"
        )
        if path:
            self.mit_csv_path.setText(path)

    def _send_mit_config(self):
        self.action_requested.emit(
            "send_mit_config",
            {
                "csv": self.mit_csv_path.text(),
                "period_ms": self.mit_period.value(),
            },
        )

    def _on_mode_route_changed(self, route):
        if route in self.mode_routes:
            self._apply_mode(self.mode_routes.index(route))

    def _apply_mode(self, index):
        if self._mode_syncing or not 0 <= index < len(MODE_PAGE_MODES):
            return
        self._mode_syncing = True
        self.current_mode = MODE_PAGE_MODES[index][1]
        self.mode_stack.setCurrentIndex(index)
        self.mode_nav.setCurrentItem(self.mode_routes[index])
        self._mode_syncing = False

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
        """切换信号，保留该行原有的采样状态。"""
        was_running = self._wave_rows[row]
        combo = self.wave_ch[row]
        # 换了信号就丢掉旧曲线，避免不同量纲的数据接在一起。
        self.wave_canvas.clear_row(row)
        self._latest_values[row] = None
        if combo.currentData() is None:
            self._wave_rows[row] = False
            self.wave_values[row].setText("--")
        elif self._wave_rows[row]:
            self.wave_canvas.align_row(row)
        self._sync_wave_buttons()
        if was_running:
            self._resubscribe()

    def _refresh_wave_values(self):
        """把 1kHz 数据流的最新值按 10Hz 同步到数值框。"""
        for index, value in enumerate(self._latest_values):
            if value is None:
                continue
            display = f"{value:.3f}"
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
        # 界面读数走 10Hz 定时器刷新，这里只记录最新值，避免 1kHz 刷控件。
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
        self._stream_loss += count
        self.set_stream_status("采样中")

    def set_stream_status(self, state):
        suffix = f" · 丢帧 {self._stream_loss}" if self._stream_loss else ""
        self.stream_status.setText(state + suffix)

    def reset_stream(self):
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
