"""参数配置中心：协议驱动的参数卡片与固定校准栏。"""

from math import pi
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QWidget, QHBoxLayout, QVBoxLayout, QStackedWidget, QButtonGroup
from qfluentwidgets import ComboBox, CaptionLabel, FluentIcon as FIF, HorizontalSeparator, PushButton, StrongBodyLabel
from qfluentwidgets.components.navigation import SegmentedWidget

from protocol import CmdId, PARAMETERS, Pidx
from app.monitor_page import CanMonitor
from app.ripple import MAP_FIELDS
from app.terminal_page import TerminalPage
from app.calibration_card import CalibrationCard, CalibrationSpec
from app.ui_components import (
    ContentPage,
    ScrollCard,
    SurfaceCard,
    CompactComboBox,
    icon_action,
)

# ============================================================
# 参数页面分组：字段顺序、页面名称都在这里配置。
# 字段本身的名称/单位/默认值/选项/类型由 protocol 包提供。
# ============================================================
PHASE_R = (Pidx.PARAM_MOTOR_RU, Pidx.PARAM_MOTOR_RV, Pidx.PARAM_MOTOR_RW)
PHASE_FIELDS = (*PHASE_R, Pidx.PARAM_PHASE_R_ENABLE, Pidx.PARAM_MOTOR_RS)


def phase_report(values):
    spread = (max(values) - min(values)) / (sum(values) / 3)
    if spread > .100001:
        grade = "严重不平衡，请检查绕组、接线和驱动"
    elif spread > .030001:
        grade = "存在偏差，建议补偿，也可关闭运行"
    else:
        grade = "正常"
    return f"不平衡度 {spread:.2%} · {grade}"


MOTOR_PARAMS = (
    Pidx.PARAM_MOTOR_TYPE,
    Pidx.PARAM_MOTOR_POLEPAIRS,
    Pidx.PARAM_MOTOR_KV,
    Pidx.PARAM_MOTOR_MAX_CURRENT,
    Pidx.PARAM_MOTOR_RATED_CURRENT,
    Pidx.PARAM_MOTOR_RS,
    *PHASE_R,
    Pidx.PARAM_PHASE_R_ENABLE,
    Pidx.PARAM_MOTOR_LD,
    Pidx.PARAM_MOTOR_LQ,
    Pidx.PARAM_MOTOR_PSIF,
    Pidx.PARAM_MOTOR_KE,
    Pidx.PARAM_MOTOR_J,
    Pidx.PARAM_MOTOR_B,
    Pidx.PARAM_CURRENT_FEEDFORWARD,
    Pidx.PARAM_CLBW_COEF,
    Pidx.PARAM_DCLBW,
    Pidx.PARAM_DCLKP,
    Pidx.PARAM_DCLKI,
    Pidx.PARAM_QCLBW,
    Pidx.PARAM_QCLKP,
    Pidx.PARAM_QCLKI,
    Pidx.PARAM_CFALPHA,
)

OBSERVER_PAGES = (
    (
        "通用",
        (
            Pidx.PARAM_SENSORLESS,
            Pidx.PARAM_ROTOR_ENC,
            Pidx.PARAM_ABS_POS_ENC,
            Pidx.PARAM_THETA_OFFSET,
            Pidx.PARAM_POSITIVE_DIR,
        ),
    ),
    ("无感观测器", (Pidx.PARAM_HFI_SMO_THRESHOLD,)),
    ("ABI 编码器", 
     (Pidx.PARAM_ABI_COUNT,
                 Pidx.PARAM_ABI_FILTER,
                 Pidx.PARAM_ABI_INDEX,)
    ),
    (
        "SIN/COS 编码器",
        (
            Pidx.PARAM_SIN_AMP,
            Pidx.PARAM_COS_AMP,
            Pidx.PARAM_SIN_OFFSET,
            Pidx.PARAM_COS_OFFSET,
            Pidx.PARAM_SINCOS_CROSS,
            Pidx.PARAM_SINCOS_RATIO,
            Pidx.PARAM_SINCOS_FL,
        ),
    ),
    ("SPI 编码器", (Pidx.PARAM_ENC_CHIP,)),
)

CONTROLLER_PAGES = (
    (
        "PID",
        (
            Pidx.PARAM_VLKP,
            Pidx.PARAM_VLKI,
            Pidx.PARAM_VSCHED_ENABLE,
            Pidx.PARAM_VSCHED_START,
            Pidx.PARAM_VSCHED_END,
            Pidx.PARAM_VSCHED_RATIO,
            Pidx.PARAM_VELOCITY_LIMIT,
            Pidx.PARAM_POS_PIDMODE,
            Pidx.PARAM_ACCELERATION_LIMIT,
            Pidx.PARAM_DECELERATION_LIMIT,
            Pidx.PARAM_PLKP,
            Pidx.PARAM_PLKI,
            Pidx.PARAM_PLKD,
            Pidx.PARAM_PLALPHA,
            Pidx.PARAM_POS_LIMIT_MODE,
            Pidx.PARAM_POS_MIN_LIMIT,
            Pidx.PARAM_POS_MAX_LIMIT,
        ),
    ),
    (
        "MIT",
        (
            Pidx.PARAM_MIT_KP,
            Pidx.PARAM_MIT_KD,
            Pidx.PARAM_MIT_KPMAX,
            Pidx.PARAM_MIT_KDMAX,
            Pidx.PARAM_MIT_TMAX,
        ),
    ),
    ("低速补偿", MAP_FIELDS),
)

BOOST_PARAMS = (Pidx.PARAM_BOOST_ENABLE, Pidx.PARAM_BOOST_RATIO,
                Pidx.PARAM_BOOST_FULL_SPEED, Pidx.PARAM_BOOST_EXIT_SPEED)

FIELD_WEAKENING_PARAMS = (
    Pidx.PARAM_FW_ENABLE,
    Pidx.PARAM_FW_DUTY_THRESHOLD,
    Pidx.PARAM_FWLKP,
    Pidx.PARAM_FWLKI,
    Pidx.PARAM_FW_CURRENT_RATIO,
)

COMMUNICATION_PARAMS = (
    Pidx.PARAM_CAN_RATE,
    Pidx.PARAM_CAN_ID,
    Pidx.PARAM_CAN_MODE,
)

PROTECTION_PAGES = (
    Pidx.PARAM_UNDERVOLTAGE_THRESHOLD,
    Pidx.PARAM_OVERVOLTAGE_THRESHOLD,
    Pidx.PARAM_OVERTEMP_THRESHOLD,
)

# 校准卡片配置：with_inputs 启用独立电流/速度输入，actions 为 (命令 ID, 按钮文字)。
# help_text 可以直接改成自己的说明，点击 info 按钮弹窗显示。
CALIBRATIONS = {
    "motor": CalibrationSpec(
        scope="电机校准",
        with_inputs=True,
        actions=(
            (CmdId.CMD_RL_TUNNING, "RL校准"),
            ("rl_precision", "精确RL校准"),
        ),
        help_text=(
            "-------RL 校准-------\n"
            "测量 Rs 和 L0，两项均合格后应用电机参数和电流环增益。\n20 kHz、3～5 A 且预估激励电压足够时采用阶梯测阻，其余情况采用频域测阻。\n校准电流限制激励输出，不能超过电机额定电流。过流保护按电机最大电流与驱动器上限中的较小值执行。\n"
            "基础 RL 测量时请先固定转子。完成后核对读回的参数，再保存到设备。"
        ),
    ),
    "observer": CalibrationSpec(
        scope="观测器校准",
        with_inputs=True,
        actions=((CmdId.CMD_OBS_TUNNING, "观测器校准"),),
        help_text=(
            "请确保空载且转轴可自由旋转。SPI 校准正反各转约一圈。\n"
            "SIN/COS 校准先开环旋转拟合波形，再正反扫描方向和零偏。请先核对转子极对数。\n"
            "固件 0.3.27 起使用已配置的 d/q 轴电流环，请先完成 RL 校准或配置电流环增益。\n校准电流（A）为 d 轴励磁目标，不能超过额定电流。过流保护与正常运行一致。\n"
            "0.3.9 起由固件以 10 rad/s 电角速度扫描，只需填写校准电流。\n"
            "其他观测器暂不支持校准。"
        ),
    ),
}


class SideStack(QWidget):
    """使用 Fluent 分段控件的页内导航。"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.layout = QVBoxLayout(self)
        self.layout.setContentsMargins(0, 0, 0, 0)
        self.layout.setSpacing(8)
        self.nav = SegmentedWidget()
        self.nav.setObjectName("sideNavigation")
        self.stack = QStackedWidget()
        self.layout.addWidget(self.nav)
        self.layout.addWidget(self.stack, 1)
        self._routes = []
        self.nav.currentItemChanged.connect(self._on_route_changed)
        self.stack.currentChanged.connect(self._on_stack_changed)

    def add_page(self, name, page):
        route = f"side_{len(self._routes)}"
        self._routes.append(route)
        self.stack.addWidget(page)
        self.nav.addItem(route, name)
        if len(self._routes) == 1:
            self.nav.setCurrentItem(route)
            self.stack.setCurrentIndex(0)

    def _on_route_changed(self, route):
        if route in self._routes:
            self.stack.setCurrentIndex(self._routes.index(route))

    def _on_stack_changed(self, index):
        if 0 <= index < len(self._routes):
            self.nav.setCurrentItem(self._routes[index])


def page_with(*cards):
    """把卡片放进页内导航的页面；卡片占满剩余高度。"""
    page = QWidget()
    layout = QVBoxLayout(page)
    layout.setContentsMargins(0, 0, 0, 0)
    layout.setSpacing(12)
    for card in cards:
        layout.addWidget(card, 1)
    return page


def section_page(*cards):
    """兼容旧代码的普通页面包装。"""
    page = QWidget()
    layout = QVBoxLayout(page)
    layout.setContentsMargins(0, 0, 0, 0)
    layout.setSpacing(12)
    for card in cards:
        layout.addWidget(card)
    layout.addStretch()
    return page


class ConfigPage(ContentPage):
    def __init__(self):
        super().__init__("config_page")
        self._adaptive_psif = False
        self._shaft_psif = False
        self.stack = QStackedWidget()
        self.tabs = {}
        self.page_buttons = {}
        self.navigation = QButtonGroup(self)
        self.body_scroll, viewport = self.add_scroll("config_body")
        viewport.setAlignment(Qt.Alignment())
        viewport.addWidget(self.stack, 1)
        self.main_layout.addWidget(self.body_scroll, 1)

        self.action_panel = SurfaceCard()
        self.action_panel.setFixedWidth(60)
        actions = QVBoxLayout(self.action_panel)
        actions.setContentsMargins(12, 7, 12, 12)
        actions.setSpacing(4)
        self.config_file = CompactComboBox()
        self.config_file.addItem("默认配置")
        self.config_file.setAccessibleName("配置文件")
        self.config_file.setToolTip("配置文件：" + self.config_file.currentText())
        self.config_file.currentTextChanged.connect(
            lambda text: self.config_file.setToolTip("配置文件：" + text)
        )
        actions.addWidget(self.config_file)
        self.action_buttons = []
        for icon, text in [
            (FIF.FOLDER, "加载配置"),
            (FIF.SAVE_AS, "另存配置"),
            (FIF.DELETE, "删除配置"),
            (None, ""),
            (FIF.UP, "读取参数"),
            (FIF.DOWNLOAD, "写入参数"),
            (FIF.SAVE, "保存参数"),
            (FIF.SYNC, "恢复默认参数"),
        ]:
            if icon is None:
                actions.addWidget(HorizontalSeparator())
                continue
            button = icon_action(icon, text)
            actions.addWidget(button)
            self.action_buttons.append(button)
        actions.addWidget(HorizontalSeparator())
        self.rail, rail_layout = self.add_scroll("actions")
        self.rail.setFixedWidth(64)
        rail_layout.addWidget(self.action_panel)
        self._build_motor()
        self._build_observer()
        self._build_controller()
        self._build_communication()
        self._build_protection()
        self._build_calibration()
        self.terminal_page = TerminalPage()
        self.terminal_page.main_layout.setContentsMargins(0, 0, 0, 0)
        self.add_tab("log", "日志", FIF.COMMAND_PROMPT, self.terminal_page)
        self.stack.currentChanged.connect(self._sync_navigation)
        self._sync_navigation(self.stack.currentIndex())
        actions.addStretch()
        self.bind_parameters()
        for key in PHASE_FIELDS:
            self.parameters[key].value_changed.connect(self._update_phase_status)
        self._update_phase_status()
        self.parameters[Pidx.PARAM_MOTOR_POLEPAIRS].value_changed.connect(self._update_psif_speed)
        self._update_psif_speed()
        for button, action in zip(
            self.action_buttons,
            (
                "load_config",
                "save_config_as",
                "delete_config",
                "read_parameters",
                "write_parameters",
                "save_to_device",
                "restore_defaults",
            ),
        ):
            if action == "write_parameters":
                self.write_all_button = button
            self.bind_action(button, action, lambda: self.config_file.currentText())
        for card in self.findChildren(CalibrationCard):
            card.action_requested.connect(self.action_requested)

    def _sync_navigation(self, index):
        self.navigation.button(index).setChecked(True)

    def add_tab(self, route, title, icon, page=None):
        if page is None:
            page = QWidget()
            page.setObjectName(route)
            QVBoxLayout(page).setContentsMargins(0, 0, 0, 0)
        self.tabs[route] = page
        index = self.stack.addWidget(page)
        button = icon_action(icon, title)
        button.setCheckable(True)
        self.navigation.addButton(button, index)
        self.action_panel.layout().addWidget(button)
        self.page_buttons[route] = button
        button.clicked.connect(lambda: self.stack.setCurrentWidget(page))
        return page.layout()

    def _update_phase_status(self, *_):
        try:
            values = [self.get_parameter(key) for key in PHASE_R]
            mean = sum(values) / 3
            enabled = self.get_parameter(Pidx.PARAM_PHASE_R_ENABLE)
            if not any(values):
                text = "尚无三相数据，请执行精确 RL 校准 · 补偿未生效"
            elif min(values) <= 0:
                text = "三相电阻必须均为正值 · 补偿未生效"
            else:
                text = phase_report(values)
                if max(values)-min(values) > .100001*mean:
                    text += " · 补偿不可用"
                elif abs(mean-self.get_parameter(Pidx.PARAM_MOTOR_RS)) > .001*mean:
                    text += " · 均值与 Rs 不符，补偿不可用"
                else:
                    text += " · 补偿" + ("开启" if enabled else "关闭")
        except (ValueError, TypeError, OverflowError):
            text = "请核对三相电阻和 Rs"
        self.phase_status.setText("页面参数 · " + text)

    def set_parameter(self, param_id, value):
        super().set_parameter(param_id, value)
        if param_id in PHASE_FIELDS:
            self._update_phase_status()

    def set_protocol_parameter(self, protocol_id, value):
        updated = super().set_protocol_parameter(protocol_id, value)
        if protocol_id in PHASE_FIELDS:
            self._update_phase_status()
        if protocol_id == Pidx.PARAM_MOTOR_POLEPAIRS:
            self._update_psif_speed()
        return updated

    def set_adaptive_psif(self, enabled, shaft=False):
        self._adaptive_psif = enabled
        self._shaft_psif = shaft
        self._update_psif_speed()

    def _update_psif_speed(self, *_):
        try:
            poles = self.parameters[Pidx.PARAM_MOTOR_POLEPAIRS].value()
            if not poles or poles <= 0:
                raise ValueError
            effective = poles if self._shaft_psif else max(7, poles)
            maximum = min(315, 200 * effective / 7) if self._adaptive_psif else 315
            rpm = maximum / poles * 30 / pi
            text = f"按页面极对数估算，转子最高目标约 {rpm:.0f} rpm。校准不受控制页速度限幅约束。"
        except (ValueError, TypeError):
            text = "自动扫速 · 请先读取转子极对数"
        self.psif_speed.setText(text)

    def set_write_busy(self, busy):
        self.write_all_button.setEnabled(not busy)
        for parameter in self.parameters.values():
            parameter.write_button.setEnabled(not busy)

    def set_config_files(self, names, current=None):
        self.config_file.clear()
        self.config_file.addItems(list(names))
        if current is not None:
            self.config_file.setCurrentText(current)

    def _build_motor(self):
        layout = self.add_tab("motor", "电机配置", FIF.SETTING)
        self.motor_scroll = ScrollCard("电机参数")
        split = MOTOR_PARAMS.index(Pidx.PARAM_PHASE_R_ENABLE)+1
        self.motor_scroll.add_protocol_fields(*MOTOR_PARAMS[:split])
        self.phase_status = CaptionLabel()
        self.phase_status.setWordWrap(True)
        self.motor_scroll.content.addWidget(self.phase_status)
        self.motor_scroll.add_protocol_fields(*MOTOR_PARAMS[split:])
        content = self.motor_scroll.content
        content.addWidget(HorizontalSeparator())
        self.motor_scroll.add_protocol_fields(*FIELD_WEAKENING_PARAMS)
        content.addWidget(HorizontalSeparator())
        self.motor_scroll.add_protocol_fields(*BOOST_PARAMS)
        tip = CaptionLabel("仅速度模式与低速验证使用。非零速度指令下逐渐加入正 Id，"
                           "全增磁速度至退出速度之间线性减小。比例 0.1 表示 10%，最大 0.5 A。"
                           "零速指令下逐渐退出，弱磁优先。")
        tip.setWordWrap(True)
        content.addWidget(tip)
        layout.addWidget(self.motor_scroll, 1)

    def _build_calibration(self):
        motor, observer = CALIBRATIONS["motor"], CALIBRATIONS["observer"]
        self.motor_calibration = CalibrationCard(CalibrationSpec(
            scope="校准", with_inputs=True,
            actions=(motor.actions[0], *observer.actions, motor.actions[1],
                     ("psif_start", "PSIF校准"), ("controller", "控制器校准")),
            help_text=motor.help_text + "\n\n观测器校准\n" + observer.help_text +
                      "\n\n精确RL校准（USB）\n先完成基础 RL 和观测器校准。固定电机外壳，保持转子空载、可自由转动，轴端留空。"
                      "校准电流为激励上限，不能超过电机额定电流与驱动限值。要求 20 kHz 和有效的编码器反馈。"
                      "转子将自动定位到三个方向，稳定后测阻，再分别沿 d、q 轴双频测量电感。轴向不可信时保留等效电感 L0。"
                      "不平衡度为三相极差除以均值。≤3% 正常，超过 3% 至 10% 建议补偿，超过 10% 拒绝应用并检查接线、绕组和驱动。"
                      "电机参数页可独立开关补偿，写入后生效。基础 RL 会清空三相数据，保留开关选择。"
                      "未接编码器时跳过精确 RL。核对 RAM 参数后手动保存。\n\n" + "\n\nPSIF 磁链校准（USB）\n" +
                      "0.3.8 起支持已标定的 SIN/COS 和 SPI 编码器。请核对转子极对数，先完成编码器及 RL 校准。"
                      "无需填写转速。0.3.17 起按转子速度和极对数换算四档电角速度，反复振荡时自动降低本次校准的速度 PI 增益。前三档拟合通过后提前结束。"
                      "请固定外壳，保持转子空载、轴端净空，期间保持 USB 连接。"
                      "固件 0.3.2 起，成功后同时更新 RAM 中的磁链和转矩常数 Kt（覆盖原值）。核对后手动保存。",
        ))
        self.psif_speed = CaptionLabel()
        self.motor_calibration.content.addWidget(self.psif_speed)
        self.main_layout.addWidget(self.motor_calibration)

    def _build_observer(self):
        layout = self.add_tab("observer", "观测器", FIF.VIEW)
        self.observer_nav = SideStack()
        for title, params in OBSERVER_PAGES:
            card = ScrollCard(title)
            if Pidx.PARAM_ROTOR_ENC in params:
                card.content.addWidget(CaptionLabel(
                    "XDr-S 切换转子编码器后需保存并复位。换线前请断电。\n"
                    "SIN/COS 校准后支持闭环换相，复位后机械位置为相对值。先切换配置再接模拟信号，\n"
                    "断开模拟信号后再切回 SPI，保存复位后才可恢复默认值。"))
            if Pidx.PARAM_SIN_AMP in params:
                tip = CaptionLabel(
                    "固件 0.3.11 起自动拟合换相倍率，无需手填。请先核对转子极对数，修改后重新校准。\n"
                    "选择 SIN/COS 并保存复位，重新连接。电机释放后填写校准电流，点击观测器校准。"
                    "校准会驱动电机旋转。完成后核对幅值、偏移、正交校正系数、方向和零偏，再保存参数。\n"
                    "0.3.14 起自动估算滤波系数，0 关闭，越大静止时越平滑，运动时自动减弱。原码和信号角保留滤波前数据。\n"
                    "正交校正系数为 2 表示未标定。手转预览仅用于观测，不会覆盖已保存的校准。")
                tip.setWordWrap(True)
                card.content.addWidget(tip)
            card.add_protocol_fields(*params)
            self.observer_nav.add_page(title, page_with(card))
        layout.addWidget(self.observer_nav, 1)

    def _build_controller(self):
        layout = self.add_tab("controller", "控制器", FIF.DEVELOPER_TOOLS)
        self.controller_nav = SideStack()
        for title, params in CONTROLLER_PAGES:
            card = ScrollCard(title)
            card.add_protocol_fields(*params)
            for protocol_id in (Pidx.PARAM_POS_MIN_LIMIT, Pidx.PARAM_POS_MAX_LIMIT):
                parameter = card.parameters.get(PARAMETERS[protocol_id].name)
                if parameter is None:
                    continue
                button = PushButton("取当前位置", parameter)
                button.setProperty("deviceAction", True)
                button.setAccessibleName(f"取当前位置作为{PARAMETERS[protocol_id].name}")
                parameter.layout().addWidget(button)
                self.bind_action(button, "capture_position_limit", {"id": protocol_id})
            if Pidx.PARAM_VSCHED_ENABLE in params:
                field = card.parameters[PARAMETERS[Pidx.PARAM_VSCHED_ENABLE].name]
                tip = CaptionLabel("速度调度按指令绝对值降低 Kp，有效电机模型可限制高速 Ki。切换后请应用设置、重新整定并回读 PI。")
                tip.setWordWrap(True)
                card.content.insertWidget(card.content.indexOf(field) + 1, tip)
            if params == MAP_FIELDS:
                tip = CaptionLabel("在控制器校准中执行低速补偿辨识。复验通过后系数写入 RAM，默认关闭。"
                                   "写入开关后，使用保存参数保留设置。每次写入系数会同时写入两组，未用组全部填 0。"
                                   "两组幅值之和不得超过 200 mA。更换电机或编码器前请清零两组并关闭。")
                tip.setWordWrap(True)
                card.content.addWidget(tip)
            self.controller_nav.add_page(title, page_with(card))
        layout.addWidget(self.controller_nav, 1)

    def _build_communication(self):
        layout = self.add_tab("communication", "通讯", FIF.CHAT)
        self.can_card = ScrollCard("CAN")
        self.can_card.content.addWidget(CaptionLabel(
            "节点 ID 为 0～15，同一总线不可重复。保存并重启后生效。\n"
            "静默模式省略成功应答，响应模式返回执行结果。\n"
            "状态反馈模式在接受控制目标后返回位置、速度、Iq 和故障码。"))
        self.can_card.add_protocol_fields(*COMMUNICATION_PARAMS)
        layout.addWidget(self.can_card, 1)
        self.can_monitor = CanMonitor()
        layout.addWidget(self.can_monitor, 1)

    def _build_protection(self):
        layout = self.add_tab("protection", "保护", FIF.CERTIFICATE)
        self.protection_scroll = ScrollCard("保护")
        self.protection_scroll.add_protocol_fields(*PROTECTION_PAGES)
        layout.addWidget(self.protection_scroll, 1)
