"""参数配置中心：协议驱动的参数卡片与固定校准栏。"""

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QWidget, QHBoxLayout, QVBoxLayout, QStackedWidget
from qfluentwidgets import CaptionLabel, FluentIcon as FIF, HorizontalSeparator, PushButton, StrongBodyLabel
from qfluentwidgets.components.navigation import SegmentedWidget

from protocol import CmdId, PARAMETERS, Pidx
from app.calibration_card import CalibrationCard, CalibrationSpec
from app.ui_components import (
    TabbedPage,
    PlainCard,
    ScrollCard,
    SurfaceCard,
    CompactComboBox,
    icon_action,
)

# ============================================================
# 参数页面分组：字段顺序、页面名称都在这里配置。
# 字段本身的名称/单位/默认值/选项/类型由 protocol 包提供。
# ============================================================
MOTOR_PARAMS = (
    Pidx.PARAM_MOTOR_TYPE,
    Pidx.PARAM_MOTOR_POLEPAIRS,
    Pidx.PARAM_MOTOR_KV,
    Pidx.PARAM_MOTOR_MAX_CURRENT,
    Pidx.PARAM_MOTOR_RATED_CURRENT,
    Pidx.PARAM_MOTOR_RS,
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
            Pidx.PARAM_VELOCITY_LIMIT,
            Pidx.PARAM_POS_PIDMODE,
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
)

MOTION_SECTIONS = (
    ("速度处理", (Pidx.PARAM_ACCELERATION_LIMIT, Pidx.PARAM_DECELERATION_LIMIT)),
    ("弱磁控制", (
        Pidx.PARAM_FW_ENABLE,
        Pidx.PARAM_FW_DUTY_THRESHOLD,
        Pidx.PARAM_FWLKP,
        Pidx.PARAM_FWLKI,
        Pidx.PARAM_FW_CURRENT_RATIO,
    )),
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
            "测量 Rs 和 L0，两项均合格后应用电机参数和电流环增益。\n20 kHz、3～5 A 且预估激励电压足够时采用阶梯测阻，其余情况采用频域测阻。\n电流输入为相电流上限，请在电机与驱动器允许范围内设置。\n"
            "请先固定转子。完成后核对读回的参数，再保存到设备。"
        ),
    ),
    "observer": CalibrationSpec(
        scope="观测器校准",
        with_inputs=True,
        actions=((CmdId.CMD_OBS_TUNNING, "观测器校准"),),
        help_text=(
            "SPI 编码器校准时，电机将正反各转约一圈。请确保空载且转轴可自由旋转。\n"
            "校准电流（A）为相电流上限，不能超过电机额定电流或驱动器允许电流。\n"
            "校准速度（rad/s）为机械转速上限。\n"
            "在允许范围内，适当提高校准电流、降低扫描速度通常有助于减小跟随误差，"
            "提高校准精度。速度越低，校准耗时越长。\n"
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


class ConfigPage(TabbedPage):
    def __init__(self):
        super().__init__("config_page")
        self.main_layout.removeWidget(self.pivot)
        self.main_layout.removeWidget(self.stack)
        body = QHBoxLayout()
        body.setSpacing(16)
        left = QWidget()
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(12)
        left_layout.addWidget(self.pivot)
        left_layout.addWidget(self.stack, 1)
        body.addWidget(left, 1)

        self.action_panel = SurfaceCard()
        self.action_panel.setFixedWidth(60)
        actions = QVBoxLayout(self.action_panel)
        actions.setContentsMargins(12, 12, 12, 12)
        actions.setSpacing(8)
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
        actions.addStretch()
        body.addWidget(self.action_panel)
        # 状态栏展开后保留配置页，空间不足时整组操作按钮仍可滚动访问。
        self.body_scroll, viewport = self.add_scroll("config_body")
        viewport.setAlignment(Qt.Alignment())
        viewport.addLayout(body, 1)
        self.main_layout.addWidget(self.body_scroll, 1)

        self._build_motor()
        self._build_observer()
        self._build_controller()
        self._build_communication()
        self._build_protection()
        self.bind_parameters()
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
            self.bind_action(button, action, lambda: self.config_file.currentText())
        for card in self.findChildren(CalibrationCard):
            card.action_requested.connect(self.action_requested)

    def set_config_files(self, names, current=None):
        self.config_file.clear()
        self.config_file.addItems(list(names))
        if current is not None:
            self.config_file.setCurrentText(current)

    def _build_motor(self):
        layout = self.add_tab("motor", "电机")
        self.motor_scroll = ScrollCard("电机参数")
        self.motor_scroll.add_protocol_fields(*MOTOR_PARAMS)
        layout.addWidget(self.motor_scroll, 1)
        motor, observer = CALIBRATIONS["motor"], CALIBRATIONS["observer"]
        self.motor_calibration = CalibrationCard(CalibrationSpec(
            scope="电机校准", with_inputs=True,
            actions=(motor.actions[0], *observer.actions, motor.actions[1],
                     ("psif_start", "PSIF校准"), ("controller", "控制器校准")),
            help_text=motor.help_text + "\n\n观测器校准\n" + observer.help_text +
                      "\n\n精确RL校准（USB）\n先完成基础 RL 和观测器校准，再固定转子。"
                      "使用 3～5 A 范围内且不超过额定值的校准电流，要求 20 kHz 和有效的编码器反馈。"
                      "分三个方向测阻，双频测量电感。轴向不可信时保留等效电感 L0。"
                      "未接编码器时跳过精确 RL。核对 RAM 参数后手动保存。\n\n" + "支持 14 极对、SPI 编码器、额定电流至少 2 A 的电机。先完成编码器与 RL 校准。"
                      "请固定外壳，保持转子空载、轴端净空。正转目标最高约 215 rpm，期间保持 USB 连接。"
                      "成功后磁链立即应用到 RAM，核对后手动保存。",
        ))
        layout.addWidget(self.motor_calibration)

    def _build_observer(self):
        layout = self.add_tab("observer", "观测器")
        self.observer_nav = SideStack()
        for title, params in OBSERVER_PAGES:
            card = ScrollCard(title)
            card.add_protocol_fields(*params)
            self.observer_nav.add_page(title, page_with(card))
        layout.addWidget(self.observer_nav, 1)

    def _build_controller(self):
        layout = self.add_tab("controller", "控制器")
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
            self.controller_nav.add_page(title, page_with(card))
        self.motion_scroll = ScrollCard("运动处理")
        for index, (title, params) in enumerate(MOTION_SECTIONS):
            if index:
                self.motion_scroll.content.addWidget(HorizontalSeparator())
            self.motion_scroll.content.addWidget(StrongBodyLabel(title))
            self.motion_scroll.add_protocol_fields(*params)
        self.controller_nav.add_page("运动处理", page_with(self.motion_scroll))
        layout.addWidget(self.controller_nav, 1)

    def _build_communication(self):
        layout = self.add_tab("communication", "通讯")
        self.can_card = ScrollCard("CAN")
        self.can_card.content.addWidget(CaptionLabel(
            "节点 ID 为 0～15，同一总线不可重复。保存并重启后生效。\n"
            "静默模式省略成功应答，响应模式返回执行结果。\n"
            "状态反馈模式在接受控制目标后返回位置、速度、Iq 和故障码。"))
        self.can_card.add_protocol_fields(*COMMUNICATION_PARAMS)
        layout.addWidget(self.can_card, 1)
        self.rs485_card = PlainCard("RS485")
        self.rs485_card.content.addWidget(CaptionLabel("RS485（预留）"))
        layout.addWidget(self.rs485_card)

    def _build_protection(self):
        layout = self.add_tab("protection", "保护")
        self.protection_scroll = ScrollCard("保护")
        self.protection_scroll.add_protocol_fields(*PROTECTION_PAGES)
        layout.addWidget(self.protection_scroll, 1)
