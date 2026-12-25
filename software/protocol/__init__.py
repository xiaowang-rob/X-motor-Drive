# 此文件由 protocol/gen_protocol.py 自动生成，请勿手动修改

class eFieldValueType:
    FLD_U8 = 0  # uint8_t
    FLD_U16 = 1  # uint16_t
    FLD_U32 = 2  # uint32_t
    FLD_F32 = 3  # float
    FLD_BOOL = 4  # bool
    FLD_I4 = 5  # int8_t
    FLD_I16 = 6  # int16_t
    FLD_I24 = 7  # int32_t
    FLD_U24 = 8  # uint32_t

FieldValueType = eFieldValueType

class Pidx:
    PARAM_MOTOR_TYPE = 1  # 电机类型
    PARAM_MOTOR_POLEPAIRS = 2  # 极对数
    PARAM_MOTOR_KV = 3  # 电机KV值
    PARAM_MOTOR_RATED_CURRENT = 4  # 额定电流
    PARAM_MOTOR_RS = 5  # 定子电阻(Rs)
    PARAM_MOTOR_LD = 6  # d轴电感(Ld)
    PARAM_MOTOR_LQ = 7  # q轴电感(Lq)
    PARAM_MOTOR_PSIF = 8  # 永磁体磁链(λ)
    PARAM_MOTOR_KE = 9  # 转矩常数(Kt)
    PARAM_MOTOR_J = 10  # 转动惯量(J)
    PARAM_MOTOR_B = 11  # 粘滞摩擦系数(B)
    PARAM_CLBW_COEF = 12  # 电流环带宽系数
    PARAM_DCLBW = 13  # d轴电流环带宽
    PARAM_DCLKP = 14  # d轴电流环Kp
    PARAM_DCLKI = 15  # d轴电流环Ki
    PARAM_QCLBW = 16  # q轴电流环带宽
    PARAM_QCLKP = 17  # q轴电流环Kp
    PARAM_QCLKI = 18  # q轴电流环Ki
    PARAM_CFALPHA = 19  # 电流滤波系数
    PARAM_SENSORLESS = 20  # 无感观测
    PARAM_ROTOR_ENC = 21  # 转子编码器
    PARAM_ABS_POS_ENC = 22  # 绝对位置编码器
    PARAM_THETA_OFFSET = 23  # 角度偏移
    PARAM_POSITIVE_DIR = 24  # 方向反转
    PARAM_HFI_SMO_THRESHOLD = 25  # HFI/SMO切换下限
    PARAM_ABI_COUNT = 34  # ABI编码器线数
    PARAM_ABI_FILTER = 35  # 滤波系数
    PARAM_ABI_INDEX = 36  # abi编码器有无 I输入
    PARAM_SIN_AMP = 37  # SIN幅值
    PARAM_COS_AMP = 38  # COS幅值
    PARAM_SIN_OFFSET = 39  # SIN偏移
    PARAM_COS_OFFSET = 40  # COS偏移
    PARAM_SINCOS_FL = 41  # 正交信号滤波系数
    PARAM_VLKP = 43  # 速度环Kp
    PARAM_VLKI = 44  # 速度环Ki
    PARAM_VELOCITY_LIMIT = 45  # 速度限制
    PARAM_POS_PIDMODE = 46  # 位置环模式
    PARAM_PLKP = 47  # 位置环Kp
    PARAM_PLKI = 48  # 位置环Ki
    PARAM_PLKD = 49  # 位置环Kd
    PARAM_PLALPHA = 50  # 位置环滤波系数
    PARAM_POS_LIMIT_MODE = 51  # 位置限制模式
    PARAM_POS_MIN_LIMIT = 52  # 最小位置
    PARAM_POS_MAX_LIMIT = 53  # 最大位置
    PARAM_MIT_KP = 54  # MIT 刚度(Kp)
    PARAM_MIT_KD = 55  # MIT 阻尼(Kd)
    PARAM_MIT_KPMAX = 56  # MIT 最大刚度
    PARAM_MIT_KDMAX = 57  # MIT 最大阻尼
    PARAM_MIT_TMAX = 58  # MIT最大扭矩
    PARAM_FWLKP = 59  # 弱磁Kp
    PARAM_FWLKI = 60  # 弱磁Ki
    PARAM_ACCELERATION_LIMIT = 62  # 加速度限制
    PARAM_DECELERATION_LIMIT = 63  # 减速度限制
    PARAM_UNDERVOLTAGE_THRESHOLD = 66  # 欠压阈值
    PARAM_OVERVOLTAGE_THRESHOLD = 67  # 过压阈值
    PARAM_OVERTEMP_THRESHOLD = 68  # 过温阈值
    PARAM_CAN_RATE = 71  # CAN速率
    PARAM_CAN_ID = 72  # CAN ID
    PARAM_CAN_MODE = 73  # CAN模式
    PARAM_FW_DUTY_THRESHOLD = 74  # 弱磁触发阈值
    PARAM_FW_CURRENT_RATIO = 75  # 弱磁电流上限比例
    PARAM_CURRENT_FEEDFORWARD = 76  # 电流环前馈
    PARAM_FW_ENABLE = 80  # 启用弱磁
    PARAM_MOTOR_MAX_CURRENT = 77  # 电机最大电流
    PARAM_SINCOS_CROSS = 78  # 正交校正系数
    PARAM_SINCOS_RATIO = 79  # 正交信号换相倍率
    PARAM_MOTOR_RU = 81  # U相等效电阻(Ru)
    PARAM_MOTOR_RV = 82  # V相等效电阻(Rv)
    PARAM_MOTOR_RW = 83  # W相等效电阻(Rw)
    PARAM_PHASE_R_ENABLE = 84  # 三相电阻补偿
    PARAM_BOOST_RATIO = 85  # 增磁电流比例 (0～0.1)
    PARAM_BOOST_FULL_SPEED = 86  # 全增磁速度
    PARAM_BOOST_EXIT_SPEED = 87  # 增磁退出速度
    PARAM_BOOST_ENABLE = 88  # 启动与低速增磁
    PARAM_VSCHED_START = 89  # Kp调度起始速度
    PARAM_VSCHED_END = 90  # Kp调度结束速度
    PARAM_VSCHED_RATIO = 91  # 高速Kp比例（大于0且不超过1）
    PARAM_VSCHED_ENABLE = 92  # 速度环Kp调度
    PARAM_RIPPLE_ORDER1 = 93  # 补偿1阶次
    PARAM_RIPPLE_COS1 = 94  # 补偿1余弦
    PARAM_RIPPLE_SIN1 = 95  # 补偿1正弦
    PARAM_RIPPLE_ORDER2 = 96  # 补偿2阶次
    PARAM_RIPPLE_COS2 = 97  # 补偿2余弦
    PARAM_RIPPLE_SIN2 = 98  # 补偿2正弦
    PARAM_RIPPLE_ENABLE = 99  # 低速波动补偿
    PARAM_SL_HFI_VOLT = 100  # HFI注入电压
    PARAM_SL_POL_VOLT = 101  # 极性脉冲电压
    PARAM_SL_BLEND_RATIO = 102  # 过渡带上限倍率
    PARAM_SL_HFI_BW = 103  # HFI跟踪增益倍率
    PARAM_SL_SMO_GAIN = 104  # SMO滑模增益倍率
    PARAM_ALL = 255  # 全部参数；写入时仅发送此 ID 表示应用全部已写入参数，重置时表示全部重置，不携带 value
    NUM_OF_PARAM = 105  # PARAM总数
PARAM_NUM = 105

class Didx:
    DATA_CURRENT_U = 1  # U相电流
    DATA_CURRENT_V = 2  # V相电流
    DATA_CURRENT_W = 3  # W相电流
    DATA_CURRENT_D = 4  # D轴电流
    DATA_CURRENT_Q = 5  # Q轴电流
    DATA_CURRENT_D_REF = 6  # D轴电流参考
    DATA_CURRENT_Q_REF = 7  # Q轴电流参考
    DATA_CURRENT_REF = 8  # 设定电流
    DATA_CURRENT = 9  # 当前电流
    DATA_DUTY = 10  # 输出占空比
    DATA_VELOCITY = 11  # 速度
    DATA_VELOCITY_REF = 12  # 速度参考
    DATA_THETA_ELEC = 13  # 电角度
    DATA_THETA_MECH = 14  # 机械角度
    DATA_POSITION = 15  # 位置
    DATA_POSITION_REF = 16  # 位置参考
    DATA_MOTOR_STATE = 17  # 电机状态
    DATA_FAULT = 18  # 故障
    DATA_VBUS = 19  # 母线电压
    DATA_DRIVER_TEMP = 20  # 驱动温度
    DATA_THETA_ELEC_REF = 21  # 开环指令电角度
    DATA_CTRL_MAX_US = 22  # 控制耗时峰值
    DATA_PEAK_MAX_US = 23  # 顶点至控制完成
    DATA_VALLEY_MAX_US = 24  # 谷点至选相完成
    DATA_VOLTAGE_D = 25  # D轴电压
    DATA_VOLTAGE_Q = 26  # Q轴电压
    DATA_VOLTAGE_USE = 27  # 电压利用率
    DATA_CURRENT_SATURATED = 28  # 电流环饱和
    DATA_ADC1_RAW = 29  # ADC1原始值
    DATA_ADC2_RAW = 30  # ADC2原始值
    DATA_ZERO_W1 = 31  # W相 ADC1 零点
    DATA_ZERO_V1 = 32  # V相 ADC1 零点
    DATA_ZERO_U2 = 33  # U相 ADC2 零点
    DATA_ZERO_V2 = 34  # V相 ADC2 零点
    DATA_SAMPLE_PAIR = 35  # 采样相组
    DATA_SAMPLE_ERRORS = 36  # 采样异常计数
    DATA_ZERO_NOISE = 37  # 零点噪声峰峰值
    DATA_LIMIT_FLAGS = 38  # 限幅状态
    DATA_ENC_RAW_ANGLE = 39  # 编码器原始角
    DATA_ENC_PLL_ANGLE = 40  # PLL机械角
    DATA_ENC_ERROR = 41  # PLL角度残差
    DATA_ENC_INTERVAL_US = 42  # 编码器采样间隔
    DATA_ENC_ERRORS = 43  # 编码器通信错误计数
    DATA_ENC_AGE_US = 44  # 编码器样本年龄
    DATA_SLOT_MOTION_US = 45  # 运动规划时隙最大耗时
    DATA_SLOT_MEASURE_US = 46  # 测量时隙最大耗时
    DATA_SLOT_CONFIG_US = 47  # 配置时隙最大耗时
    DATA_SLOT_POSITION_US = 48  # 位置时隙最大耗时
    DATA_SLOT_VELOCITY_US = 49  # 速度时隙最大耗时
    DATA_SLOT_FAST_US = 50  # 纯快环时隙最大耗时
    DATA_CAN_BUS_OFF = 51  # CAN Bus-Off 次数
    DATA_CAN_TX_DROP = 52  # CAN 发送入队失败次数
    DATA_CAN_TX_CANCEL = 53  # CAN 发送取消请求次数
    DATA_CAN_RX_LOST = 54  # CAN 硬件接收溢出事件
    DATA_CAN_RX_FULL = 55  # CAN 软件队列满丢帧数
    DATA_CAN_TIMEOUT = 56  # CAN 控制超时释放次数
    DATA_SIN_RAW = 57  # SIN 原码 (PA6)
    DATA_COS_RAW = 58  # COS 原码 (PA7)
    DATA_SIN_NORM = 59  # SIN 校正值
    DATA_COS_NORM = 60  # COS 校正值
    DATA_SINCOS_ANGLE = 61  # SinCos 信号角
    DATA_DUTY_U = 62  # U相输出占空比
    DATA_DUTY_V = 63  # V相输出占空比
    DATA_DUTY_W = 64  # W相输出占空比
    DATA_SL_THETA_HFI = 65  # 无感 HFI 电角度
    DATA_SL_THETA_SMO = 66  # 无感 SMO 电角度
    DATA_SL_OMEGA = 67  # 无感估计速度
    DATA_SL_ALPHA = 68  # 无感融合权重
    DATA_SL_STAGE = 69  # 无感运行阶段
    DATA_SL_FAULT = 70  # 无感自诊断码
    DATA_SL_POL_DELTA = 71  # 无感极性响应差
    NUM_OF_DATA = 72  # DATA总数
DATA_NUM = 72

class CmdId:
    CMD_CONNECT = 240  # 设置连接状态并返回应用版本和支持的硬件版本范围
    CMD_HEARTBEAT = 251  # 心跳状态与示波独立；空请求返回基础字段，单字节 0x01 请求追加三个 f32（电流 A、占空比 0~1、额定电流 A）；0x02 再追加限幅位图 u8（电流 1、速度 2、位置 4）
    CMD_CORE_NRST = 253  # 清除错误，保持电机释放
    CMD_SYSTEM_RESET = 252  # 系统复位
    CMD_RL_TUNNING = 225  # RL校准
    CMD_PSIF_TUNNING = 226  # Psif校准
    CMD_MECH_TUNNING = 227  # 机械参数校准
    CMD_OBS_TUNNING = 228  # 观测器校准
    CMD_PID_TUNNING = 229  # 控制器校准
    CMD_MIT_TUNNING = 230  # MIT参数校准
    CMD_RL_DIAGNOSTIC = 231  # RL 频域诊断，只返回结果，不应用参数
    CMD_SPEED_RIPPLE = 232  # USB 速度补偿 RAM，0 查询 1 装载并关闭 2 开启 3 关闭，未用槽全部填零
    CMD_PARAM_RELOAD = 196  # 参数重置；特殊 ID 见 parameter.yaml
    CMD_PARAM_WRITE = 197  # 参数写入；特殊 ID 见 parameter.yaml，特殊 ID 不携带 value
    CMD_PARAM_READ = 198  # 参数读取
    CMD_PARAM_SAVE = 199  # 参数保存
    CMD_DATA_ASK = 200  # 观测数据查询；回复解码需要请求的 id 上下文
    CMD_CAN_STATUS = 204  # CAN 单帧状态，只读。各有符号字段最小编码表示无效
    CMD_DATA_STREAM_SET = 201  # 示波数据流订阅，XDr-S 最多 3 路，ids 后追加 0xA1 请求带序号和时间的上报，USB 可追加 0xA2 请求每包两个独立采样点
    CMD_CTRL_CONFIG = 176  # 控制模式配置；首字节取自 obsdata 的 eMotorState，普通分支共 2 字节，MIT 分支共 8 字节
    CMD_OPENLOOP_CTRL = 177  # 开环控制；角度/速度模式由 CMD_CTRL_CONFIG 配置
    CMD_CUR_TAU_CTRL = 179  # 电流/力矩控制；电流/力矩模式由 CMD_CTRL_CONFIG 配置
    CMD_PID_VEL_CTRL = 180  # 速度PID控制
    CMD_PID_POS_CTRL = 181  # 位置PID控制
    CMD_MIT_CTRL = 182  # MIT控制；配置正指数 6/8，线上为 -6/-8
    CMD_DISABLE = 187  # 释放电机
    CMD_SET_ZERO_POS = 189  # 设置零点
    CMD_SET_LIMIT_POS = 190  # 以当前位置设置极限位置
    CMD_ASK_DEVICE_MESSAGE = 168  # 查询设备信息
    CMD_DATA_STREAM = 202  # 示波数据流主动上报；0xA1 扩展订阅在 values 后追加小端 u32 序号及 u32 发送调度毫秒计数；USB 0xA2 串联两条完整 0xA1 记录，标称间隔 500 µs，每点独立计序
    CMD_FAULT_LOG = 203  # 首次故障锁存时上报现场文本

class eUartFrame:
    UART_PACKET_HEAD = 129  # 包头
    UART_PACKET_TAIL = 142  # 包尾

UartFrame = eUartFrame

class eFeedBack:
    FB_EXECUTE = 145  # 执行成功
    FB_FAILURE = 158  # 执行失败

FeedBack = eFeedBack

class eCalibrationResult:
    CAL_OK = 0  # 成功
    CAL_INVALID_REQUEST = 1  # 请求参数无效
    CAL_BUSY = 2  # 电机或校准正忙
    CAL_NOT_READY = 3  # 校准启动条件未满足
    CAL_UNSUPPORTED = 4  # 校准尚未实现
    CAL_ABORTED = 5  # 校准已取消
    CAL_LINK_TIMEOUT = 6  # 校准连接超时
    CAL_TIMEOUT = 7  # 校准算法超时
    CAL_INVALID_DATA = 8  # 校准数据或辨识结果无效
    CAL_NOISE = 9  # 校准数据噪声过大
    CAL_IMBALANCE = 10  # 相电阻不平衡
    CAL_UNDERVOLTAGE = 11  # 校准时母线低电压
    CAL_OVERVOLTAGE = 12  # 校准时母线过电压
    CAL_OVERCURRENT = 13  # 校准时过电流
    CAL_PROTECTION = 14  # 校准被运行保护中止
    CAL_APPLY_FAILED = 15  # 校准结果应用失败
    CAL_OVERTEMP = 16  # 校准时过温
    CAL_RS_CROSS_CURRENT = 17  # R 扫幅横向电流超限
    CAL_RS_FIT_RESIDUAL = 18  # R 拟合残差过大
    CAL_LS_WEAK_SIGNAL = 19  # L 注入响应过小
    CAL_SAMPLE_SYNC = 20  # 校准 ADC 与 PWM 对拍失败
    CAL_ENCODER_SIGNAL = 21  # SPI 编码器数据失效
    CAL_ENCODER_FIT = 22  # 编码器方向或零偏拟合失败
    CAL_ENCODER_POLE_PAIRS = 23  # 编码器扫描极对数不匹配

CalibrationResult = eCalibrationResult

class eMotorList:
    MOTOR_PMSM = 0  # PMSM-永磁同步电机
    MOTOR_BLDC = 1  # BLDC-无刷直流电机

MotorList = eMotorList

class eSensorlessList:
    SENSORLESS_NONE = 0  # 禁用
    SENSORLESS_HFISMO = 1  # HFI+SMO

SensorlessList = eSensorlessList

class eEncList:
    ENC_NONE = 0  # 禁用
    ENC_INT = 1  # 内置编码器
    ENC_MT6816 = 3  # MT6816 (SPI)
    ENC_ABI = 4  # ABI编码器
    ENC_SINCOS = 5  # 正交 Sin/Cos 信号
    ENC_MT6835 = 6  # MT6835 (SPI)
    ENC_AS5047 = 7  # AS5047 (SPI)

EncList = eEncList

class eAbiIndex:
    ABI_INDEX_OFF = 0  # 无
    ABI_INDEX_ON = 1  # 有

AbiIndex = eAbiIndex

class ePosPidmode:
    POS_PID_PVC = 0  # PVC三环级联(抗干扰)
    POS_PID_PC = 1  # PC双环(高响应)

PosPidmode = ePosPidmode

class ePosLimitMode:
    POS_LIMIT_DISABLE = 0  # 禁用
    POS_LIMIT_MIN = 1  # 最小位置限制
    POS_LIMIT_MAX = 2  # 最大位置限制
    POS_LIMIT_BOTH = 3  # 双端位置限制

PosLimitMode = ePosLimitMode

class eCanRate:
    CAN_RATE_1000K = 0  # 1Mbps
    CAN_RATE_500K = 1  # 500Kbps

CanRate = eCanRate

class eCanMode:
    CAN_SILENCE = 0  # 静默模式
    CAN_ANSWER = 1  # 响应模式
    CAN_STATUS_REPLY = 2  # 状态反馈模式

CanMode = eCanMode

class eCurrentFeedforward:
    CURRENT_FF_OFF = 0  # 关闭
    CURRENT_FF_L = 1  # 电感解耦
    CURRENT_FF_FLUX = 2  # 电感解耦和反电势

CurrentFeedforward = eCurrentFeedforward

class eMotorState:
    MOTOR_IDLE = 0  # 释放
    MOTOR_STARTING = 1  # 启动中
    MOTOR_OPENLOOP = 2  # 开环模式
    MOTOR_CURRENT_MODE = 3  # 电流模式
    MOTOR_SPEED_MODE = 4  # 速度模式
    MOTOR_POSITION_MODE = 5  # 位置模式
    MOTOR_MIT_MODE = 6  # MIT模式

MotorState = eMotorState

class eFault:
    FAULT_NONE = 0  # NONE
    FAULT_MOTOR_LOCK = 9  # 电机堵转
    FAULT_OVERVOLTAGE = 11  # 过电压
    FAULT_UNDERVOLTAGE = 12  # 低电压
    FAULT_OVERCURRENT = 13  # 过电流
    FAULT_OVERTEMP = 14  # 过温
    FAULT_OVERSPEED = 15  # 超速
    FAULT_POSITION_LIMIT = 16  # 位置超限
    FAULT_BUSCOM_RUN = 17  # 总线通讯异常
    FAULT_OBS_RUN = 18  # 观测器运行异常
    FAULT_CURRENT_SAMPLE = 19  # 电流采样异常
    FAULT_VT_SAMPLE = 20  # 母线电压或温度采样异常
    FAULT_PARAM_STORAGE = 21  # 参数存储异常，请核对后保存并重启

Fault = eFault

eCmdId = CmdId
FbId = FeedBack
CAN_NODE_MASK, CAN_REPLY_BIT, CAN_CODE_SHIFT = 15, 16, 5
CAN_CODES = {
    CmdId.CMD_CORE_NRST: 8,
    CmdId.CMD_SYSTEM_RESET: 12,
    CmdId.CMD_PARAM_READ: 10,
    CmdId.CMD_DATA_ASK: 11,
    CmdId.CMD_CAN_STATUS: 13,
    CmdId.CMD_CTRL_CONFIG: 2,
    CmdId.CMD_OPENLOOP_CTRL: 7,
    CmdId.CMD_CUR_TAU_CTRL: 4,
    CmdId.CMD_PID_VEL_CTRL: 5,
    CmdId.CMD_PID_POS_CTRL: 6,
    CmdId.CMD_MIT_CTRL: 3,
    CmdId.CMD_DISABLE: 1,
    CmdId.CMD_SET_ZERO_POS: 9,
}

class ProtocolField:
    __slots__ = ('id', 'id_name', 'field', 'name', 'unit', 'val_type', 'default', 'options')
    def __init__(self, id, id_name, field, name, unit, val_type, default=0, options=None):
        self.id, self.id_name, self.field = id, id_name, field
        self.name, self.unit, self.val_type = name, unit, val_type
        self.default, self.options = default, options
    def __repr__(self):
        return f'ProtocolField({self.id_name})'

PARAMETERS = {
    1: ProtocolField(1, 'PARAM_MOTOR_TYPE', 'motor_type', '电机类型', '', 'FLD_U8', 0, [('PMSM-永磁同步电机', 0), ('BLDC-无刷直流电机', 1)]),
    2: ProtocolField(2, 'PARAM_MOTOR_POLEPAIRS', 'motor_polepairs', '极对数', '', 'FLD_U8', 7, None),
    3: ProtocolField(3, 'PARAM_MOTOR_KV', 'motor_kv', '电机KV值', 'rpm/V', 'FLD_F32', 550, None),
    4: ProtocolField(4, 'PARAM_MOTOR_RATED_CURRENT', 'motor_rated_current', '额定电流', 'A', 'FLD_F32', 3, None),
    5: ProtocolField(5, 'PARAM_MOTOR_RS', 'motor_rs', '定子电阻(Rs)', 'Ω', 'FLD_F32', 0.5, None),
    6: ProtocolField(6, 'PARAM_MOTOR_LD', 'motor_ld', 'd轴电感(Ld)', 'H', 'FLD_F32', 4e-06, None),
    7: ProtocolField(7, 'PARAM_MOTOR_LQ', 'motor_lq', 'q轴电感(Lq)', 'H', 'FLD_F32', 4e-06, None),
    8: ProtocolField(8, 'PARAM_MOTOR_PSIF', 'motor_psif', '永磁体磁链(λ)', 'Wb', 'FLD_F32', 0.0, None),
    9: ProtocolField(9, 'PARAM_MOTOR_KE', 'motor_ke', '转矩常数(Kt)', 'N·m/A', 'FLD_F32', 0.0, None),
    10: ProtocolField(10, 'PARAM_MOTOR_J', 'motor_j', '转动惯量(J)', 'kg·m²', 'FLD_F32', 0.0, None),
    11: ProtocolField(11, 'PARAM_MOTOR_B', 'motor_b', '粘滞摩擦系数(B)', 'N·m·s/rad', 'FLD_F32', 0.0, None),
    12: ProtocolField(12, 'PARAM_CLBW_COEF', 'clbw_coef', '电流环带宽系数', '0~1', 'FLD_F32', 0.5, None),
    13: ProtocolField(13, 'PARAM_DCLBW', 'dclbw', 'd轴电流环带宽', 'rad/s', 'FLD_F32', 0.0, None),
    14: ProtocolField(14, 'PARAM_DCLKP', 'dclkp', 'd轴电流环Kp', 'V/A', 'FLD_F32', 0.0, None),
    15: ProtocolField(15, 'PARAM_DCLKI', 'dclki', 'd轴电流环Ki', 'V/(A·s)', 'FLD_F32', 0.0, None),
    16: ProtocolField(16, 'PARAM_QCLBW', 'qclbw', 'q轴电流环带宽', 'rad/s', 'FLD_F32', 0.0, None),
    17: ProtocolField(17, 'PARAM_QCLKP', 'qclkp', 'q轴电流环Kp', 'V/A', 'FLD_F32', 0.0, None),
    18: ProtocolField(18, 'PARAM_QCLKI', 'qclki', 'q轴电流环Ki', 'V/(A·s)', 'FLD_F32', 0.0, None),
    19: ProtocolField(19, 'PARAM_CFALPHA', 'cfalpha', '电流滤波系数', '0~1', 'FLD_F32', 0.5, None),
    20: ProtocolField(20, 'PARAM_SENSORLESS', 'sensorless', '无感观测', '', 'FLD_U8', 0, [('禁用', 0), ('HFI+SMO', 1)]),
    21: ProtocolField(21, 'PARAM_ROTOR_ENC', 'rotor_enc', '转子编码器', '', 'FLD_U8', 3, [('禁用', 0), ('内置编码器', 1), ('MT6816 (SPI)', 3), ('ABI编码器', 4), ('正交 Sin/Cos 信号', 5), ('MT6835 (SPI)', 6), ('AS5047 (SPI)', 7)]),
    22: ProtocolField(22, 'PARAM_ABS_POS_ENC', 'abs_pos_enc', '绝对位置编码器', '', 'FLD_U8', 0, [('禁用', 0), ('内置编码器', 1), ('MT6816 (SPI)', 3), ('ABI编码器', 4), ('正交 Sin/Cos 信号', 5), ('MT6835 (SPI)', 6), ('AS5047 (SPI)', 7)]),
    23: ProtocolField(23, 'PARAM_THETA_OFFSET', 'theta_offset', '角度偏移', 'rad', 'FLD_F32', 0.0, None),
    24: ProtocolField(24, 'PARAM_POSITIVE_DIR', 'positive_dir', '方向反转', '', 'FLD_BOOL', False, None),
    25: ProtocolField(25, 'PARAM_HFI_SMO_THRESHOLD', 'hfi_smo_threshold', 'HFI/SMO切换下限', 'rad/s', 'FLD_F32', 20.0, None),
    34: ProtocolField(34, 'PARAM_ABI_COUNT', 'abi_count', 'ABI编码器线数', 'counts/rev', 'FLD_U16', 8192, None),
    35: ProtocolField(35, 'PARAM_ABI_FILTER', 'abi_filter', '滤波系数', '', 'FLD_F32', 0.5, None),
    36: ProtocolField(36, 'PARAM_ABI_INDEX', 'abi_index', 'abi编码器有无 I输入', '', 'FLD_U8', 0, [('无', 0), ('有', 1)]),
    37: ProtocolField(37, 'PARAM_SIN_AMP', 'sin_amp', 'SIN幅值', 'V', 'FLD_F32', 1.0, None),
    38: ProtocolField(38, 'PARAM_COS_AMP', 'cos_amp', 'COS幅值', 'V', 'FLD_F32', 1.0, None),
    39: ProtocolField(39, 'PARAM_SIN_OFFSET', 'sin_offset', 'SIN偏移', 'V', 'FLD_F32', 1.2, None),
    40: ProtocolField(40, 'PARAM_COS_OFFSET', 'cos_offset', 'COS偏移', 'V', 'FLD_F32', 1.2, None),
    41: ProtocolField(41, 'PARAM_SINCOS_FL', 'sincos_fl', '正交信号滤波系数', '0~1', 'FLD_F32', 0.5, None),
    43: ProtocolField(43, 'PARAM_VLKP', 'vlkp', '速度环Kp', '', 'FLD_F32', 0.0, None),
    44: ProtocolField(44, 'PARAM_VLKI', 'vlki', '速度环Ki', '', 'FLD_F32', 0.0, None),
    45: ProtocolField(45, 'PARAM_VELOCITY_LIMIT', 'velocity_limit', '速度限制', 'rad/s', 'FLD_F32', 500, None),
    46: ProtocolField(46, 'PARAM_POS_PIDMODE', 'pos_pidmode', '位置环模式', '', 'FLD_U8', 0, [('PVC三环级联(抗干扰)', 0), ('PC双环(高响应)', 1)]),
    47: ProtocolField(47, 'PARAM_PLKP', 'plkp', '位置环Kp', '1/s', 'FLD_F32', 0.0, None),
    48: ProtocolField(48, 'PARAM_PLKI', 'plki', '位置环Ki', '1/s²', 'FLD_F32', 0.0, None),
    49: ProtocolField(49, 'PARAM_PLKD', 'plkd', '位置环Kd', '', 'FLD_F32', 0.0, None),
    50: ProtocolField(50, 'PARAM_PLALPHA', 'plalpha', '位置环滤波系数', '0~1', 'FLD_F32', 0.5, None),
    51: ProtocolField(51, 'PARAM_POS_LIMIT_MODE', 'pos_limit_mode', '位置限制模式', '', 'FLD_U8', 0, [('禁用', 0), ('最小位置限制', 1), ('最大位置限制', 2), ('双端位置限制', 3)]),
    52: ProtocolField(52, 'PARAM_POS_MIN_LIMIT', 'pos_min_limit', '最小位置', 'rad', 'FLD_F32', -15000, None),
    53: ProtocolField(53, 'PARAM_POS_MAX_LIMIT', 'pos_max_limit', '最大位置', 'rad', 'FLD_F32', 15000, None),
    54: ProtocolField(54, 'PARAM_MIT_KP', 'mit_kp', 'MIT 刚度(Kp)', 'N·m/rad', 'FLD_F32', 0.0, None),
    55: ProtocolField(55, 'PARAM_MIT_KD', 'mit_kd', 'MIT 阻尼(Kd)', 'N·m·s/rad', 'FLD_F32', 0.0, None),
    56: ProtocolField(56, 'PARAM_MIT_KPMAX', 'mit_kpmax', 'MIT 最大刚度', 'N·m/rad', 'FLD_F32', 0.0, None),
    57: ProtocolField(57, 'PARAM_MIT_KDMAX', 'mit_kdmax', 'MIT 最大阻尼', 'N·m·s/rad', 'FLD_F32', 0.0, None),
    58: ProtocolField(58, 'PARAM_MIT_TMAX', 'mit_tmax', 'MIT最大扭矩', 'N·m', 'FLD_F32', 0.0, None),
    59: ProtocolField(59, 'PARAM_FWLKP', 'fwlkp', '弱磁Kp', '', 'FLD_F32', 0.0, None),
    60: ProtocolField(60, 'PARAM_FWLKI', 'fwlki', '弱磁Ki', '', 'FLD_F32', 0.0, None),
    62: ProtocolField(62, 'PARAM_ACCELERATION_LIMIT', 'acceleration_limit', '加速度限制', 'rad/s²', 'FLD_F32', 0.0, None),
    63: ProtocolField(63, 'PARAM_DECELERATION_LIMIT', 'deceleration_limit', '减速度限制', 'rad/s²', 'FLD_F32', 0.0, None),
    66: ProtocolField(66, 'PARAM_UNDERVOLTAGE_THRESHOLD', 'undervoltage_threshold', '欠压阈值', 'V', 'FLD_F32', 12.0, None),
    67: ProtocolField(67, 'PARAM_OVERVOLTAGE_THRESHOLD', 'overvoltage_threshold', '过压阈值', 'V', 'FLD_F32', 25.2, None),
    68: ProtocolField(68, 'PARAM_OVERTEMP_THRESHOLD', 'overtemp_threshold', '过温阈值', '℃', 'FLD_F32', 80, None),
    71: ProtocolField(71, 'PARAM_CAN_RATE', 'can_rate', 'CAN速率', '', 'FLD_U8', 0, [('1Mbps', 0), ('500Kbps', 1)]),
    72: ProtocolField(72, 'PARAM_CAN_ID', 'can_id', 'CAN ID', '', 'FLD_U32', 1, None),
    73: ProtocolField(73, 'PARAM_CAN_MODE', 'can_mode', 'CAN模式', '', 'FLD_U8', 0, [('静默模式', 0), ('响应模式', 1), ('状态反馈模式', 2)]),
    74: ProtocolField(74, 'PARAM_FW_DUTY_THRESHOLD', 'fw_duty_threshold', '弱磁触发阈值', '0~1', 'FLD_F32', 0.95, None),
    75: ProtocolField(75, 'PARAM_FW_CURRENT_RATIO', 'fw_current_ratio', '弱磁电流上限比例', '0~1', 'FLD_F32', 1.0, None),
    76: ProtocolField(76, 'PARAM_CURRENT_FEEDFORWARD', 'current_feedforward', '电流环前馈', '', 'FLD_U8', 0, [('关闭', 0), ('电感解耦', 1), ('电感解耦和反电势', 2)]),
    80: ProtocolField(80, 'PARAM_FW_ENABLE', 'fw_enable', '启用弱磁', '', 'FLD_BOOL', False, None),
    77: ProtocolField(77, 'PARAM_MOTOR_MAX_CURRENT', 'motor_max_current', '电机最大电流', 'A', 'FLD_F32', 3.3, None),
    78: ProtocolField(78, 'PARAM_SINCOS_CROSS', 'sincos_cross', '正交校正系数', '', 'FLD_F32', 2.0, None),
    79: ProtocolField(79, 'PARAM_SINCOS_RATIO', 'sincos_ratio', '正交信号换相倍率', '', 'FLD_U8', 1, None),
    81: ProtocolField(81, 'PARAM_MOTOR_RU', 'motor_ru', 'U相等效电阻(Ru)', 'Ω', 'FLD_F32', 0.0, None),
    82: ProtocolField(82, 'PARAM_MOTOR_RV', 'motor_rv', 'V相等效电阻(Rv)', 'Ω', 'FLD_F32', 0.0, None),
    83: ProtocolField(83, 'PARAM_MOTOR_RW', 'motor_rw', 'W相等效电阻(Rw)', 'Ω', 'FLD_F32', 0.0, None),
    84: ProtocolField(84, 'PARAM_PHASE_R_ENABLE', 'phase_r_enable', '三相电阻补偿', '', 'FLD_BOOL', False, None),
    85: ProtocolField(85, 'PARAM_BOOST_RATIO', 'boost_ratio', '增磁电流比例 (0～0.1)', '', 'FLD_F32', 0.1, None),
    86: ProtocolField(86, 'PARAM_BOOST_FULL_SPEED', 'boost_full_speed', '全增磁速度', 'rad/s', 'FLD_F32', 10.0, None),
    87: ProtocolField(87, 'PARAM_BOOST_EXIT_SPEED', 'boost_exit_speed', '增磁退出速度', 'rad/s', 'FLD_F32', 30.0, None),
    88: ProtocolField(88, 'PARAM_BOOST_ENABLE', 'boost_enable', '启动与低速增磁', '', 'FLD_BOOL', False, None),
    89: ProtocolField(89, 'PARAM_VSCHED_START', 'vsched_start', 'Kp调度起始速度', 'rad/s', 'FLD_F32', 5.0, None),
    90: ProtocolField(90, 'PARAM_VSCHED_END', 'vsched_end', 'Kp调度结束速度', 'rad/s', 'FLD_F32', 10.0, None),
    91: ProtocolField(91, 'PARAM_VSCHED_RATIO', 'vsched_ratio', '高速Kp比例（大于0且不超过1）', '', 'FLD_F32', 0.6666667, None),
    92: ProtocolField(92, 'PARAM_VSCHED_ENABLE', 'vsched_enable', '速度环Kp调度', '', 'FLD_BOOL', False, None),
    93: ProtocolField(93, 'PARAM_RIPPLE_ORDER1', 'ripple_order1', '补偿1阶次', '', 'FLD_U8', 0, None),
    94: ProtocolField(94, 'PARAM_RIPPLE_COS1', 'ripple_cos1', '补偿1余弦', 'mA', 'FLD_I16', 0, None),
    95: ProtocolField(95, 'PARAM_RIPPLE_SIN1', 'ripple_sin1', '补偿1正弦', 'mA', 'FLD_I16', 0, None),
    96: ProtocolField(96, 'PARAM_RIPPLE_ORDER2', 'ripple_order2', '补偿2阶次', '', 'FLD_U8', 0, None),
    97: ProtocolField(97, 'PARAM_RIPPLE_COS2', 'ripple_cos2', '补偿2余弦', 'mA', 'FLD_I16', 0, None),
    98: ProtocolField(98, 'PARAM_RIPPLE_SIN2', 'ripple_sin2', '补偿2正弦', 'mA', 'FLD_I16', 0, None),
    99: ProtocolField(99, 'PARAM_RIPPLE_ENABLE', 'ripple_enable', '低速波动补偿', '', 'FLD_BOOL', False, None),
    100: ProtocolField(100, 'PARAM_SL_HFI_VOLT', 'sl_hfi_volt', 'HFI注入电压', 'V', 'FLD_F32', 0.8, None),
    101: ProtocolField(101, 'PARAM_SL_POL_VOLT', 'sl_pol_volt', '极性脉冲电压', 'V', 'FLD_F32', 1.1, None),
    102: ProtocolField(102, 'PARAM_SL_BLEND_RATIO', 'sl_blend_ratio', '过渡带上限倍率', '', 'FLD_F32', 1.75, None),
    103: ProtocolField(103, 'PARAM_SL_HFI_BW', 'sl_hfi_bw', 'HFI跟踪增益倍率', '', 'FLD_F32', 1.0, None),
    104: ProtocolField(104, 'PARAM_SL_SMO_GAIN', 'sl_smo_gain', 'SMO滑模增益倍率', '', 'FLD_F32', 1.0, None),
}
PARAM_BY_NAME = {field.id_name: field for field in PARAMETERS.values()}

OBSDATA = {
    1: ProtocolField(1, 'DATA_CURRENT_U', 'current_u', 'U相电流', 'A', 'FLD_F32', 0.0, None),
    2: ProtocolField(2, 'DATA_CURRENT_V', 'current_v', 'V相电流', 'A', 'FLD_F32', 0.0, None),
    3: ProtocolField(3, 'DATA_CURRENT_W', 'current_w', 'W相电流', 'A', 'FLD_F32', 0.0, None),
    4: ProtocolField(4, 'DATA_CURRENT_D', 'current_d', 'D轴电流', 'A', 'FLD_F32', 0.0, None),
    5: ProtocolField(5, 'DATA_CURRENT_Q', 'current_q', 'Q轴电流', 'A', 'FLD_F32', 0.0, None),
    6: ProtocolField(6, 'DATA_CURRENT_D_REF', 'current_d_ref', 'D轴电流参考', 'A', 'FLD_F32', 0.0, None),
    7: ProtocolField(7, 'DATA_CURRENT_Q_REF', 'current_q_ref', 'Q轴电流参考', 'A', 'FLD_F32', 0.0, None),
    8: ProtocolField(8, 'DATA_CURRENT_REF', 'current_ref', '设定电流', 'A', 'FLD_F32', 0.0, None),
    9: ProtocolField(9, 'DATA_CURRENT', 'current_fb', '当前电流', 'A', 'FLD_F32', 0.0, None),
    10: ProtocolField(10, 'DATA_DUTY', 'duty', '输出占空比', 'A', 'FLD_F32', 0.0, None),
    11: ProtocolField(11, 'DATA_VELOCITY', 'velocity', '速度', 'rad/s', 'FLD_F32', 0.0, None),
    12: ProtocolField(12, 'DATA_VELOCITY_REF', 'velocity_ref', '速度参考', 'rad/s', 'FLD_F32', 0.0, None),
    13: ProtocolField(13, 'DATA_THETA_ELEC', 'theta_elec', '电角度', 'rad', 'FLD_F32', 0.0, None),
    14: ProtocolField(14, 'DATA_THETA_MECH', 'theta_mech', '机械角度', 'rad', 'FLD_F32', 0.0, None),
    15: ProtocolField(15, 'DATA_POSITION', 'position', '位置', 'rad', 'FLD_F32', 0.0, None),
    16: ProtocolField(16, 'DATA_POSITION_REF', 'position_ref', '位置参考', 'rad', 'FLD_F32', 0.0, None),
    17: ProtocolField(17, 'DATA_MOTOR_STATE', 'motor_state', '电机状态', '', 'FLD_U8', 0, [('释放', 0), ('启动中', 1), ('开环模式', 2), ('电流模式', 3), ('速度模式', 4), ('位置模式', 5), ('MIT模式', 6)]),
    18: ProtocolField(18, 'DATA_FAULT', 'fault', '故障', '', 'FLD_U8', 0, [('NONE', 0), ('电机堵转', 9), ('过电压', 11), ('低电压', 12), ('过电流', 13), ('过温', 14), ('超速', 15), ('位置超限', 16), ('总线通讯异常', 17), ('观测器运行异常', 18), ('电流采样异常', 19), ('母线电压或温度采样异常', 20), ('参数存储异常，请核对后保存并重启', 21)]),
    19: ProtocolField(19, 'DATA_VBUS', 'vbus', '母线电压', 'V', 'FLD_F32', 0.0, None),
    20: ProtocolField(20, 'DATA_DRIVER_TEMP', 'driver_temp', '驱动温度', '°C', 'FLD_F32', 0.0, None),
    21: ProtocolField(21, 'DATA_THETA_ELEC_REF', 'theta_elec_ref', '开环指令电角度', 'rad', 'FLD_F32', 0.0, None),
    22: ProtocolField(22, 'DATA_CTRL_MAX_US', 'ctrl_max_us', '控制耗时峰值', 'μs', 'FLD_F32', 0.0, None),
    23: ProtocolField(23, 'DATA_PEAK_MAX_US', 'peak_max_us', '顶点至控制完成', 'μs', 'FLD_F32', 0.0, None),
    24: ProtocolField(24, 'DATA_VALLEY_MAX_US', 'valley_max_us', '谷点至选相完成', 'μs', 'FLD_F32', 0.0, None),
    25: ProtocolField(25, 'DATA_VOLTAGE_D', 'voltage_d', 'D轴电压', 'V', 'FLD_F32', 0.0, None),
    26: ProtocolField(26, 'DATA_VOLTAGE_Q', 'voltage_q', 'Q轴电压', 'V', 'FLD_F32', 0.0, None),
    27: ProtocolField(27, 'DATA_VOLTAGE_USE', 'voltage_use', '电压利用率', '%', 'FLD_F32', 0.0, None),
    28: ProtocolField(28, 'DATA_CURRENT_SATURATED', 'current_saturated', '电流环饱和', '', 'FLD_F32', 0.0, None),
    29: ProtocolField(29, 'DATA_ADC1_RAW', 'adc1_raw', 'ADC1原始值', '', 'FLD_F32', 0.0, None),
    30: ProtocolField(30, 'DATA_ADC2_RAW', 'adc2_raw', 'ADC2原始值', '', 'FLD_F32', 0.0, None),
    31: ProtocolField(31, 'DATA_ZERO_W1', 'zero_w1', 'W相 ADC1 零点', '', 'FLD_F32', 0.0, None),
    32: ProtocolField(32, 'DATA_ZERO_V1', 'zero_v1', 'V相 ADC1 零点', '', 'FLD_F32', 0.0, None),
    33: ProtocolField(33, 'DATA_ZERO_U2', 'zero_u2', 'U相 ADC2 零点', '', 'FLD_F32', 0.0, None),
    34: ProtocolField(34, 'DATA_ZERO_V2', 'zero_v2', 'V相 ADC2 零点', '', 'FLD_F32', 0.0, None),
    35: ProtocolField(35, 'DATA_SAMPLE_PAIR', 'sample_pair', '采样相组', '', 'FLD_F32', 0.0, None),
    36: ProtocolField(36, 'DATA_SAMPLE_ERRORS', 'sample_errors', '采样异常计数', '', 'FLD_F32', 0.0, None),
    37: ProtocolField(37, 'DATA_ZERO_NOISE', 'zero_noise', '零点噪声峰峰值', '', 'FLD_F32', 0.0, None),
    38: ProtocolField(38, 'DATA_LIMIT_FLAGS', 'limit_flags', '限幅状态', '', 'FLD_F32', 0.0, None),
    39: ProtocolField(39, 'DATA_ENC_RAW_ANGLE', 'enc_raw_angle', '编码器原始角', 'rad', 'FLD_F32', 0.0, None),
    40: ProtocolField(40, 'DATA_ENC_PLL_ANGLE', 'enc_pll_angle', 'PLL机械角', 'rad', 'FLD_F32', 0.0, None),
    41: ProtocolField(41, 'DATA_ENC_ERROR', 'enc_error', 'PLL角度残差', 'rad', 'FLD_F32', 0.0, None),
    42: ProtocolField(42, 'DATA_ENC_INTERVAL_US', 'enc_interval_us', '编码器采样间隔', 'us', 'FLD_F32', 0.0, None),
    43: ProtocolField(43, 'DATA_ENC_ERRORS', 'enc_errors', '编码器通信错误计数', '', 'FLD_F32', 0.0, None),
    44: ProtocolField(44, 'DATA_ENC_AGE_US', 'enc_age_us', '编码器样本年龄', 'us', 'FLD_F32', 0.0, None),
    45: ProtocolField(45, 'DATA_SLOT_MOTION_US', 'slot_motion_us', '运动规划时隙最大耗时', 'us', 'FLD_F32', 0.0, None),
    46: ProtocolField(46, 'DATA_SLOT_MEASURE_US', 'slot_measure_us', '测量时隙最大耗时', 'us', 'FLD_F32', 0.0, None),
    47: ProtocolField(47, 'DATA_SLOT_CONFIG_US', 'slot_config_us', '配置时隙最大耗时', 'us', 'FLD_F32', 0.0, None),
    48: ProtocolField(48, 'DATA_SLOT_POSITION_US', 'slot_position_us', '位置时隙最大耗时', 'us', 'FLD_F32', 0.0, None),
    49: ProtocolField(49, 'DATA_SLOT_VELOCITY_US', 'slot_velocity_us', '速度时隙最大耗时', 'us', 'FLD_F32', 0.0, None),
    50: ProtocolField(50, 'DATA_SLOT_FAST_US', 'slot_fast_us', '纯快环时隙最大耗时', 'us', 'FLD_F32', 0.0, None),
    51: ProtocolField(51, 'DATA_CAN_BUS_OFF', 'can_bus_off', 'CAN Bus-Off 次数', '', 'FLD_F32', 0.0, None),
    52: ProtocolField(52, 'DATA_CAN_TX_DROP', 'can_tx_drop', 'CAN 发送入队失败次数', '', 'FLD_F32', 0.0, None),
    53: ProtocolField(53, 'DATA_CAN_TX_CANCEL', 'can_tx_cancel', 'CAN 发送取消请求次数', '', 'FLD_F32', 0.0, None),
    54: ProtocolField(54, 'DATA_CAN_RX_LOST', 'can_rx_lost', 'CAN 硬件接收溢出事件', '', 'FLD_F32', 0.0, None),
    55: ProtocolField(55, 'DATA_CAN_RX_FULL', 'can_rx_full', 'CAN 软件队列满丢帧数', '', 'FLD_F32', 0.0, None),
    56: ProtocolField(56, 'DATA_CAN_TIMEOUT', 'can_timeout', 'CAN 控制超时释放次数', '', 'FLD_F32', 0.0, None),
    57: ProtocolField(57, 'DATA_SIN_RAW', 'sin_raw', 'SIN 原码 (PA6)', '码', 'FLD_F32', 0.0, None),
    58: ProtocolField(58, 'DATA_COS_RAW', 'cos_raw', 'COS 原码 (PA7)', '码', 'FLD_F32', 0.0, None),
    59: ProtocolField(59, 'DATA_SIN_NORM', 'sin_norm', 'SIN 校正值', '', 'FLD_F32', 0.0, None),
    60: ProtocolField(60, 'DATA_COS_NORM', 'cos_norm', 'COS 校正值', '', 'FLD_F32', 0.0, None),
    61: ProtocolField(61, 'DATA_SINCOS_ANGLE', 'sincos_angle', 'SinCos 信号角', 'rad', 'FLD_F32', 0.0, None),
    62: ProtocolField(62, 'DATA_DUTY_U', 'duty_u', 'U相输出占空比', '%', 'FLD_F32', 0.0, None),
    63: ProtocolField(63, 'DATA_DUTY_V', 'duty_v', 'V相输出占空比', '%', 'FLD_F32', 0.0, None),
    64: ProtocolField(64, 'DATA_DUTY_W', 'duty_w', 'W相输出占空比', '%', 'FLD_F32', 0.0, None),
    65: ProtocolField(65, 'DATA_SL_THETA_HFI', 'sl_theta_hfi', '无感 HFI 电角度', 'rad', 'FLD_F32', 0.0, None),
    66: ProtocolField(66, 'DATA_SL_THETA_SMO', 'sl_theta_smo', '无感 SMO 电角度', 'rad', 'FLD_F32', 0.0, None),
    67: ProtocolField(67, 'DATA_SL_OMEGA', 'sl_omega', '无感估计速度', 'rad/s', 'FLD_F32', 0.0, None),
    68: ProtocolField(68, 'DATA_SL_ALPHA', 'sl_alpha', '无感融合权重', '0~1', 'FLD_F32', 0.0, None),
    69: ProtocolField(69, 'DATA_SL_STAGE', 'sl_stage', '无感运行阶段', '', 'FLD_F32', 0.0, None),
    70: ProtocolField(70, 'DATA_SL_FAULT', 'sl_fault', '无感自诊断码', '', 'FLD_F32', 0.0, None),
    71: ProtocolField(71, 'DATA_SL_POL_DELTA', 'sl_pol_delta', '无感极性响应差', 'A', 'FLD_F32', 0.0, None),
}
OBS_BY_NAME = {field.id_name: field for field in OBSDATA.values()}

COMMANDS = {name: {'id': value, 'comment': getattr(CmdId, name).__doc__ or ''} for name, value in vars(CmdId).items() if name.startswith('CMD_')}
FEEDBACKS = {name: {'id': value, 'comment': '反馈'} for name, value in vars(FbId).items() if name.startswith('FB_')}
FRAME = {name: {'id': value, 'comment': ''} for name, value in vars(UartFrame).items() if name.startswith('UART_')}
CMD_TARGETS = {}
MAX_PAYLOAD = 128
SCHEMA_VERSION = 1
