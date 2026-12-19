/* 此文件由 protocol/gen_protocol.py 自动生成，请勿手动修改 */
#ifndef PROTO_CMD_LIST_H
#define PROTO_CMD_LIST_H

typedef enum
{
    CMD_CONNECT = 0xF0, /* 设置连接状态并返回应用版本和支持的硬件版本范围 */
    CMD_HEARTBEAT = 0xFB, /* 心跳状态与示波独立；空请求返回基础字段，单字节 0x01 请求追加三个 f32（电流 A、占空比 0~1、额定电流 A）；0x02 再追加限幅位图 u8（电流 1、速度 2、位置 4） */
    CMD_CORE_NRST = 0xFD, /* 清除错误，保持电机释放 */
    CMD_SYSTEM_RESET = 0xFC, /* 系统复位 */
    CMD_RL_TUNNING = 0xE1, /* RL校准 */
    CMD_PSIF_TUNNING = 0xE2, /* Psif校准 */
    CMD_MECH_TUNNING = 0xE3, /* 机械参数校准 */
    CMD_OBS_TUNNING = 0xE4, /* 观测器校准 */
    CMD_PID_TUNNING = 0xE5, /* PID参数校准 */
    CMD_MIT_TUNNING = 0xE6, /* MIT参数校准 */
    CMD_RL_DIAGNOSTIC = 0xE7, /* RL 频域诊断，只返回结果，不应用参数 */
    CMD_SPEED_RIPPLE = 0xE8, /* USB 速度补偿 RAM，0 查询 1 装载并关闭 2 开启 3 关闭，未用槽全部填零 */
    CMD_PARAM_RELOAD = 0xC4, /* 参数重置；特殊 ID 见 parameter.yaml */
    CMD_PARAM_WRITE = 0xC5, /* 参数写入；特殊 ID 见 parameter.yaml，特殊 ID 不携带 value */
    CMD_PARAM_READ = 0xC6, /* 参数读取 */
    CMD_PARAM_SAVE = 0xC7, /* 参数保存 */
    CMD_DATA_ASK = 0xC8, /* 观测数据查询；回复解码需要请求的 id 上下文 */
    CMD_CAN_STATUS = 0xCC, /* CAN 单帧状态，只读。各有符号字段最小编码表示无效 */
    CMD_DATA_STREAM_SET = 0xC9, /* 示波数据流订阅，XDr-S 最多 3 路，ids 后追加 0xA1 请求带序号和时间的上报，USB 可追加 0xA2 请求每包两个独立采样点 */
    CMD_CTRL_CONFIG = 0xB0, /* 控制模式配置；首字节取自 obsdata 的 eMotorState，普通分支共 2 字节，MIT 分支共 8 字节 */
    CMD_OPENLOOP_CTRL = 0xB1, /* 开环控制；角度/速度模式由 CMD_CTRL_CONFIG 配置 */
    CMD_CUR_TAU_CTRL = 0xB3, /* 电流/力矩控制；电流/力矩模式由 CMD_CTRL_CONFIG 配置 */
    CMD_PID_VEL_CTRL = 0xB4, /* 速度PID控制 */
    CMD_PID_POS_CTRL = 0xB5, /* 位置PID控制 */
    CMD_MIT_CTRL = 0xB6, /* MIT控制；配置正指数 6/8，线上为 -6/-8 */
    CMD_DISABLE = 0xBB, /* 释放电机 */
    CMD_SET_ZERO_POS = 0xBD, /* 设置零点 */
    CMD_SET_LIMIT_POS = 0xBE, /* 以当前位置设置极限位置 */
    CMD_ASK_DEVICE_MESSAGE = 0xA8, /* 查询设备信息 */
    CMD_DATA_STREAM = 0xCA, /* 示波数据流主动上报；0xA1 扩展订阅在 values 后追加小端 u32 序号及 u32 发送调度毫秒计数；USB 0xA2 串联两条完整 0xA1 记录，标称间隔 500 µs，每点独立计序 */
    CMD_FAULT_LOG = 0xCB, /* 首次故障锁存时上报现场文本 */
} eCmdId;

typedef enum
{
    UART_PACKET_HEAD = 0x81, /* 包头 */
    UART_PACKET_TAIL = 0x8E, /* 包尾 */
} eUartFrame;

typedef enum
{
    FB_EXECUTE = 0x91, /* 执行成功 */
    FB_FAILURE = 0x9E, /* 执行失败 */
} eFeedBack;

typedef enum
{
    CAL_OK = 0x00, /* 成功 */
    CAL_INVALID_REQUEST = 0x01, /* 请求参数无效 */
    CAL_BUSY = 0x02, /* 电机或校准正忙 */
    CAL_NOT_READY = 0x03, /* 校准启动条件未满足 */
    CAL_UNSUPPORTED = 0x04, /* 校准尚未实现 */
    CAL_ABORTED = 0x05, /* 校准已取消 */
    CAL_LINK_TIMEOUT = 0x06, /* 校准连接超时 */
    CAL_TIMEOUT = 0x07, /* 校准算法超时 */
    CAL_INVALID_DATA = 0x08, /* 校准数据或辨识结果无效 */
    CAL_NOISE = 0x09, /* 校准数据噪声过大 */
    CAL_IMBALANCE = 0x0A, /* 相电阻不平衡 */
    CAL_UNDERVOLTAGE = 0x0B, /* 校准时母线低电压 */
    CAL_OVERVOLTAGE = 0x0C, /* 校准时母线过电压 */
    CAL_OVERCURRENT = 0x0D, /* 校准时过电流 */
    CAL_PROTECTION = 0x0E, /* 校准被运行保护中止 */
    CAL_APPLY_FAILED = 0x0F, /* 校准结果应用失败 */
    CAL_OVERTEMP = 0x10, /* 校准时过温 */
    CAL_RS_CROSS_CURRENT = 0x11, /* R 扫幅横向电流超限 */
    CAL_RS_FIT_RESIDUAL = 0x12, /* R 拟合残差过大 */
    CAL_LS_WEAK_SIGNAL = 0x13, /* L 注入响应过小 */
    CAL_SAMPLE_SYNC = 0x14, /* 校准 ADC 与 PWM 对拍失败 */
    CAL_ENCODER_SIGNAL = 0x15, /* SPI 编码器数据失效 */
    CAL_ENCODER_FIT = 0x16, /* 编码器方向或零偏拟合失败 */
    CAL_ENCODER_POLE_PAIRS = 0x17, /* 编码器扫描极对数不匹配 */
} eCalibrationResult;

#endif
