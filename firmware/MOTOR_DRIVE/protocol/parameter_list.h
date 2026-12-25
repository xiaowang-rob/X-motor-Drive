/* 此文件由 protocol/gen_protocol.py 自动生成，请勿手动修改 */
#ifndef PROTO_PARAM_LIST_H
#define PROTO_PARAM_LIST_H

#include "fieldvaluetype.h"

typedef enum
{
    PARAM_MOTOR_TYPE = 0x01, /* 电机类型 */
    PARAM_MOTOR_POLEPAIRS = 0x02, /* 极对数 */
    PARAM_MOTOR_KV = 0x03, /* 电机KV值 */
    PARAM_MOTOR_RATED_CURRENT = 0x04, /* 额定电流 */
    PARAM_MOTOR_RS = 0x05, /* 定子电阻(Rs) */
    PARAM_MOTOR_LD = 0x06, /* d轴电感(Ld) */
    PARAM_MOTOR_LQ = 0x07, /* q轴电感(Lq) */
    PARAM_MOTOR_PSIF = 0x08, /* 永磁体磁链(λ) */
    PARAM_MOTOR_KE = 0x09, /* 转矩常数(Kt) */
    PARAM_MOTOR_J = 0x0A, /* 转动惯量(J) */
    PARAM_MOTOR_B = 0x0B, /* 粘滞摩擦系数(B) */
    PARAM_CLBW_COEF = 0x0C, /* 电流环带宽系数 */
    PARAM_DCLBW = 0x0D, /* d轴电流环带宽 */
    PARAM_DCLKP = 0x0E, /* d轴电流环Kp */
    PARAM_DCLKI = 0x0F, /* d轴电流环Ki */
    PARAM_QCLBW = 0x10, /* q轴电流环带宽 */
    PARAM_QCLKP = 0x11, /* q轴电流环Kp */
    PARAM_QCLKI = 0x12, /* q轴电流环Ki */
    PARAM_CFALPHA = 0x13, /* 电流滤波系数 */
    PARAM_SENSORLESS = 0x14, /* 无感观测 */
    PARAM_ROTOR_ENC = 0x15, /* 转子编码器 */
    PARAM_ABS_POS_ENC = 0x16, /* 绝对位置编码器 */
    PARAM_THETA_OFFSET = 0x17, /* 角度偏移 */
    PARAM_POSITIVE_DIR = 0x18, /* 方向反转 */
    PARAM_HFI_SMO_THRESHOLD = 0x19, /* HFI/SMO切换下限 */
    PARAM_ABI_COUNT = 0x22, /* ABI编码器线数 */
    PARAM_ABI_FILTER = 0x23, /* 滤波系数 */
    PARAM_ABI_INDEX = 0x24, /* abi编码器有无 I输入 */
    PARAM_SIN_AMP = 0x25, /* SIN幅值 */
    PARAM_COS_AMP = 0x26, /* COS幅值 */
    PARAM_SIN_OFFSET = 0x27, /* SIN偏移 */
    PARAM_COS_OFFSET = 0x28, /* COS偏移 */
    PARAM_SINCOS_FL = 0x29, /* 正交信号滤波系数 */
    PARAM_VLKP = 0x2B, /* 速度环Kp */
    PARAM_VLKI = 0x2C, /* 速度环Ki */
    PARAM_VELOCITY_LIMIT = 0x2D, /* 速度限制 */
    PARAM_POS_PIDMODE = 0x2E, /* 位置环模式 */
    PARAM_PLKP = 0x2F, /* 位置环Kp */
    PARAM_PLKI = 0x30, /* 位置环Ki */
    PARAM_PLKD = 0x31, /* 位置环Kd */
    PARAM_PLALPHA = 0x32, /* 位置环滤波系数 */
    PARAM_POS_LIMIT_MODE = 0x33, /* 位置限制模式 */
    PARAM_POS_MIN_LIMIT = 0x34, /* 最小位置 */
    PARAM_POS_MAX_LIMIT = 0x35, /* 最大位置 */
    PARAM_MIT_KP = 0x36, /* MIT 刚度(Kp) */
    PARAM_MIT_KD = 0x37, /* MIT 阻尼(Kd) */
    PARAM_MIT_KPMAX = 0x38, /* MIT 最大刚度 */
    PARAM_MIT_KDMAX = 0x39, /* MIT 最大阻尼 */
    PARAM_MIT_TMAX = 0x3A, /* MIT最大扭矩 */
    PARAM_FWLKP = 0x3B, /* 弱磁Kp */
    PARAM_FWLKI = 0x3C, /* 弱磁Ki */
    PARAM_ACCELERATION_LIMIT = 0x3E, /* 加速度限制 */
    PARAM_DECELERATION_LIMIT = 0x3F, /* 减速度限制 */
    PARAM_UNDERVOLTAGE_THRESHOLD = 0x42, /* 欠压阈值 */
    PARAM_OVERVOLTAGE_THRESHOLD = 0x43, /* 过压阈值 */
    PARAM_OVERTEMP_THRESHOLD = 0x44, /* 过温阈值 */
    PARAM_CAN_RATE = 0x47, /* CAN速率 */
    PARAM_CAN_ID = 0x48, /* CAN ID */
    PARAM_CAN_MODE = 0x49, /* CAN模式 */
    PARAM_FW_DUTY_THRESHOLD = 0x4A, /* 弱磁触发阈值 */
    PARAM_FW_CURRENT_RATIO = 0x4B, /* 弱磁电流上限比例 */
    PARAM_CURRENT_FEEDFORWARD = 0x4C, /* 电流环前馈 */
    PARAM_FW_ENABLE = 0x50, /* 启用弱磁 */
    PARAM_MOTOR_MAX_CURRENT = 0x4D, /* 电机最大电流 */
    PARAM_SINCOS_CROSS = 0x4E, /* 正交校正系数 */
    PARAM_SINCOS_RATIO = 0x4F, /* 正交信号换相倍率 */
    PARAM_MOTOR_RU = 0x51, /* U相等效电阻(Ru) */
    PARAM_MOTOR_RV = 0x52, /* V相等效电阻(Rv) */
    PARAM_MOTOR_RW = 0x53, /* W相等效电阻(Rw) */
    PARAM_PHASE_R_ENABLE = 0x54, /* 三相电阻补偿 */
    PARAM_BOOST_RATIO = 0x55, /* 增磁电流比例 (0～0.1) */
    PARAM_BOOST_FULL_SPEED = 0x56, /* 全增磁速度 */
    PARAM_BOOST_EXIT_SPEED = 0x57, /* 增磁退出速度 */
    PARAM_BOOST_ENABLE = 0x58, /* 启动与低速增磁 */
    PARAM_VSCHED_START = 0x59, /* Kp调度起始速度 */
    PARAM_VSCHED_END = 0x5A, /* Kp调度结束速度 */
    PARAM_VSCHED_RATIO = 0x5B, /* 高速Kp比例（大于0且不超过1） */
    PARAM_VSCHED_ENABLE = 0x5C, /* 速度环Kp调度 */
    PARAM_RIPPLE_ORDER1 = 0x5D, /* 补偿1阶次 */
    PARAM_RIPPLE_COS1 = 0x5E, /* 补偿1余弦 */
    PARAM_RIPPLE_SIN1 = 0x5F, /* 补偿1正弦 */
    PARAM_RIPPLE_ORDER2 = 0x60, /* 补偿2阶次 */
    PARAM_RIPPLE_COS2 = 0x61, /* 补偿2余弦 */
    PARAM_RIPPLE_SIN2 = 0x62, /* 补偿2正弦 */
    PARAM_RIPPLE_ENABLE = 0x63, /* 低速波动补偿 */
    PARAM_SL_HFI_VOLT = 0x64, /* HFI注入电压 */
    PARAM_SL_POL_VOLT = 0x65, /* 极性脉冲电压 */
    PARAM_SL_BLEND_RATIO = 0x66, /* 过渡带上限倍率 */
    PARAM_SL_HFI_BW = 0x67, /* HFI跟踪增益倍率 */
    PARAM_SL_SMO_GAIN = 0x68, /* SMO滑模增益倍率 */
    PARAM_ALL = 0xFF, /* 全部参数；写入时仅发送此 ID 表示应用全部已写入参数，重置时表示全部重置，不携带 value */
} eParameter;

typedef enum
{
    MOTOR_PMSM = 0, /* PMSM-永磁同步电机 */
    MOTOR_BLDC = 1, /* BLDC-无刷直流电机 */
} eMotorList;

typedef enum
{
    SENSORLESS_NONE = 0, /* 禁用 */
    SENSORLESS_HFISMO = 1, /* HFI+SMO */
} eSensorlessList;

typedef enum
{
    ENC_NONE = 0, /* 禁用 */
    ENC_INT = 1, /* 内置编码器 */
    ENC_MT6816 = 3, /* MT6816 (SPI) */
    ENC_ABI = 4, /* ABI编码器 */
    ENC_SINCOS = 5, /* 正交 Sin/Cos 信号 */
    ENC_MT6835 = 6, /* MT6835 (SPI) */
    ENC_AS5047 = 7, /* AS5047 (SPI) */
} eEncList;

typedef enum
{
    ABI_INDEX_OFF = 0, /* 无 */
    ABI_INDEX_ON = 1, /* 有 */
} eAbiIndex;

typedef enum
{
    POS_PID_PVC = 0, /* PVC三环级联(抗干扰) */
    POS_PID_PC = 1, /* PC双环(高响应) */
} ePosPidmode;

typedef enum
{
    POS_LIMIT_DISABLE = 0, /* 禁用 */
    POS_LIMIT_MIN = 1, /* 最小位置限制 */
    POS_LIMIT_MAX = 2, /* 最大位置限制 */
    POS_LIMIT_BOTH = 3, /* 双端位置限制 */
} ePosLimitMode;

typedef enum
{
    CAN_RATE_1000K = 0, /* 1Mbps */
    CAN_RATE_500K = 1, /* 500Kbps */
} eCanRate;

typedef enum
{
    CAN_SILENCE = 0, /* 静默模式 */
    CAN_ANSWER = 1, /* 响应模式 */
    CAN_STATUS_REPLY = 2, /* 状态反馈模式 */
} eCanMode;

typedef enum
{
    CURRENT_FF_OFF = 0, /* 关闭 */
    CURRENT_FF_L = 1, /* 电感解耦 */
    CURRENT_FF_FLUX = 2, /* 电感解耦和反电势 */
} eCurrentFeedforward;

typedef struct
{
    uint8_t motor_type;
    uint8_t motor_polepairs;
    float motor_kv;
    float motor_rated_current;
    float motor_rs;
    float motor_ld;
    float motor_lq;
    float motor_psif;
    float motor_ke;
    float motor_j;
    float motor_b;
    float clbw_coef;
    float dclbw;
    float dclkp;
    float dclki;
    float qclbw;
    float qclkp;
    float qclki;
    float cfalpha;
    uint8_t sensorless;
    uint8_t rotor_enc;
    uint8_t abs_pos_enc;
    float theta_offset;
    bool positive_dir;
    float hfi_smo_threshold;
    uint16_t abi_count;
    float abi_filter;
    uint8_t abi_index;
    float sin_amp;
    float cos_amp;
    float sin_offset;
    float cos_offset;
    float sincos_fl;
    float vlkp;
    float vlki;
    float velocity_limit;
    uint8_t pos_pidmode;
    float plkp;
    float plki;
    float plkd;
    float plalpha;
    uint8_t pos_limit_mode;
    float pos_min_limit;
    float pos_max_limit;
    float mit_kp;
    float mit_kd;
    float mit_kpmax;
    float mit_kdmax;
    float mit_tmax;
    float fwlkp;
    float fwlki;
    float acceleration_limit;
    float deceleration_limit;
    float undervoltage_threshold;
    float overvoltage_threshold;
    float overtemp_threshold;
    uint8_t can_rate;
    uint32_t can_id;
    uint8_t can_mode;
    float fw_duty_threshold;
    float fw_current_ratio;
    uint8_t current_feedforward;
    bool fw_enable;
    float motor_max_current;
    float sincos_cross;
    uint8_t sincos_ratio;
    float motor_ru;
    float motor_rv;
    float motor_rw;
    bool phase_r_enable;
    float boost_ratio;
    float boost_full_speed;
    float boost_exit_speed;
    bool boost_enable;
    float vsched_start;
    float vsched_end;
    float vsched_ratio;
    bool vsched_enable;
    uint8_t ripple_order1;
    int16_t ripple_cos1;
    int16_t ripple_sin1;
    uint8_t ripple_order2;
    int16_t ripple_cos2;
    int16_t ripple_sin2;
    bool ripple_enable;
    float sl_hfi_volt;
    float sl_pol_volt;
    float sl_blend_ratio;
    float sl_hfi_bw;
    float sl_smo_gain;
} tParameter;

#define PARAM_NUM 0x69

#define PARAM_FIELDS(X) \
    X(PARAM_MOTOR_TYPE, motor_type, FLD_U8, 0u) \
    X(PARAM_MOTOR_POLEPAIRS, motor_polepairs, FLD_U8, 7u) \
    X(PARAM_MOTOR_KV, motor_kv, FLD_F32, 550.0f) \
    X(PARAM_MOTOR_RATED_CURRENT, motor_rated_current, FLD_F32, 3.0f) \
    X(PARAM_MOTOR_RS, motor_rs, FLD_F32, 0.5f) \
    X(PARAM_MOTOR_LD, motor_ld, FLD_F32, 4e-06f) \
    X(PARAM_MOTOR_LQ, motor_lq, FLD_F32, 4e-06f) \
    X(PARAM_MOTOR_PSIF, motor_psif, FLD_F32, 0.0f) \
    X(PARAM_MOTOR_KE, motor_ke, FLD_F32, 0.0f) \
    X(PARAM_MOTOR_J, motor_j, FLD_F32, 0.0f) \
    X(PARAM_MOTOR_B, motor_b, FLD_F32, 0.0f) \
    X(PARAM_CLBW_COEF, clbw_coef, FLD_F32, 0.5f) \
    X(PARAM_DCLBW, dclbw, FLD_F32, 0.0f) \
    X(PARAM_DCLKP, dclkp, FLD_F32, 0.0f) \
    X(PARAM_DCLKI, dclki, FLD_F32, 0.0f) \
    X(PARAM_QCLBW, qclbw, FLD_F32, 0.0f) \
    X(PARAM_QCLKP, qclkp, FLD_F32, 0.0f) \
    X(PARAM_QCLKI, qclki, FLD_F32, 0.0f) \
    X(PARAM_CFALPHA, cfalpha, FLD_F32, 0.5f) \
    X(PARAM_SENSORLESS, sensorless, FLD_U8, 0u) \
    X(PARAM_ROTOR_ENC, rotor_enc, FLD_U8, 3u) \
    X(PARAM_ABS_POS_ENC, abs_pos_enc, FLD_U8, 0u) \
    X(PARAM_THETA_OFFSET, theta_offset, FLD_F32, 0.0f) \
    X(PARAM_POSITIVE_DIR, positive_dir, FLD_BOOL, false) \
    X(PARAM_HFI_SMO_THRESHOLD, hfi_smo_threshold, FLD_F32, 20.0f) \
    X(PARAM_ABI_COUNT, abi_count, FLD_U16, 8192u) \
    X(PARAM_ABI_FILTER, abi_filter, FLD_F32, 0.5f) \
    X(PARAM_ABI_INDEX, abi_index, FLD_U8, 0u) \
    X(PARAM_SIN_AMP, sin_amp, FLD_F32, 1.0f) \
    X(PARAM_COS_AMP, cos_amp, FLD_F32, 1.0f) \
    X(PARAM_SIN_OFFSET, sin_offset, FLD_F32, 1.2f) \
    X(PARAM_COS_OFFSET, cos_offset, FLD_F32, 1.2f) \
    X(PARAM_SINCOS_FL, sincos_fl, FLD_F32, 0.5f) \
    X(PARAM_VLKP, vlkp, FLD_F32, 0.0f) \
    X(PARAM_VLKI, vlki, FLD_F32, 0.0f) \
    X(PARAM_VELOCITY_LIMIT, velocity_limit, FLD_F32, 500.0f) \
    X(PARAM_POS_PIDMODE, pos_pidmode, FLD_U8, 0u) \
    X(PARAM_PLKP, plkp, FLD_F32, 0.0f) \
    X(PARAM_PLKI, plki, FLD_F32, 0.0f) \
    X(PARAM_PLKD, plkd, FLD_F32, 0.0f) \
    X(PARAM_PLALPHA, plalpha, FLD_F32, 0.5f) \
    X(PARAM_POS_LIMIT_MODE, pos_limit_mode, FLD_U8, 0u) \
    X(PARAM_POS_MIN_LIMIT, pos_min_limit, FLD_F32, -15000.0f) \
    X(PARAM_POS_MAX_LIMIT, pos_max_limit, FLD_F32, 15000.0f) \
    X(PARAM_MIT_KP, mit_kp, FLD_F32, 0.0f) \
    X(PARAM_MIT_KD, mit_kd, FLD_F32, 0.0f) \
    X(PARAM_MIT_KPMAX, mit_kpmax, FLD_F32, 0.0f) \
    X(PARAM_MIT_KDMAX, mit_kdmax, FLD_F32, 0.0f) \
    X(PARAM_MIT_TMAX, mit_tmax, FLD_F32, 0.0f) \
    X(PARAM_FWLKP, fwlkp, FLD_F32, 0.0f) \
    X(PARAM_FWLKI, fwlki, FLD_F32, 0.0f) \
    X(PARAM_ACCELERATION_LIMIT, acceleration_limit, FLD_F32, 0.0f) \
    X(PARAM_DECELERATION_LIMIT, deceleration_limit, FLD_F32, 0.0f) \
    X(PARAM_UNDERVOLTAGE_THRESHOLD, undervoltage_threshold, FLD_F32, 12.0f) \
    X(PARAM_OVERVOLTAGE_THRESHOLD, overvoltage_threshold, FLD_F32, 25.2f) \
    X(PARAM_OVERTEMP_THRESHOLD, overtemp_threshold, FLD_F32, 80.0f) \
    X(PARAM_CAN_RATE, can_rate, FLD_U8, 0u) \
    X(PARAM_CAN_ID, can_id, FLD_U32, 1u) \
    X(PARAM_CAN_MODE, can_mode, FLD_U8, 0u) \
    X(PARAM_FW_DUTY_THRESHOLD, fw_duty_threshold, FLD_F32, 0.95f) \
    X(PARAM_FW_CURRENT_RATIO, fw_current_ratio, FLD_F32, 1.0f) \
    X(PARAM_CURRENT_FEEDFORWARD, current_feedforward, FLD_U8, 0u) \
    X(PARAM_FW_ENABLE, fw_enable, FLD_BOOL, false) \
    X(PARAM_MOTOR_MAX_CURRENT, motor_max_current, FLD_F32, 3.3f) \
    X(PARAM_SINCOS_CROSS, sincos_cross, FLD_F32, 2.0f) \
    X(PARAM_SINCOS_RATIO, sincos_ratio, FLD_U8, 1u) \
    X(PARAM_MOTOR_RU, motor_ru, FLD_F32, 0.0f) \
    X(PARAM_MOTOR_RV, motor_rv, FLD_F32, 0.0f) \
    X(PARAM_MOTOR_RW, motor_rw, FLD_F32, 0.0f) \
    X(PARAM_PHASE_R_ENABLE, phase_r_enable, FLD_BOOL, false) \
    X(PARAM_BOOST_RATIO, boost_ratio, FLD_F32, 0.1f) \
    X(PARAM_BOOST_FULL_SPEED, boost_full_speed, FLD_F32, 10.0f) \
    X(PARAM_BOOST_EXIT_SPEED, boost_exit_speed, FLD_F32, 30.0f) \
    X(PARAM_BOOST_ENABLE, boost_enable, FLD_BOOL, false) \
    X(PARAM_VSCHED_START, vsched_start, FLD_F32, 5.0f) \
    X(PARAM_VSCHED_END, vsched_end, FLD_F32, 10.0f) \
    X(PARAM_VSCHED_RATIO, vsched_ratio, FLD_F32, 0.6666667f) \
    X(PARAM_VSCHED_ENABLE, vsched_enable, FLD_BOOL, false) \
    X(PARAM_RIPPLE_ORDER1, ripple_order1, FLD_U8, 0u) \
    X(PARAM_RIPPLE_COS1, ripple_cos1, FLD_I16, 0) \
    X(PARAM_RIPPLE_SIN1, ripple_sin1, FLD_I16, 0) \
    X(PARAM_RIPPLE_ORDER2, ripple_order2, FLD_U8, 0u) \
    X(PARAM_RIPPLE_COS2, ripple_cos2, FLD_I16, 0) \
    X(PARAM_RIPPLE_SIN2, ripple_sin2, FLD_I16, 0) \
    X(PARAM_RIPPLE_ENABLE, ripple_enable, FLD_BOOL, false) \
    X(PARAM_SL_HFI_VOLT, sl_hfi_volt, FLD_F32, 0.8f) \
    X(PARAM_SL_POL_VOLT, sl_pol_volt, FLD_F32, 1.1f) \
    X(PARAM_SL_BLEND_RATIO, sl_blend_ratio, FLD_F32, 1.75f) \
    X(PARAM_SL_HFI_BW, sl_hfi_bw, FLD_F32, 1.0f) \
    X(PARAM_SL_SMO_GAIN, sl_smo_gain, FLD_F32, 1.0f)
#endif
