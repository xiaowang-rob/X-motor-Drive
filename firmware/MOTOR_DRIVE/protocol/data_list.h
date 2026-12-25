/* 此文件由 protocol/gen_protocol.py 自动生成，请勿手动修改 */
#ifndef PROTO_DATA_LIST_H
#define PROTO_DATA_LIST_H

#include "fieldvaluetype.h"

typedef enum
{
    DATA_CURRENT_U = 0x01, /* U相电流 */
    DATA_CURRENT_V = 0x02, /* V相电流 */
    DATA_CURRENT_W = 0x03, /* W相电流 */
    DATA_CURRENT_D = 0x04, /* D轴电流 */
    DATA_CURRENT_Q = 0x05, /* Q轴电流 */
    DATA_CURRENT_D_REF = 0x06, /* D轴电流参考 */
    DATA_CURRENT_Q_REF = 0x07, /* Q轴电流参考 */
    DATA_CURRENT_REF = 0x08, /* 设定电流 */
    DATA_CURRENT = 0x09, /* 当前电流 */
    DATA_DUTY = 0x0A, /* 输出占空比 */
    DATA_VELOCITY = 0x0B, /* 速度 */
    DATA_VELOCITY_REF = 0x0C, /* 速度参考 */
    DATA_THETA_ELEC = 0x0D, /* 电角度 */
    DATA_THETA_MECH = 0x0E, /* 机械角度 */
    DATA_POSITION = 0x0F, /* 位置 */
    DATA_POSITION_REF = 0x10, /* 位置参考 */
    DATA_MOTOR_STATE = 0x11, /* 电机状态 */
    DATA_FAULT = 0x12, /* 故障 */
    DATA_VBUS = 0x13, /* 母线电压 */
    DATA_DRIVER_TEMP = 0x14, /* 驱动温度 */
    DATA_THETA_ELEC_REF = 0x15, /* 开环指令电角度 */
    DATA_CTRL_MAX_US = 0x16, /* 控制耗时峰值 */
    DATA_PEAK_MAX_US = 0x17, /* 顶点至控制完成 */
    DATA_VALLEY_MAX_US = 0x18, /* 谷点至选相完成 */
    DATA_VOLTAGE_D = 0x19, /* D轴电压 */
    DATA_VOLTAGE_Q = 0x1A, /* Q轴电压 */
    DATA_VOLTAGE_USE = 0x1B, /* 电压利用率 */
    DATA_CURRENT_SATURATED = 0x1C, /* 电流环饱和 */
    DATA_ADC1_RAW = 0x1D, /* ADC1原始值 */
    DATA_ADC2_RAW = 0x1E, /* ADC2原始值 */
    DATA_ZERO_W1 = 0x1F, /* W相 ADC1 零点 */
    DATA_ZERO_V1 = 0x20, /* V相 ADC1 零点 */
    DATA_ZERO_U2 = 0x21, /* U相 ADC2 零点 */
    DATA_ZERO_V2 = 0x22, /* V相 ADC2 零点 */
    DATA_SAMPLE_PAIR = 0x23, /* 采样相组 */
    DATA_SAMPLE_ERRORS = 0x24, /* 采样异常计数 */
    DATA_ZERO_NOISE = 0x25, /* 零点噪声峰峰值 */
    DATA_LIMIT_FLAGS = 0x26, /* 限幅状态 */
    DATA_ENC_RAW_ANGLE = 0x27, /* 编码器原始角 */
    DATA_ENC_PLL_ANGLE = 0x28, /* PLL机械角 */
    DATA_ENC_ERROR = 0x29, /* PLL角度残差 */
    DATA_ENC_INTERVAL_US = 0x2A, /* 编码器采样间隔 */
    DATA_ENC_ERRORS = 0x2B, /* 编码器通信错误计数 */
    DATA_ENC_AGE_US = 0x2C, /* 编码器样本年龄 */
    DATA_SLOT_MOTION_US = 0x2D, /* 运动规划时隙最大耗时 */
    DATA_SLOT_MEASURE_US = 0x2E, /* 测量时隙最大耗时 */
    DATA_SLOT_CONFIG_US = 0x2F, /* 配置时隙最大耗时 */
    DATA_SLOT_POSITION_US = 0x30, /* 位置时隙最大耗时 */
    DATA_SLOT_VELOCITY_US = 0x31, /* 速度时隙最大耗时 */
    DATA_SLOT_FAST_US = 0x32, /* 纯快环时隙最大耗时 */
    DATA_CAN_BUS_OFF = 0x33, /* CAN Bus-Off 次数 */
    DATA_CAN_TX_DROP = 0x34, /* CAN 发送入队失败次数 */
    DATA_CAN_TX_CANCEL = 0x35, /* CAN 发送取消请求次数 */
    DATA_CAN_RX_LOST = 0x36, /* CAN 硬件接收溢出事件 */
    DATA_CAN_RX_FULL = 0x37, /* CAN 软件队列满丢帧数 */
    DATA_CAN_TIMEOUT = 0x38, /* CAN 控制超时释放次数 */
    DATA_SIN_RAW = 0x39, /* SIN 原码 (PA6) */
    DATA_COS_RAW = 0x3A, /* COS 原码 (PA7) */
    DATA_SIN_NORM = 0x3B, /* SIN 校正值 */
    DATA_COS_NORM = 0x3C, /* COS 校正值 */
    DATA_SINCOS_ANGLE = 0x3D, /* SinCos 信号角 */
    DATA_DUTY_U = 0x3E, /* U相输出占空比 */
    DATA_DUTY_V = 0x3F, /* V相输出占空比 */
    DATA_DUTY_W = 0x40, /* W相输出占空比 */
    DATA_SL_THETA_HFI = 0x41, /* 无感 HFI 电角度 */
    DATA_SL_THETA_SMO = 0x42, /* 无感 SMO 电角度 */
    DATA_SL_OMEGA = 0x43, /* 无感估计速度 */
    DATA_SL_ALPHA = 0x44, /* 无感融合权重 */
    DATA_SL_STAGE = 0x45, /* 无感运行阶段 */
    DATA_SL_FAULT = 0x46, /* 无感自诊断码 */
    DATA_SL_POL_DELTA = 0x47, /* 无感极性响应差 */
} eObsData;

typedef enum
{
    MOTOR_IDLE = 0, /* 释放 */
    MOTOR_STARTING = 1, /* 启动中 */
    MOTOR_OPENLOOP = 2, /* 开环模式 */
    MOTOR_CURRENT_MODE = 3, /* 电流模式 */
    MOTOR_SPEED_MODE = 4, /* 速度模式 */
    MOTOR_POSITION_MODE = 5, /* 位置模式 */
    MOTOR_MIT_MODE = 6, /* MIT模式 */
} eMotorState;

typedef enum
{
    FAULT_NONE = 0, /* NONE */
    FAULT_MOTOR_LOCK = 9, /* 电机堵转 */
    FAULT_OVERVOLTAGE = 11, /* 过电压 */
    FAULT_UNDERVOLTAGE = 12, /* 低电压 */
    FAULT_OVERCURRENT = 13, /* 过电流 */
    FAULT_OVERTEMP = 14, /* 过温 */
    FAULT_OVERSPEED = 15, /* 超速 */
    FAULT_POSITION_LIMIT = 16, /* 位置超限 */
    FAULT_BUSCOM_RUN = 17, /* 总线通讯异常 */
    FAULT_OBS_RUN = 18, /* 观测器运行异常 */
    FAULT_CURRENT_SAMPLE = 19, /* 电流采样异常 */
    FAULT_VT_SAMPLE = 20, /* 母线电压或温度采样异常 */
    FAULT_PARAM_STORAGE = 21, /* 参数存储异常，请核对后保存并重启 */
} eFault;

typedef struct
{
    float *current_u;
    float *current_v;
    float *current_w;
    float *current_d;
    float *current_q;
    float *current_d_ref;
    float *current_q_ref;
    float *current_ref;
    float *current_fb;
    float *duty;
    float *velocity;
    float *velocity_ref;
    float *theta_elec;
    float *theta_mech;
    float *position;
    float *position_ref;
    uint8_t *motor_state;
    uint8_t *fault;
    float *vbus;
    float *driver_temp;
    float *theta_elec_ref;
    float *ctrl_max_us;
    float *peak_max_us;
    float *valley_max_us;
    float *voltage_d;
    float *voltage_q;
    float *voltage_use;
    float *current_saturated;
    float *adc1_raw;
    float *adc2_raw;
    float *zero_w1;
    float *zero_v1;
    float *zero_u2;
    float *zero_v2;
    float *sample_pair;
    float *sample_errors;
    float *zero_noise;
    float *limit_flags;
    float *enc_raw_angle;
    float *enc_pll_angle;
    float *enc_error;
    float *enc_interval_us;
    float *enc_errors;
    float *enc_age_us;
    float *slot_motion_us;
    float *slot_measure_us;
    float *slot_config_us;
    float *slot_position_us;
    float *slot_velocity_us;
    float *slot_fast_us;
    float *can_bus_off;
    float *can_tx_drop;
    float *can_tx_cancel;
    float *can_rx_lost;
    float *can_rx_full;
    float *can_timeout;
    float *sin_raw;
    float *cos_raw;
    float *sin_norm;
    float *cos_norm;
    float *sincos_angle;
    float *duty_u;
    float *duty_v;
    float *duty_w;
    float *sl_theta_hfi;
    float *sl_theta_smo;
    float *sl_omega;
    float *sl_alpha;
    float *sl_stage;
    float *sl_fault;
    float *sl_pol_delta;
} tObsData;

#define DATA_NUM 0x48

#define DATA_FIELDS(X) \
    X(DATA_CURRENT_U, current_u, FLD_F32) \
    X(DATA_CURRENT_V, current_v, FLD_F32) \
    X(DATA_CURRENT_W, current_w, FLD_F32) \
    X(DATA_CURRENT_D, current_d, FLD_F32) \
    X(DATA_CURRENT_Q, current_q, FLD_F32) \
    X(DATA_CURRENT_D_REF, current_d_ref, FLD_F32) \
    X(DATA_CURRENT_Q_REF, current_q_ref, FLD_F32) \
    X(DATA_CURRENT_REF, current_ref, FLD_F32) \
    X(DATA_CURRENT, current_fb, FLD_F32) \
    X(DATA_DUTY, duty, FLD_F32) \
    X(DATA_VELOCITY, velocity, FLD_F32) \
    X(DATA_VELOCITY_REF, velocity_ref, FLD_F32) \
    X(DATA_THETA_ELEC, theta_elec, FLD_F32) \
    X(DATA_THETA_MECH, theta_mech, FLD_F32) \
    X(DATA_POSITION, position, FLD_F32) \
    X(DATA_POSITION_REF, position_ref, FLD_F32) \
    X(DATA_MOTOR_STATE, motor_state, FLD_U8) \
    X(DATA_FAULT, fault, FLD_U8) \
    X(DATA_VBUS, vbus, FLD_F32) \
    X(DATA_DRIVER_TEMP, driver_temp, FLD_F32) \
    X(DATA_THETA_ELEC_REF, theta_elec_ref, FLD_F32) \
    X(DATA_CTRL_MAX_US, ctrl_max_us, FLD_F32) \
    X(DATA_PEAK_MAX_US, peak_max_us, FLD_F32) \
    X(DATA_VALLEY_MAX_US, valley_max_us, FLD_F32) \
    X(DATA_VOLTAGE_D, voltage_d, FLD_F32) \
    X(DATA_VOLTAGE_Q, voltage_q, FLD_F32) \
    X(DATA_VOLTAGE_USE, voltage_use, FLD_F32) \
    X(DATA_CURRENT_SATURATED, current_saturated, FLD_F32) \
    X(DATA_ADC1_RAW, adc1_raw, FLD_F32) \
    X(DATA_ADC2_RAW, adc2_raw, FLD_F32) \
    X(DATA_ZERO_W1, zero_w1, FLD_F32) \
    X(DATA_ZERO_V1, zero_v1, FLD_F32) \
    X(DATA_ZERO_U2, zero_u2, FLD_F32) \
    X(DATA_ZERO_V2, zero_v2, FLD_F32) \
    X(DATA_SAMPLE_PAIR, sample_pair, FLD_F32) \
    X(DATA_SAMPLE_ERRORS, sample_errors, FLD_F32) \
    X(DATA_ZERO_NOISE, zero_noise, FLD_F32) \
    X(DATA_LIMIT_FLAGS, limit_flags, FLD_F32) \
    X(DATA_ENC_RAW_ANGLE, enc_raw_angle, FLD_F32) \
    X(DATA_ENC_PLL_ANGLE, enc_pll_angle, FLD_F32) \
    X(DATA_ENC_ERROR, enc_error, FLD_F32) \
    X(DATA_ENC_INTERVAL_US, enc_interval_us, FLD_F32) \
    X(DATA_ENC_ERRORS, enc_errors, FLD_F32) \
    X(DATA_ENC_AGE_US, enc_age_us, FLD_F32) \
    X(DATA_SLOT_MOTION_US, slot_motion_us, FLD_F32) \
    X(DATA_SLOT_MEASURE_US, slot_measure_us, FLD_F32) \
    X(DATA_SLOT_CONFIG_US, slot_config_us, FLD_F32) \
    X(DATA_SLOT_POSITION_US, slot_position_us, FLD_F32) \
    X(DATA_SLOT_VELOCITY_US, slot_velocity_us, FLD_F32) \
    X(DATA_SLOT_FAST_US, slot_fast_us, FLD_F32) \
    X(DATA_CAN_BUS_OFF, can_bus_off, FLD_F32) \
    X(DATA_CAN_TX_DROP, can_tx_drop, FLD_F32) \
    X(DATA_CAN_TX_CANCEL, can_tx_cancel, FLD_F32) \
    X(DATA_CAN_RX_LOST, can_rx_lost, FLD_F32) \
    X(DATA_CAN_RX_FULL, can_rx_full, FLD_F32) \
    X(DATA_CAN_TIMEOUT, can_timeout, FLD_F32) \
    X(DATA_SIN_RAW, sin_raw, FLD_F32) \
    X(DATA_COS_RAW, cos_raw, FLD_F32) \
    X(DATA_SIN_NORM, sin_norm, FLD_F32) \
    X(DATA_COS_NORM, cos_norm, FLD_F32) \
    X(DATA_SINCOS_ANGLE, sincos_angle, FLD_F32) \
    X(DATA_DUTY_U, duty_u, FLD_F32) \
    X(DATA_DUTY_V, duty_v, FLD_F32) \
    X(DATA_DUTY_W, duty_w, FLD_F32) \
    X(DATA_SL_THETA_HFI, sl_theta_hfi, FLD_F32) \
    X(DATA_SL_THETA_SMO, sl_theta_smo, FLD_F32) \
    X(DATA_SL_OMEGA, sl_omega, FLD_F32) \
    X(DATA_SL_ALPHA, sl_alpha, FLD_F32) \
    X(DATA_SL_STAGE, sl_stage, FLD_F32) \
    X(DATA_SL_FAULT, sl_fault, FLD_F32) \
    X(DATA_SL_POL_DELTA, sl_pol_delta, FLD_F32)
#endif
