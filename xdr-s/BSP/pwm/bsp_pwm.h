#ifndef __BSP_PWM_H
#define __BSP_PWM_H

#include "pwm.h"

#include "tim.h"

// ---------- PWM 配置 ----------
#define PWM_FREQ 20000 // PWM 频率（Hz）
#define PWM_TIM TIM1
#define PWM_ARR (PWM_TIM->ARR) // 定时器周期计数值（ARR，对应 F_PWM=20kHz）

#define GATE_T_NOISE (12.0f * 0.000000001f)      // 开关噪声时间
#define GATE_T_DIED ((200 + 100) * 0.000000001f) // 硬件+软件死区时间
// 相 → 通道映射（与硬件相序一致）
#define GATE_PWM_CH_U CCR3
#define GATE_PWM_CH_V CCR2
#define GATE_PWM_CH_W CCR1

#define POWER12V_GPIO_PORT GPIOB
#define POWER12V_GPIO_PIN GPIO_PIN_9 // 高电平使能

// TIM1 更新中断转发及控制节拍注册。
typedef struct {
    uint32_t control_cycles, control_start;
    uint16_t peak_delay, valley_delay, check_count;
    uint8_t switching, down, in_control, slot;
    uint8_t phase;
} tPwmTiming;
extern volatile tPwmTiming pwm_timing;
enum { PWM_STARTUP, PWM_STEADY, PWM_RELEASE };

// Maxima of a single run, frozen after release. Units are core cycles.
typedef struct {
    uint32_t ctrl, peak, valley;
    uint32_t slot[6];
    bool running;
    uint32_t phase_peak[3], phase_count[3];
#if XDR_IQ_STEP
    uint32_t last_peak, error_peak, error_reason, error_phase, error_enabled;
#endif
    uint32_t commit_min; // descending TIM1 counts after compare writes, UINT32_MAX until first commit
} tPwmMaxima;
extern volatile tPwmMaxima pwm_maxima;
void pwm_timing_run(bool running);
void bsp_pwm_irq(void);
void pwm_suspend_updates(void);
void pwm_register_callback(void (*control)(void), void (*valley)(void));

// 驱动句柄
const tPwmDevHandle *Get_MCU_PWMHandle(void);

#endif // __BSP_PWM_H
