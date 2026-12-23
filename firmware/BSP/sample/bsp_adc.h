#ifndef __BSP_ADC_H
#define __BSP_ADC_H

#include "sample.h"

#include "adc.h"
#include "tim.h"

tCurrentFrame bsp_adc_take_current(void);
bool bsp_adc_select_sincos(bool enable);
bool bsp_adc_sincos_active(void);
void bsp_adc_trigger_sincos(void);
bool bsp_adc_take_sincos(uint16_t *a, uint16_t *b, uint32_t *ts_us);

// ADC 采样配置
#define CUR_ADC ADC1
#define CUR_ADC_DMA DMA1
#ifndef XDR_CURRENT_OSR
#define XDR_CURRENT_OSR 16
#endif
// 42.5 MHz ADC, 170 MHz TIM1, 2.5 + 12.5 clocks per sample.
#define CUR_HALF_TICKS (30U * XDR_CURRENT_OSR)
#define SENSE_CUR_GAIN 50.0f              // 电流换算 A/V = 1 / (1 mΩ × 20 V/V)

#define VT_ADC ADC3
#define VT_ADC_DMA DMA1
#define VT_ADC_DMA_CH LL_DMA_CHANNEL_4
#define VT_ADC_SEQ_LEN 2U
#define VT_ADC_TIM TIM2
#define SENSE_VBUS_GAIN 16.0f // 母线分压比

#define VBUS_CH 0 // PB0 / ADC3_IN12，规则序列第 1 项
#define TEMP_CH 1 // PB1 / ADC3_IN1，规则序列第 2 项

void bsp_adc_vt_irq(void);
#if XDR_PSIF_LIVE
bool bsp_adc_psif_vdc(float *vdc, uint32_t *dwt);
#endif

// 获取驱动句柄
const tSampleDevHandle *Get_MCU_ADCHandle(void);
// 驱动 ops
extern const tSampleOps sen_mcu_ops;

#endif // __BSP_ADC_H
