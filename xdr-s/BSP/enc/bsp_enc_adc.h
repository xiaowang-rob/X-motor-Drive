#ifndef __BSP_ENC_ADC_H
#define __BSP_ENC_ADC_H

#include <stdbool.h>
#include <stdint.h>

// sin/cos 编码器模拟采样链路层：只负责引脚/ADC 前端配置与一次采样，
// 不持有编码器语义。本层不 include encoder.h / bsp_enc.h。

#ifdef XDR_SINCOS_CAPTURE
void bsp_adc_sincos_bench(void (*observe)(uint16_t, uint16_t));
void bsp_enc_adc_capture(void (*observe)(uint16_t, uint16_t));
#endif
// ADC2 必须已分配给编码器。
bool bsp_enc_adc_sincos_open(void);

// 顺序读取 PA6、PA7 的 12 位原码，未完成一对转换时返回 false。
bool bsp_enc_adc_sincos_read(uint16_t *sin_raw, uint16_t *cos_raw);
#ifndef XDR_SINCOS_CAPTURE
bool bsp_enc_adc_read_timed(uint16_t *sin_raw, uint16_t *cos_raw, uint32_t *ts_us);
#endif

#endif // __BSP_ENC_ADC_H
