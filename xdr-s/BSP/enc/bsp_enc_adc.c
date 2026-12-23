// sin/cos 编码器模拟采样链路层：引脚/ADC 前端配置与原始码值读取。

#include "bsp_enc_adc.h"

#include "gpio.h"

#ifdef XDR_SINCOS_CAPTURE
#include "bsp_mcu.h"
// SWD ring, 8.192 s at 1 kHz. Keep channel names physical until wiring is verified.
static volatile struct {
    uint32_t count, error, missed;
    struct { uint16_t pa6, pa7; } data[8192];
} sc_trace;

static bool read_channel(uint32_t channel, uint16_t *out) {
    LL_ADC_REG_SetSequencerRanks(ADC2, LL_ADC_REG_RANK_1, channel);
    LL_ADC_REG_StartConversion(ADC2);
    uint32_t start = DWT->CYCCNT;
    while (!LL_ADC_IsActiveFlag_EOC(ADC2))
        if (DWT->CYCCNT - start > SystemCoreClock / 10000U) return false;
    *out = LL_ADC_REG_ReadConversionData12(ADC2);
    return !LL_ADC_IsActiveFlag_OVR(ADC2);
}

void bsp_enc_adc_capture(void (*observe)(uint16_t, uint16_t)) {
    bsp_time_init();
    if (!bsp_enc_adc_sincos_open()) { sc_trace.error = 1; return; }
    const uint32_t period = SystemCoreClock / 1000U;
    uint32_t next = DWT->CYCCNT;
    for (;;) {
        while ((int32_t)(DWT->CYCCNT - next) < 0) {}
        next += period;
        uint16_t a, b;
        if (!bsp_enc_adc_sincos_read(&a, &b)) { sc_trace.error = 2; return; }
        unsigned n = sc_trace.count & 8191U;
        sc_trace.data[n].pa6 = a;
        sc_trace.data[n].pa7 = b;
        ++sc_trace.count;
        observe(a, b);
        if ((int32_t)(DWT->CYCCNT - next) >= 0) {
            ++sc_trace.missed;
            next = DWT->CYCCNT + period;
        }
    }
}

bool bsp_enc_adc_sincos_open(void) {
    LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_6, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_7, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_6, LL_GPIO_MODE_ANALOG);
    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_7, LL_GPIO_MODE_ANALOG);
    LL_RCC_SetADCClockSource(LL_RCC_ADC12_CLKSOURCE_SYSCLK);
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_ADC12);
    LL_ADC_SetCommonClock(ADC12_COMMON, LL_ADC_CLOCK_SYNC_PCLK_DIV4);
    LL_ADC_DisableDeepPowerDown(ADC2);
    LL_ADC_EnableInternalRegulator(ADC2);
    HAL_Delay(1);
    LL_ADC_StartCalibration(ADC2, LL_ADC_SINGLE_ENDED);
    uint32_t timeout = 1000000U;
    while (LL_ADC_IsCalibrationOnGoing(ADC2))
        if (!--timeout) return false;
    LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_3, LL_ADC_SAMPLINGTIME_247CYCLES_5);
    LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_4, LL_ADC_SAMPLINGTIME_247CYCLES_5);
    LL_ADC_REG_SetSequencerLength(ADC2, LL_ADC_REG_SEQ_SCAN_DISABLE);
    LL_ADC_ClearFlag_ADRDY(ADC2);
    LL_ADC_Enable(ADC2);
    timeout = 1000000U;
    while (!LL_ADC_IsActiveFlag_ADRDY(ADC2))
        if (!--timeout) return false;
    return true;
}

bool bsp_enc_adc_sincos_read(uint16_t *a, uint16_t *b) {
    return a && b && read_channel(LL_ADC_CHANNEL_3, a) && read_channel(LL_ADC_CHANNEL_4, b);
}
#else
#include "bsp_adc.h"
bool bsp_enc_adc_sincos_open(void) {
    return bsp_adc_sincos_active() && LL_ADC_IsEnabled(ADC2);
}

bool bsp_enc_adc_sincos_read(uint16_t *sin_raw, uint16_t *cos_raw) {
    return bsp_enc_adc_read_timed(sin_raw, cos_raw, NULL);
}

bool bsp_enc_adc_read_timed(uint16_t *sin_raw, uint16_t *cos_raw, uint32_t *ts_us) {
    if (!sin_raw || !cos_raw || !bsp_enc_adc_sincos_open()) return false;
    return bsp_adc_take_sincos(sin_raw, cos_raw, ts_us);
}
#endif
