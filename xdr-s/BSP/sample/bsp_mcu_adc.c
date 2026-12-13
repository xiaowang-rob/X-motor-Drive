// ADC1/TIM1 采集三相电流，ADC3/TIM2 采集母线电压和温度。
#include "bsp_adc.h"

static const uint8_t TEMP_TABLE[256] = {
    120, 120, 120, 120, 120, 120, 120, 120, 120, 115, 110, 106, 102, 99, 96, 93,
    90,  88,  86,  84,  82,  80,  78,  77,  75,  74,  72,  71,  70,  68, 67, 66,
    65,  64,  63,  62,  61,  60,  59,  58,  57,  57,  56,  55,  54,  54, 53, 52,
    51,  51,  50,  50,  49,  48,  48,  47,  47,  46,  45,  45,  44,  44, 43, 43,
    42,  42,  42,  41,  41,  40,  40,  39,  39,  38,  38,  38,  37,  37, 37, 36,
    36,  35,  35,  35,  34,  34,  34,  33,  33,  33,  32,  32,  32,  31, 31, 31,
    30,  30,  30,  30,  29,  29,  29,  28,  28,  28,  28,  27,  27,  27, 27, 26,
    26,  26,  26,  25,  25,  25,  25,  24,  24,  24,  24,  24,  23,  23, 23, 23,
    22,  22,  22,  22,  22,  21,  21,  21,  21,  21,  20,  20,  20,  20, 20, 19,
    19,  19,  19,  19,  18,  18,  18,  18,  18,  17,  17,  17,  17,  17, 17, 16,
    16,  16,  16,  16,  16,  15,  15,  15,  15,  15,  15,  14,  14,  14, 14, 14,
    14,  14,  13,  13,  13,  13,  13,  13,  12,  12,  12,  12,  12,  12, 12, 11,
    11,  11,  11,  11,  11,  11,  11,  10,  10,  10,  10,  10,  10,  10, 9,  9,
    9,   9,   9,   9,   9,   9,   8,   8,   8,   8,   8,   8,   8,   8,  8,  7,
    7,   7,   7,   7,   7,   7,   7,   6,   6,   6,   6,   6,   6,   6,  6,  6,
    5,   5,   5,   5,   5,   5,   5,   5,   5,   4,   4,   4,   4,   4,  4,  4,
};
typedef struct MCU_ADC_DEVICE {
    volatile uint16_t cur_adc_buf[CUR_ADC_SEQ_LEN];
    volatile uint16_t vt_adc_buf[VT_ADC_SEQ_LEN];
} tMcuAdcDev;
static tMcuAdcDev mcu_adc;

static const float current_scale = 3.3f * SENSE_CUR_GAIN / 4095.0f;
/* ADC3 右对齐 12 位。母线用完整结果，温度表使用 8 位索引。 */
#define VT_ADC_FULL_SCALE 4095.0f
static const float vbus_scale = 3.3f * SENSE_VBUS_GAIN / VT_ADC_FULL_SCALE;

#if XDR_PSIF_BENCH
static volatile uint32_t psif_vt_dwt;
static volatile uint16_t psif_vbus_raw, psif_temp_raw;
static volatile bool psif_vt_valid;

void bsp_adc_psif_vdc_irq(void) {
    if (!LL_DMA_IsActiveFlag_TC4(VT_ADC_DMA))
        return;
    const uint16_t bus = mcu_adc.vt_adc_buf[VBUS_CH];
    const uint16_t temp = mcu_adc.vt_adc_buf[TEMP_CH];
    const uint32_t dwt = DWT->CYCCNT;
    LL_DMA_ClearFlag_TC4(VT_ADC_DMA);
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    psif_vbus_raw = bus;
    psif_temp_raw = temp;
    psif_vt_dwt = dwt;
    psif_vt_valid = !LL_ADC_IsActiveFlag_OVR(VT_ADC);
    __set_PRIMASK(mask);
}

bool bsp_adc_psif_vdc(float *vdc, uint32_t *dwt) {
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool valid = psif_vt_valid;
    uint16_t bus = psif_vbus_raw;
    *dwt = psif_vt_dwt;
    __set_PRIMASK(mask);
    *vdc = vbus_scale * bus;
    return valid;
}
#endif

// 校准时必须 ADEN=0；ADC 内部稳压器已由 CubeMX 初始化并等待稳定。
static bool adc_enable(ADC_TypeDef *adc) {
    if (LL_ADC_IsEnabled(adc))
        return false;
    LL_ADC_StartCalibration(adc, LL_ADC_SINGLE_ENDED);
    uint32_t timeout = 1000000U;
    while (LL_ADC_IsCalibrationOnGoing(adc))
        if (--timeout == 0U)
            return false;
    for (volatile unsigned i = 0; i < 100U; ++i)
        __NOP();
    LL_ADC_ClearFlag_ADRDY(adc);
    LL_ADC_ClearFlag_OVR(adc);
    LL_ADC_Enable(adc);
    timeout = 1000000U;
    while (!LL_ADC_IsActiveFlag_ADRDY(adc))
        if (--timeout == 0U)
            return false;
    return true;
}

static bool vt_open(volatile uint16_t *adc_buf) {
    if (LL_ADC_IsEnabled(VT_ADC))
        return false;
    if (!adc_enable(VT_ADC))
        return false;
    LL_DMA_DisableChannel(VT_ADC_DMA, VT_ADC_DMA_CH);
    LL_DMA_SetPeriphAddress(
        VT_ADC_DMA,
        VT_ADC_DMA_CH,
        LL_ADC_DMA_GetRegAddr(VT_ADC, LL_ADC_DMA_REG_REGULAR_DATA));
    LL_DMA_SetMemoryAddress(VT_ADC_DMA, VT_ADC_DMA_CH, (uint32_t)adc_buf);
    LL_DMA_SetDataLength(VT_ADC_DMA, VT_ADC_DMA_CH, VT_ADC_SEQ_LEN);
    LL_DMA_ClearFlag_GI4(VT_ADC_DMA);
#if XDR_PSIF_BENCH
    LL_DMA_EnableIT_TC(VT_ADC_DMA, VT_ADC_DMA_CH);
#endif
    LL_DMA_EnableChannel(VT_ADC_DMA, VT_ADC_DMA_CH);
    LL_ADC_REG_StartConversion(VT_ADC);
    LL_TIM_EnableCounter(VT_ADC_TIM);
    return true;
}

static bool current_open(volatile uint16_t *adc_buf) {
    // 保持 U/V/W 单次顺序采样，覆盖旧 CubeMX 初始化中的 16 倍过采样。
    LL_ADC_SetOverSamplingScope(CUR_ADC, LL_ADC_OVS_DISABLE);
    if (LL_ADC_GetOverSamplingScope(CUR_ADC) != LL_ADC_OVS_DISABLE)
        return false;
    if (!adc_enable(CUR_ADC))
        return false;
    LL_DMA_DisableChannel(CUR_ADC_DMA, CUR_ADC_DMA_CH);
    LL_DMA_SetMode(CUR_ADC_DMA, CUR_ADC_DMA_CH, LL_DMA_MODE_CIRCULAR);
    LL_DMA_SetPeriphAddress(
        CUR_ADC_DMA,
        CUR_ADC_DMA_CH,
        LL_ADC_DMA_GetRegAddr(CUR_ADC, LL_ADC_DMA_REG_REGULAR_DATA));
    LL_DMA_SetMemoryAddress(CUR_ADC_DMA, CUR_ADC_DMA_CH, (uint32_t)adc_buf);
    LL_DMA_SetDataLength(CUR_ADC_DMA, CUR_ADC_DMA_CH, CUR_ADC_SEQ_LEN);
    LL_DMA_ClearFlag_GI1(CUR_ADC_DMA);
    LL_DMA_EnableChannel(CUR_ADC_DMA, CUR_ADC_DMA_CH);
    CUR_SET_DEF_SP();
    LL_ADC_REG_StartConversion(CUR_ADC);
    LL_TIM_EnableCounter(CUR_ADC_TIM);
    return true;
}

static bool sample_open(void *dev) {
    if (!dev)
        return false;
    tMcuAdcDev *adc = (tMcuAdcDev *)dev;
    if (__get_IPSR() != 0U || LL_ADC_IsEnabled(CUR_ADC))
        return false;
    if (!vt_open(adc->vt_adc_buf) || !current_open(adc->cur_adc_buf))
        return false;

    return true;
}

static void sample_point(void *dev, uint32_t tick) {
    (void)dev;
    CUR_SET_SP(tick);
}

bool bsp_adc_take_current_frame(void) {
    if (!LL_DMA_IsActiveFlag_TC1(CUR_ADC_DMA))
        return false;
    LL_DMA_ClearFlag_TC1(CUR_ADC_DMA);
    return true;
}

static bool sample_current(void *dev, float raw[3]) {
    tMcuAdcDev *adc = (tMcuAdcDev *)dev;
    raw[0] = (adc->cur_adc_buf[CURRENT_U_CH] & 0xfffU) * current_scale;
    raw[1] = (adc->cur_adc_buf[CURRENT_V_CH] & 0xfffU) * current_scale;
    raw[2] = (adc->cur_adc_buf[CURRENT_W_CH] & 0xfffU) * current_scale;
    return true;
}

static bool sample_vt(void *dev, float *vbus, uint8_t *temp) {
#if XDR_PSIF_BENCH
    (void)dev;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool valid = psif_vt_valid;
    uint16_t ntc = psif_temp_raw;
    float bus = psif_vbus_raw * vbus_scale;
    __set_PRIMASK(mask);
    if (!valid)
        return false;
#else
    // TC4 stays set after the first complete VBUS/NTC sequence.
    if (!LL_DMA_IsActiveFlag_TC4(VT_ADC_DMA))
        return false;
    tMcuAdcDev *adc = (tMcuAdcDev *)dev;
    float bus = adc->vt_adc_buf[VBUS_CH] * vbus_scale;
    const uint16_t ntc = adc->vt_adc_buf[TEMP_CH];
#endif
    if (vbus)
        *vbus = bus;
    if (temp && bus >= 0.1f) {
        // 查表前沿用 24 V 标定基准补偿，再压到 8 位索引。
        const float index = ntc * (255.0f / VT_ADC_FULL_SCALE) * (24.0f / bus);
        *temp = TEMP_TABLE[index < 255.0f ? (uint8_t)index : UINT8_MAX];
    }
    return true;
}

const tSampleOps sen_mcu_ops = {
    .open = sample_open,
    .set_sample_point = sample_point,
    .get_cur_raw = sample_current,
    .get_vt = sample_vt,
};

static const tSampleDevHandle s_dev_handle = {
    .ops = &sen_mcu_ops,
    .dev = &mcu_adc,
};

const tSampleDevHandle *Get_MCU_ADCHandle(void) { return &s_dev_handle; }
