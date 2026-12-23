// ADC12/TIM1 采集三相电流，ADC3/TIM2 采集母线电压和温度。
#include "bsp_adc.h"
#include "bsp_pwm.h"

static bool sc_enabled;
static volatile bool sc_ready;
static volatile uint32_t sc_trigger_cycles, sc_pair;

// Four injected ranks, each 24.5 + 12.5 ADC clocks, TIM1 runs at 4x ADC.
#define SC_TICKS (4U * 37U * 4U)
#define SC_GUARD 256U

bool bsp_adc_select_sincos(bool enable) {
    if (LL_ADC_IsEnabled(ADC1) || LL_ADC_IsEnabled(ADC2)) return false;
    if (enable && XDR_CURRENT_OSR != 16) return false;
    sc_enabled = enable;
    return true;
}

bool bsp_adc_sincos_active(void) { return sc_enabled; }

void bsp_adc_trigger_sincos(void) {
    // Never let a late injection preempt the dual regular trigger.
    if (!sc_enabled || sc_ready || (ADC2->CR & ADC_CR_JADSTART) ||
        LL_ADC_IsActiveFlag_JEOS(ADC2)) return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (LL_TIM_GetDirection(TIM1) == LL_TIM_COUNTERDIRECTION_UP &&
        !LL_TIM_IsActiveFlag_UPDATE(TIM1) && TIM1->CNT + SC_TICKS + SC_GUARD < TIM1->CCR4) {
        sc_trigger_cycles = DWT->CYCCNT;
        LL_ADC_INJ_StartConversion(ADC2);
    }
    __set_PRIMASK(mask);
}

// Latch before pair switching disables ADC2. ABBA aligns both sample centers.
static void sc_latch(void) {
    if (!LL_ADC_IsActiveFlag_JEOS(ADC2)) return;
    uint32_t a = (ADC2->JDR1 + ADC2->JDR4 + 1U) >> 1;
    uint32_t b = (ADC2->JDR2 + ADC2->JDR3 + 1U) >> 1;
    LL_ADC_ClearFlag_JEOS(ADC2);
    sc_pair = a | (b << 16);
    sc_ready = true;
}

bool bsp_adc_take_sincos(uint16_t *a, uint16_t *b, uint32_t *ts_us) {
    if (!sc_ready) return false;
    uint32_t pair = sc_pair, cycles = sc_trigger_cycles;
    sc_ready = false;
    *a = (uint16_t)pair;
    *b = pair >> 16;
    if (ts_us) *ts_us = cycles / (SystemCoreClock / 1000000U);
    return true;
}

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
    volatile uint32_t cdr;
    tCurrentPair armed;
    volatile uint16_t vt_adc_buf[VT_ADC_SEQ_LEN];
} tMcuAdcDev;
static tMcuAdcDev mcu_adc;


/* ADC3 右对齐 12 位。母线用完整结果，温度表使用 8 位索引。 */
#define VT_ADC_FULL_SCALE 4095.0f
static const float vbus_scale = 3.3f * SENSE_VBUS_GAIN / VT_ADC_FULL_SCALE;

static volatile uint32_t vt_dwt;
static volatile uint16_t vt_bus, vt_temp;
static volatile bool vt_valid;

void bsp_adc_vt_irq(void) {
    if (!LL_DMA_IsActiveFlag_TC4(VT_ADC_DMA))
        return;
    const uint16_t bus = mcu_adc.vt_adc_buf[VBUS_CH];
    const uint16_t temp = mcu_adc.vt_adc_buf[TEMP_CH];
    const uint32_t dwt = DWT->CYCCNT;
    LL_DMA_ClearFlag_TC4(VT_ADC_DMA);
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    vt_bus = bus;
    vt_temp = temp;
    vt_dwt = dwt;
    vt_valid = !LL_ADC_IsActiveFlag_OVR(VT_ADC) && !LL_DMA_IsActiveFlag_TE4(VT_ADC_DMA);
    __set_PRIMASK(mask);
}

static bool vt_read(float *vdc, uint16_t *ntc, uint32_t *dwt) {
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    // Invalidate stalled DMA snapshots after three trigger periods, even across DWT wrap.
    if (DWT->CYCCNT - vt_dwt > 510000U)
        vt_valid = false;
    bool valid = vt_valid;
    uint16_t bus = vt_bus;
    if (ntc) *ntc = vt_temp;
    if (dwt) *dwt = vt_dwt;
    __set_PRIMASK(mask);
    *vdc = vbus_scale * bus;
    return valid;
}
#if XDR_PSIF_LIVE
bool bsp_adc_psif_vdc(float *vdc, uint32_t *dwt) {
    return vt_read(vdc, NULL, dwt);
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
    // TIM2 ticks at 1 MHz. Two ranks at 42.5 MHz take ~98 us per 1 ms trigger.
    LL_TIM_SetAutoReload(VT_ADC_TIM, 999U);
    LL_ADC_SetOverSamplingDiscont(VT_ADC, LL_ADC_OVS_REG_CONT);
    LL_ADC_SetOverSamplingScope(VT_ADC, LL_ADC_OVS_GRP_REGULAR_CONTINUED);
    LL_ADC_ConfigOverSamplingRatioShift(VT_ADC, LL_ADC_OVS_RATIO_8, LL_ADC_OVS_SHIFT_RIGHT_3);
    vt_valid = false;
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
    NVIC_SetPriority(DMA1_Channel4_IRQn, NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 1U, 0U));
    LL_DMA_EnableIT_TC(VT_ADC_DMA, VT_ADC_DMA_CH);
    LL_DMA_EnableChannel(VT_ADC_DMA, VT_ADC_DMA_CH);
    LL_ADC_REG_StartConversion(VT_ADC);
    LL_TIM_EnableCounter(VT_ADC_TIM);
    return true;
}

static void current_config(ADC_TypeDef *adc) {
    LL_ADC_REG_SetSequencerLength(adc, LL_ADC_REG_SEQ_SCAN_DISABLE);
    LL_ADC_REG_SetDMATransfer(adc, LL_ADC_REG_DMA_TRANSFER_NONE);
    // ES0430 2.7.6: avoid shifted slave data with a single CDR DMA.
    LL_ADC_REG_SetOverrun(adc, LL_ADC_REG_OVR_DATA_OVERWRITTEN);
    LL_ADC_SetOverSamplingDiscont(adc, LL_ADC_OVS_REG_CONT);
#if XDR_CURRENT_OSR == 1
    LL_ADC_SetOverSamplingScope(adc, LL_ADC_OVS_DISABLE);
#else
    LL_ADC_SetOverSamplingScope(adc, LL_ADC_OVS_GRP_REGULAR_CONTINUED);
#if XDR_CURRENT_OSR == 8
    LL_ADC_ConfigOverSamplingRatioShift(adc, LL_ADC_OVS_RATIO_8, LL_ADC_OVS_SHIFT_RIGHT_3);
#elif XDR_CURRENT_OSR == 16
    LL_ADC_ConfigOverSamplingRatioShift(adc, LL_ADC_OVS_RATIO_16, LL_ADC_OVS_SHIFT_RIGHT_4);
#else
#error Unsupported XDR_CURRENT_OSR
#endif
#endif
}

static void select_pair(tCurrentPair pair) {
    LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1,
                                 pair == PAIR_UV ? LL_ADC_CHANNEL_2 : LL_ADC_CHANNEL_3);
    LL_ADC_REG_SetSequencerRanks(ADC2, LL_ADC_REG_RANK_1,
                                 pair == PAIR_VW ? LL_ADC_CHANNEL_2 : LL_ADC_CHANNEL_1);
}

static bool current_open(tMcuAdcDev *dev) {
    if (LL_ADC_IsEnabled(ADC2))
        return false;
    LL_ADC_DisableDeepPowerDown(ADC2);
    LL_ADC_EnableInternalRegulator(ADC2);
    HAL_Delay(1);
    current_config(ADC1);
    current_config(ADC2);
    LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_1, LL_ADC_SAMPLINGTIME_2CYCLES_5);
    LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_2, LL_ADC_SAMPLINGTIME_2CYCLES_5);
    if (sc_enabled) {
        // OVSR/OVSS belong to regular current only. Average injected ranks in software.
        LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_3, LL_ADC_SAMPLINGTIME_24CYCLES_5);
        LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_4, LL_ADC_SAMPLINGTIME_24CYCLES_5);
        LL_ADC_INJ_SetQueueMode(ADC2, LL_ADC_INJ_QUEUE_DISABLE);
        LL_ADC_INJ_SetSequencerLength(ADC2, LL_ADC_INJ_SEQ_SCAN_ENABLE_4RANKS);
        LL_ADC_INJ_SetSequencerRanks(ADC2, LL_ADC_INJ_RANK_1, LL_ADC_CHANNEL_3);
        LL_ADC_INJ_SetSequencerRanks(ADC2, LL_ADC_INJ_RANK_2, LL_ADC_CHANNEL_4);
        LL_ADC_INJ_SetSequencerRanks(ADC2, LL_ADC_INJ_RANK_3, LL_ADC_CHANNEL_4);
        LL_ADC_INJ_SetSequencerRanks(ADC2, LL_ADC_INJ_RANK_4, LL_ADC_CHANNEL_3);
    }
    dev->armed = PAIR_UW;
    select_pair(dev->armed);
    LL_ADC_SetMultimode(ADC12_COMMON, LL_ADC_MULTI_DUAL_REG_SIMULT);
    LL_ADC_SetMultiDMATransfer(ADC12_COMMON, LL_ADC_MULTI_REG_DMA_UNLMT_RES12_10B);
    if (!adc_enable(ADC2) || !adc_enable(ADC1))
        return false;
    LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_1);
    LL_DMA_SetMode(DMA1, LL_DMA_CHANNEL_1, LL_DMA_MODE_CIRCULAR);
    LL_DMA_SetPeriphSize(DMA1, LL_DMA_CHANNEL_1, LL_DMA_PDATAALIGN_WORD);
    LL_DMA_SetMemorySize(DMA1, LL_DMA_CHANNEL_1, LL_DMA_MDATAALIGN_WORD);
    LL_DMA_SetPeriphAddress(DMA1, LL_DMA_CHANNEL_1, (uint32_t)&ADC12_COMMON->CDR);
    LL_DMA_SetMemoryAddress(DMA1, LL_DMA_CHANNEL_1, (uint32_t)&dev->cdr);
    LL_DMA_SetDataLength(DMA1, LL_DMA_CHANNEL_1, 1U);
    LL_DMA_ClearFlag_GI1(DMA1);
    LL_DMA_EnableChannel(DMA1, LL_DMA_CHANNEL_1);
    TIM1->CCR4 = TIM1->ARR - CUR_HALF_TICKS;
    LL_ADC_REG_StartConversion(ADC1);
    LL_TIM_EnableCounter(TIM1);
    return true;
}

static bool sample_open(void *dev) {
    if (!dev)
        return false;
    tMcuAdcDev *adc = (tMcuAdcDev *)dev;
    if (__get_IPSR() != 0U || LL_ADC_IsEnabled(CUR_ADC))
        return false;
    if (!vt_open(adc->vt_adc_buf) || !current_open(adc))
        return false;

    return true;
}

// The circular DMA owns CDR until TC. Consume once at the following
// valley, before changing the pair and before the next fixed trigger.
tCurrentFrame bsp_adc_take_current(void) {
    tCurrentFrame frame = {.pair = mcu_adc.armed, .status = FRAME_MISSING};
    if (LL_DMA_IsActiveFlag_TE1(DMA1)) frame.status = FRAME_DMA;
    else if (LL_ADC_IsActiveFlag_OVR(ADC1)) frame.status = FRAME_OVR1;
    else if (LL_ADC_IsActiveFlag_OVR(ADC2)) frame.status = FRAME_OVR2;
    else if (LL_DMA_IsActiveFlag_TC1(DMA1)) {
        frame.word = mcu_adc.cdr;
        LL_DMA_ClearFlag_TC1(DMA1);
        frame.status = FRAME_VALID;
    }
    if (sc_enabled) sc_latch();
    return frame;
}

static tFrameStatus arm(void *dev, tCurrentPair next) {
    tMcuAdcDev *adc = dev;
    if (LL_DMA_IsActiveFlag_TE1(DMA1)) return FRAME_DMA;
    if (LL_ADC_IsActiveFlag_OVR(ADC1)) return FRAME_OVR1;
    if (LL_ADC_IsActiveFlag_OVR(ADC2)) return FRAME_OVR2;
    if (!LL_ADC_REG_IsConversionOngoing(ADC1)) return FRAME_STOPPED;
    // Reserve time for channel switching before the fixed OC4 edge.
    const bool switching = next != adc->armed;
    const uint32_t trigger = TIM1->CCR4;
    const uint32_t cnt = TIM1->CNT;
    const bool down = LL_TIM_GetDirection(TIM1) != LL_TIM_COUNTERDIRECTION_UP;
    pwm_timing.check_count = (uint16_t)cnt;
    pwm_timing.switching = switching;
    pwm_timing.down = down;
    if (down || LL_TIM_IsActiveFlag_UPDATE(TIM1) || cnt + 1024U >= trigger ||
        (switching && cnt >= TIM1->ARR / 2U))
        return FRAME_LATE;
    LL_DMA_ClearFlag_TC1(DMA1);
    if (sc_enabled && (ADC2->CR & ADC_CR_JADSTART)) return FRAME_TIMEOUT;
    if (switching) {
        LL_ADC_REG_StopConversion(ADC1);
        unsigned timeout = 128U;
        while ((ADC1->CR | ADC2->CR) & (ADC_CR_ADSTART | ADC_CR_ADSTP))
            if (!--timeout) return FRAME_TIMEOUT;
        // ES0430 2.7.10: ADSTP may make the first conversion read channel 0.
        // ADDIS/ADEN inserts the hardware dummy conversion on both ADCs.
        LL_ADC_Disable(ADC1);
        LL_ADC_Disable(ADC2);
        timeout = 128U;
        while ((ADC1->CR | ADC2->CR) & (ADC_CR_ADEN | ADC_CR_ADDIS))
            if (!--timeout) return FRAME_TIMEOUT;
        select_pair(next);
        LL_ADC_ClearFlag_ADRDY(ADC1);
        LL_ADC_ClearFlag_ADRDY(ADC2);
        LL_ADC_Enable(ADC2);
        LL_ADC_Enable(ADC1);
        timeout = 128U;
        while (!LL_ADC_IsActiveFlag_ADRDY(ADC2) || !LL_ADC_IsActiveFlag_ADRDY(ADC1))
            if (!--timeout) return FRAME_TIMEOUT;
        if (LL_TIM_GetDirection(TIM1) != LL_TIM_COUNTERDIRECTION_UP ||
            LL_TIM_IsActiveFlag_UPDATE(TIM1) || TIM1->CNT + 128U >= trigger)
            return FRAME_TIMEOUT;
        LL_ADC_REG_StartConversion(ADC1);
        adc->armed = next;
    }
    return FRAME_VALID;
}

#if XDR_SINCOS_CAPTURE == 2 || XDR_SINCOS_CAPTURE == 3
#include "bsp_mcu.h"
#include "bsp_enc_adc.h"
// No gate driver or command transport. Stress all mux transitions at 20 kHz.
static volatile struct {
    uint32_t frames, injected, error, raw, pair, packed, consumed, overruns;
    uint32_t latest_start, latest_done, outputs, bus_mv;
    uint32_t lo[3], hi[3];
} sc_shared;

static void shared_valley(void) {
    if (sc_shared.error) return;
    sc_shared.outputs |= (TIM1->CCER & 0x555U) | (TIM1->BDTR & TIM_BDTR_MOE);
    if (sc_shared.outputs) { sc_shared.error = 100; return; }
    uint32_t n = sc_shared.frames;
    // Odd cycle length exercises all six transitions with and without injection.
    static const tCurrentPair pairs[] = {PAIR_UW, PAIR_UV, PAIR_VW, PAIR_UW, PAIR_VW, PAIR_UV, PAIR_UW};
    tCurrentFrame frame = bsp_adc_take_current();
    if (n && (frame.status != FRAME_VALID || frame.pair != pairs[n % 7U])) {
        sc_shared.error = 200 + frame.status;
        return;
    }
    tFrameStatus status = arm(&mcu_adc, pairs[(n+1U)%7U]);
    if (status != FRAME_VALID) { sc_shared.error = 300 + status; return; }
    if (n && !(n & 1U)) {
        uint32_t start = TIM1->CNT;
        bsp_adc_trigger_sincos();
        if (!(ADC2->CR & ADC_CR_JADSTART) && !LL_ADC_IsActiveFlag_JEOS(ADC2)) {
            sc_shared.error = 401; return;
        }
        while (!LL_ADC_IsActiveFlag_JEOS(ADC2)) {
            if ((TIM1->CR1 & TIM_CR1_DIR) || TIM1->CNT + SC_GUARD >= TIM1->CCR4) {
                sc_shared.error = 402; return;
            }
        }
        uint32_t done = TIM1->CNT;
        if (start > sc_shared.latest_start) sc_shared.latest_start = start;
        if (done > sc_shared.latest_done) sc_shared.latest_done = done;
    } else if (n > 1U) {
        uint16_t a, b;
        if (!bsp_adc_take_sincos(&a, &b, NULL)) { sc_shared.error = 403; return; }
        if (sc_shared.consumed != sc_shared.injected) ++sc_shared.overruns;
        sc_shared.packed = a | ((uint32_t)b << 16);
        ++sc_shared.injected;
    }
    if (n) {
        unsigned i = frame.pair;
        uint32_t a = frame.word & 65535U, b = frame.word >> 16;
        if (a < sc_shared.lo[i]) sc_shared.lo[i] = a;
        if (b < sc_shared.lo[i]) sc_shared.lo[i] = b;
        if (a > sc_shared.hi[i]) sc_shared.hi[i] = a;
        if (b > sc_shared.hi[i]) sc_shared.hi[i] = b;
        sc_shared.raw = frame.word;
        sc_shared.pair = i;
    }
    sc_shared.frames = n+1;
}

void bsp_adc_sincos_bench(void (*observe)(uint16_t, uint16_t)) {
    bsp_time_init();
#if XDR_SINCOS_CAPTURE == 3
    extern void em_sc_replay(void);
    em_sc_replay();
#endif
    for (int i = 0; i < 3; ++i) sc_shared.lo[i] = 4095;
    if (!bsp_adc_select_sincos(true) || !sample_open(&mcu_adc)) { sc_shared.error = 1; return; }
    pwm_register_callback(NULL, shared_valley);
    while (!sc_shared.error) {
        __WFI();
        if (sc_shared.consumed == sc_shared.injected) continue;
        __disable_irq();
        uint32_t packed = sc_shared.packed;
        sc_shared.consumed = sc_shared.injected;
        __enable_irq();
        float v;
        sc_shared.bus_mv = vt_read(&v, NULL, NULL) ? (uint32_t)(v*1000) : 0;
        observe((uint16_t)packed, packed >> 16);
    }
    pwm_suspend_updates();
}
#endif

static bool sample_vt(void *dev, float *vbus, uint8_t *temp) {
    (void)dev;
    uint16_t ntc;
    float bus;
    if (!vt_read(&bus, &ntc, NULL))
        return false;
    if (vbus)
        *vbus = bus;
    // A saturated temperature input must not decode as the coldest table entry.
    if (ntc >= 4095U)
        return false;
    if (temp && bus >= 0.1f) {
        // 查表前沿用 24 V 标定基准补偿，再压到 8 位索引。
        const float index = ntc * (255.0f / VT_ADC_FULL_SCALE) * (24.0f / bus);
        *temp = TEMP_TABLE[index < 255.0f ? (uint8_t)index : UINT8_MAX];
    }
    return true;
}

const tSampleOps sen_mcu_ops = {
    .open = sample_open,
    .arm = arm,
    .get_vt = sample_vt,
};

static const tSampleDevHandle s_dev_handle = {
    .ops = &sen_mcu_ops,
    .dev = &mcu_adc,
};

const tSampleDevHandle *Get_MCU_ADCHandle(void) { return &s_dev_handle; }
