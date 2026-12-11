#include "gate_drv.h"

#include "bsp_adc.h"
#include "bsp_math.h"
#include "bsp_pwm.h"


static inline uint8_t pwm_sector(uint16_t u, uint16_t v, uint16_t w) {
    if (v > w) {
        if (u > v)
            return 1;
        return u > w ? 2 : 3;
    }
    if (v < w) {
        if (u < v)
            return 4;
        return u < w ? 5 : 6;
    }
    if (u == v)
        return 0;
    return u > v ? 1 : 4;
}


static void gd_calibration(tGateDrv *gd) {
    uint16_t tic_ref; // 当前扇区的参考相计数
    uint16_t tic_out; // 目标点ccr
    uint8_t index;
    const uint16_t ticall = gd->pd.cfg.ticTd +
                            gd->pd.cfg.ticTn + gd->pd.cfg.ticTs;
    const uint16_t tic_td_tn =
            gd->pd.cfg.ticTd + gd->pd.cfg.ticTn;
    // 根据扇区确定参考相，并保存tic值
    switch (gd->sector) {
        case 0:
        case 7:
            tic_ref = gd->pd.cfg.pwm_arr / 2;
            break;
        case 1:
        case 6:
            tic_ref = gd->ticU;
            break;
        case 2:
        case 3:
            tic_ref = gd->ticV;
            break;
        default: // 45
            tic_ref = gd->ticW;
            break;
    }

    // 根据参考相占空比判断调制深度
    if (tic_ref > gd->pd.cfg.ticTd + gd->pd.cfg.ticTn) {
        index = 1; // 低调制
    } else if (ticall > 2 * tic_ref) {
        index = 3; // 高调制
    } else {
        index = 2; // 中调制
    }

    // 设置ADC采样触发点
    switch (index) {
        case 1:
            tic_out = tic_ref - gd->pd.cfg.ticTs;
            break;
        case 2:
            tic_out = tic_ref + gd->pd.cfg.ticTs;
            break;
        case 3:
            // 确保减后不溢出（可根据实际需求加限幅）
            if (tic_ref >= tic_td_tn)
                tic_out = tic_ref - tic_td_tn;
            else
                tic_out = gd->pd.cfg.pwm_arr - 1; // 默认采样点
            break;
        default:
            break;
    }

    sample_set_sample_point(&gd->sp, tic_out);
}


bool gd_init(tGateDrv *gd) {
    if (!sample_init(&gd->sp, Get_MCU_ADCHandle()))
        return false;

    if (!pwm_init(&gd->pd, Get_MCU_PWMHandle()))
        return false;

    gd->Vbus = gd->sp.vbus;
    gd->Temp = gd->sp.temperature;
    gd->pwm_arr = gd->pd.cfg.pwm_arr;
    pwm_power_on(&gd->pd, true);
    return true;
}

void gd_loop_task(tGateDrv *gd) {
    sample_update(&gd->sp, !gd->enable);
    gd->Vbus = gd->sp.vbus;
    gd->Temp = gd->sp.temperature;
}

// 对外接口
void gd_poweron(tGateDrv *gd, bool on) { pwm_power_on(&gd->pd, on); }

void gd_pwmenable(tGateDrv *gd, bool en) {
    gd->enable = en;
    pwm_enable(&gd->pd, en);
}

#define GD_DEADTIME_COMP_S 100e-9f // 软件补偿试调值，独立于采样时序
// 电流在 ±0.4 A 内线性过渡，避免相电流过零时补偿方向跳变。
#define GD_DEADTIME_BLEND_A 0.4f

static inline float gd_deadtime_ticks(float current, float deadtime_ticks) {
    if (!isfinite(current))
        return 0.0f;
    return deadtime_ticks *
           MATH_CLAMP(current / GD_DEADTIME_BLEND_A, -1.0f, 1.0f);
}

void gd_output(tGateDrv *gd, float Du, float Dv, float Dw,
               const float phase_current[3]) {
    const float period = (float)gd->pwm_arr;
    float ticks_u = Du * period;
    float ticks_v = Dv * period;
    float ticks_w = Dw * period;
    const bool zero_command = Du == Dv && Dv == Dw;
    // 零指令保持三相比较值相同，避免余流经补偿产生新的线电压。
    // 上一拍是零扇区时也跳过，其采样符号与有源扇区不同。
    if (!zero_command && phase_current && gd->enable && gd->sector != 0U) {
        const float deadtime = GD_DEADTIME_COMP_S * PWM_FREQ * period;
        // 相电流从桥臂流向电机为正，此时补回高侧丢失的导通时间。
        ticks_u += gd_deadtime_ticks(phase_current[0], deadtime);
        ticks_v += gd_deadtime_ticks(phase_current[1], deadtime);
        ticks_w += gd_deadtime_ticks(phase_current[2], deadtime);
    }
    gd->ticU = (uint16_t)(MATH_CLAMP(ticks_u, 0.0f, period) + 0.5f);
    gd->ticV = (uint16_t)(MATH_CLAMP(ticks_v, 0.0f, period) + 0.5f);
    gd->ticW = (uint16_t)(MATH_CLAMP(ticks_w, 0.0f, period) + 0.5f);
    pwm_set_compare(
        &gd->pd, gd->ticU, gd->ticV, gd->ticW);
    gd->sector = pwm_sector(gd->ticU, gd->ticV, gd->ticW);
}

static void gd_read_sector_sample(const tGateDrv *gd, float is[3],
                                  bool fresh_current, uint8_t sector) {
    (void)sector; // 双分流配置使用固定通道。
    float corrected[3];
    const float *current = gd->sp.cur;
    if (fresh_current &&
        gd->sp.handle->ops->get_cur_raw(gd->sp.handle->dev, corrected)) {
        for (unsigned i = 0; i < 3; ++i)
            corrected[i] -= gd->sp.cur_zero[i];
        current = corrected;
    }

#if GD_CURRENT_SAMPLING == GD_SAMPLE_ABC
    if (sector == 1 || sector == 6) {
        // 最短相=W
        is[0] = current[1] + current[2];
        is[1] = -current[1];
        is[2] = -current[2];
    } else if (sector == 2 || sector == 3) {
        // 最短相=U
        is[0] = -current[0];
        is[1] = current[0] + current[2];
        is[2] = -current[2];
    } else if (sector == 4 || sector == 5) {
        // 最短相=V
        is[0] = -current[0];
        is[1] = -current[1];
        is[2] = current[0] + current[1];
    } else {
        // sector 0/7: 零矢量
        is[0] = current[0];
        is[1] = current[1];
        is[2] = current[2];
    }
#elif GD_CURRENT_SAMPLING == GD_SAMPLE_UV
    is[0] = current[0];
    is[1] = current[1];
    is[2] = -(is[0] + is[1]);
#elif GD_CURRENT_SAMPLING == GD_SAMPLE_UW
    is[0] = current[0];
    is[2] = current[2];
    is[1] = -(is[0] + is[2]);
#elif GD_CURRENT_SAMPLING == GD_SAMPLE_VW
    is[1] = current[1];
    is[2] = current[2];
    is[0] = -(is[1] + is[2]);
#else
#error "Invalid GD_CURRENT_SAMPLING"
#endif
}

void gd_read_sample(const tGateDrv *gd, float is[3], float *vbus, bool fresh_current) {
    gd_read_sector_sample(gd, is, fresh_current, gd->sector);
    *vbus = gd->Vbus;
}

void gd_read_completed_sample(const tGateDrv *gd, float is[3], float *vbus, uint8_t sector) {
    gd_read_sector_sample(gd, is, true, sector);
    *vbus = gd->Vbus;
    (void)gd->sp.handle->ops->get_vt(gd->sp.handle->dev, vbus, NULL);
}
