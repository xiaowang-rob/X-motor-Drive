#include "enc_manager.h"

#include "bsp_math.h"
#include "bsp_critical.h"
#include "enc_as5047.h"
#include "enc_mt6816.h"
#include "enc_mt6835.h"
#include <string.h>

// 外接编码器初始化
bool em_init(tEncManager *em, tParameter *param) {
    em_apply_calibration(em, param);

    const tEncDevHandle *handle;
    switch (param->rotor_enc) {
        case ENC_NONE:
            return true;
        case ENC_SPI:
            switch (param->enc_chip) {
                case ENC_MT6816:
                    handle = Get_EncMT6816Handle();
                    break;
                case ENC_MT6835:
                    handle = Get_EncMT6835Handle();
                    break;
                case ENC_AS5047:
                    handle = Get_EncAS5047Handle();
                    break;
                default:
                    return false;
            }
            break;
        case ENC_INT:
        case ENC_ABI:
        case ENC_SINCOS:
            /* This board currently supports only the external SPI pin route.
             * Sin/cos will use ADC2 triggered by TIM3 when enabled. */
            return false;

        default:
            return false;
    }

    em->enc_active = enc_init(&em->enc, handle, NULL);
    if (em->enc_active)
        em->active_spi_chip = param->enc_chip;
    return em->enc_active;
}

void em_loop_task(tEncManager *em) {
    if (!em->enc_active)
        return;
    enc_task(&em->enc);

    const tEncSample sample = em->enc.sample;
    uint32_t token = bsp_critical_enter();
    if (em->enc.dstate == DEV_RUNNING && sample.referenced &&
        sample.angle_kind == BSP_ANGLE_MECHANICAL && isfinite(sample.angle_rad))
        em->raw_sample = sample;
    else
        em->raw_sample.referenced = false;
    em->theta_r = MATH_ANGLE_2PI((sample.angle_rad - em->theta_offset) *
                                 (float)em->positive_drive);
    bsp_critical_exit(token);
}

void em_apply_calibration(tEncManager *em, const tParameter *param) {
    em->theta_offset = param->theta_offset;
    em->positive_drive = param->positive_dir ? 1 : -1;
    if (em->raw_sample.referenced)
        em->theta_r = MATH_ANGLE_2PI((em->raw_sample.angle_rad - em->theta_offset) *
                                     (float)em->positive_drive);
}

/* 编码器模型 θe=k*(pos-pos_origin)+b，k=s*p，s=±1。
 * 连续正反扫描分别回归，验证斜率整数残差、方向一致性和拟合 MSE。
 * 两截距按 2π 电周期圆周融合，机械 offset=pos_origin-b/(s*p)。
 * 正反扫描共用连续的电角轨迹，避免回零时跳转到另一磁极。
 * 删除反向 π 跳变判极性：精确反向场的启动方向不唯一，不能用于判零偏。
 * 先以 0.1% 起、0.1% 步长在角度 0 自适应，首次超过目标后回退前一点并锁定，
 * 再固定该占空比正反扫描。开环拖动电流随速度/负载变化，外部须独立限流。
 * 要求低速同步跟随；负载/齿槽导致的滞后仍需台架检查。
 */
void enc_cal_init(tEncCal_ctx *c, tEncCal_cfg cfg) {
    memset(c, 0, sizeof(*c));
    c->cfg = cfg;
    if (!tune_adapt_valid(&cfg.adapt) || !cfg.align_ticks ||
        cfg.timeout_ticks <= cfg.align_ticks || !tune_positive(cfg.delta_e) ||
        !tune_positive(cfg.sample_step_e) || cfg.delta_e > cfg.sample_step_e ||
        !tune_positive(cfg.travel_pos) || !cfg.pole_pairs_expected ||
        !tune_positive(cfg.fit_max_mse))
        c->state = TO_DATA_INVALID;
    if (c->state == TO_RUNNING)
        c->cmd.duty = 0.001f;
}

eTuneOneState enc_cal_update(tEncCal_ctx *c, float pos, float id) {
    if (c->state != TO_RUNNING)
        return c->state;
    if (!isfinite(pos) || !isfinite(id)) {
        c->state = TO_DATA_INVALID;
        goto stop;
    }
    if (++c->elapsed_ticks > c->cfg.timeout_ticks) {
        c->state = TO_TIMEOUT;
        goto stop;
    }
    if (c->step == 0) {
        if (++c->wait_tick < c->cfg.adapt.settle_ticks)
            return c->state;
        if (!c->duty_locked) {
            int result =
                    tune_duty_adapt(&c->cfg.adapt, id, &c->cmd.duty, &c->duty_previous);
            if (result < 0) {
                c->fit.failure = ENC_CAL_FIT_DUTY;
                c->state = TO_DATA_INVALID;
                goto stop;
            }
            c->duty_locked = result > 0;
            c->wait_tick = c->tick_cnt = 0;
            return c->state;
        }
        if (++c->tick_cnt >= c->cfg.align_ticks) {
            c->pos_origin = c->pos_start = pos;
            c->step = 1;
            c->tick_cnt = c->elapsed_ticks = 0;
        }
    } else if (c->step == 2) {
        // 保持终点角度和对齐占空比，转子稳定后再开始反扫。
        if (++c->tick_cnt >= c->cfg.align_ticks) {
            c->pos_start = pos;
            c->theta_e_raw = c->theta_e_acc;
            c->elapsed_ticks = 0;
            c->step = 3;
        }
    } else if (c->step == 1 || c->step == 3) {
        // 当前反馈配上一拍真正施加的角度，而非递增后的角度。
        if (fabsf(c->theta_e_acc - c->theta_e_raw) >= c->cfg.sample_step_e) {
            ls1d_accum(c->step == 1 ? &c->ls_fwd : &c->ls_bwd,
                       pos - c->pos_origin,
                       c->theta_e_acc);
            c->theta_e_raw = c->theta_e_acc;
        }
        if (fabsf(pos - c->pos_start) >= c->cfg.travel_pos) {
            c->pos_start = pos;
            c->elapsed_ticks = 0;
            c->tick_cnt = 0;
            c->step++;
        }
        if (c->step == 1 || c->step == 3)
            c->theta_e_acc += (c->step == 1 ? 1 : -1) * c->cfg.delta_e;
        c->cmd.theta_e = MATH_ANGLE_2PI(c->theta_e_acc);
    }
    if (c->step == 4) {
        float bf, bb;
        bool fwd_ok = ls1d_fit(&c->ls_fwd, &c->fit.slope_fwd, &bf, &c->fit.mse_fwd);
        bool bwd_ok = ls1d_fit(&c->ls_bwd, &c->fit.slope_bwd, &bb, &c->fit.mse_bwd);
        float kf = c->fit.slope_fwd;
        float kb = c->fit.slope_bwd;
        float p = c->cfg.pole_pairs_expected;
        if (!fwd_ok || !bwd_ok)
            c->fit.failure = ENC_CAL_FIT_SAMPLES;
        else if ((kf > 0) != (kb > 0))
            c->fit.failure = ENC_CAL_FIT_DIRECTION;
        else if (fabsf(fabsf(kf) - p) > 0.1f || fabsf(fabsf(kb) - p) > 0.1f)
            c->fit.failure = ENC_CAL_FIT_POLE_PAIRS;

        if (c->fit.failure != ENC_CAL_FIT_NONE) {
            c->state = c->fit.failure == ENC_CAL_FIT_POLE_PAIRS ?
                TO_DATA_IMBALANCE : TO_DATA_INVALID;
            goto stop;
        }

        // 用相同的整数斜率比较截距，避免斜率差被误判为正反扫零偏差。
        float k = kf > 0 ? p : -p;
        bf = c->ls_fwd.mean_y - k * c->ls_fwd.mean_x;
        bb = c->ls_bwd.mean_y - k * c->ls_bwd.mean_x;
        c->fit.offset_delta_e = MATH_ANGLE_PI(bb - bf);
        if (c->fit.mse_fwd > c->cfg.fit_max_mse || c->fit.mse_bwd > c->cfg.fit_max_mse)
            c->fit.failure = ENC_CAL_FIT_RESIDUAL;
        else if (fabsf(c->fit.offset_delta_e) > 0.5f)
            c->fit.failure = ENC_CAL_FIT_OFFSET;
        if (c->fit.failure != ENC_CAL_FIT_NONE) {
            c->state = TO_DATA_INVALID;
            goto stop;
        }
        c->out.pole_pairs = c->cfg.pole_pairs_expected;
        c->out.direction = kf > 0;
        float b = bf + 0.5f * c->fit.offset_delta_e;
        c->out.theta_offset = MATH_ANGLE_2PI(c->pos_origin - b / k);
        c->state = TO_DONE;
    }
stop:
    if (c->state != TO_RUNNING)
        memset(&c->cmd, 0, sizeof(c->cmd));
    return c->state;
}
