#include "enc_manager.h"

#include "bsp_math.h"
#include "enc_as5047.h"
#include "enc_mt6816.h"
#include "enc_mt6835.h"
#include <string.h>

// 外接编码器初始化
bool em_init(tEncManager *em, tParameter *param) {
    em->theta_offset = param->theta_offset;
    em->positive_drive = param->positive_dir ? 1 : -1;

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
    return em->enc_active;
}

void em_loop_task(tEncManager *em) {
    if (!em->enc_active)
        return;
    enc_task(&em->enc);

    const float angle = (em->enc.sample.angle_rad - em->theta_offset) *
                        (float)em->positive_drive;
    // PWM 中断会读取 theta_r，只发布归一化后的角度。
    em->theta_r = MATH_ANGLE_2PI(angle);
}

/* 编码器模型 θe=k*(pos-pos_origin)+b，k=s*p，s=±1。
 * 连续正反扫描分别回归，验证斜率整数残差、方向一致性和拟合 MSE。
 * 两截距按 2π 电周期圆周融合，机械 offset=pos_origin-b/(s*p)。
 * 正反扫描共用连续的电角轨迹，避免回零时跳转到另一磁极。
 * 删除反向 π 跳变判极性：精确反向场的启动方向不唯一，不能用于判零偏。
 * 先以 1% 起、0.1% 步长在角度 0 自适应，首次超过目标后回退前一点并锁定，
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
        c->cmd.duty = 0.01f;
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
    } else if (c->step == 1 || c->step == 2) {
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
            c->step++;
        }
        if (c->step <= 2)
            c->theta_e_acc += (c->step == 1 ? 1 : -1) * c->cfg.delta_e;
        c->cmd.theta_e = MATH_ANGLE_2PI(c->theta_e_acc);
    }
    if (c->step == 3) {
        float kf, bf, mf, kb, bb, mb;
        if (!ls1d_fit(&c->ls_fwd, &kf, &bf, &mf) ||
            !ls1d_fit(&c->ls_bwd, &kb, &bb, &mb) || mf > c->cfg.fit_max_mse ||
            mb > c->cfg.fit_max_mse || (kf > 0) != (kb > 0)) {
            c->state = TO_DATA_INVALID;
            goto stop;
        }
        float p = c->cfg.pole_pairs_expected;
        if (fabsf(fabsf(kf) - p) > 0.1f || fabsf(fabsf(kb) - p) > 0.1f) {
            c->state = TO_DATA_IMBALANCE;
            goto stop;
        }
        float delta = MATH_ANGLE_PI(bb - bf);
        if (fabsf(delta) > 0.5f) {
            c->state = TO_DATA_IMBALANCE;
            goto stop;
        }
        c->out.pole_pairs = c->cfg.pole_pairs_expected;
        c->out.direction = kf > 0;
        float k = c->out.direction ? p : -p;
        // 用已知整数斜率校正每条拟合截距，降低斜率误差造成的零偏。
        bf = c->ls_fwd.mean_y - k * c->ls_fwd.mean_x;
        bb = c->ls_bwd.mean_y - k * c->ls_bwd.mean_x;
        float b = bf + 0.5f * MATH_ANGLE_PI(bb - bf);
        c->out.theta_offset = MATH_ANGLE_2PI(c->pos_origin - b / k);
        c->state = TO_DONE;
    }
stop:
    if (c->state != TO_RUNNING)
        memset(&c->cmd, 0, sizeof(c->cmd));
    return c->state;
}
