#include "enc_manager.h"

#include "bsp_math.h"
#include "enc_as5047.h"
#include "enc_mt6816.h"
#include "enc_mt6835.h"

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
    // TODO:这里处理不同编码器角度
    enc_task(&em->enc);
    em->theta_r = em->enc.sample.angle_rad;
    em->theta_r = (em->theta_r - em->theta_offset) * em->positive_drive;
    // 这里的角度直接处理到 0-2pi
    em->theta_r=MATH_ANGLE_2PI(em->theta_r);
}
