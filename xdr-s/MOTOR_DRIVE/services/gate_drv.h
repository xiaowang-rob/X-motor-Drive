#ifndef __GTAE_DRV_H
#define __GTAE_DRV_H

#include "pwm.h"
#include "core/mc_types.h"
#include "sample.h"
#include "data_list.h"
#include "parameter_list.h"

typedef struct {
    tPwmDrv pd; // pwm 驱动业务
    tSample sp; // 采样业务

    bool sample_ready;
    volatile bool enable;
    uint8_t startup_pending; // Valid captures until the first usable control sample.
    bool ready, limits_valid;
    volatile eFault fault;
    float min_voltage, max_voltage, max_current, max_temp;
    float Vbus;
    float Temp;
    uint16_t pwm_arr;
    uint8_t sector;
    uint16_t ticU, ticV, ticW;
    tPwmFrame applied, sampled;
#if XDR_IQ_STEP && XDR_COMP_TRIAL
    uint8_t trial_compensation;
#endif

#if XDR_STEP_FF
    float step_ticks[3];
    bool step_active;
#endif
} tGateDrv;

static inline bool gd_startup_hold(const tGateDrv *gd) {
    return !gd->enable || gd->startup_pending != 0;
}
#if XDR_STEP_FF
void gd_step_prepare(tGateDrv *gd, unsigned variant, float iq, float sn, float cs);
#endif

float gd_modulation_limit(const tGateDrv *gd);
bool gd_init(tGateDrv *gd);
bool gd_limits_valid(const tParameter *p);
void gd_configure(tGateDrv *gd, const tParameter *p);
void gd_loop_task(tGateDrv *gd, float current);
bool gd_can_enable(const tGateDrv *gd);
void gd_trip(tGateDrv *gd, eFault fault);
bool gd_clear_fault(tGateDrv *gd);
void PM_error_Callback(eFault fault);
void gd_pwmenable(tGateDrv *gd, bool en);
// phase_current 为同一控制拍的 U/V/W 相电流，NULL 禁止死区补偿。
tPwmFrame gd_prepare_voltage(const tGateDrv *gd, const tPwm *out, const float phase_current[3]);
void gd_commit_pwm(tGateDrv *gd, const tPwmFrame *frame);
bool gd_arm_current(tGateDrv *gd);
bool gd_capture_current(tGateDrv *gd, tCurrentFrame frame);
void gd_read_sample(const tGateDrv *gd, float is[3], float *vbus);
void gd_read_completed_sample(const tGateDrv *gd, float is[3], float *vbus);
#endif
