#ifndef __GTAE_DRV_H
#define __GTAE_DRV_H

#include "pwm.h"
#include "sample.h"
#include "data_list.h"
#include "parameter_list.h"

typedef struct {
    uint16_t compare[3];
    uint8_t sector;
} tPwmFrame;

typedef struct {
    tPwmDrv pd; // pwm 驱动业务
    tSample sp; // 采样业务

    bool sample_ready;
    volatile bool enable;
    bool ready, limits_valid;
    volatile eFault fault;
    float min_voltage, max_voltage, max_current, max_temp;
    float Vbus;
    float Temp;
    uint16_t pwm_arr;
    uint8_t sector;
    uint16_t ticU, ticV, ticW;
    tPwmFrame applied, sampled;

} tGateDrv;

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
void gd_output(tGateDrv *gd, bool active, float Du, float Dv, float Dw,
               const float phase_current[3]);
bool gd_arm_current(tGateDrv *gd);
bool gd_capture_current(tGateDrv *gd, tCurrentFrame frame);
void gd_read_sample(const tGateDrv *gd, float is[3], float *vbus);
void gd_read_completed_sample(const tGateDrv *gd, float is[3], float *vbus);
#endif
