// Host regression with fake SPI callbacks and a wrapping microsecond clock.
#include "enc_manager.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
uint32_t bsp_critical_enter(void) { return 0; }
void bsp_critical_exit(uint32_t token) { (void)token; }
void gd_trip(tGateDrv *gd, eFault fault) { gd->fault = fault; }
static tEncSample frame;
static uint32_t now;
uint32_t bsp_time_us(void) { return now; }
uint32_t bsp_elapsed_us(uint32_t a, uint32_t b) { return (a + 1000000U - b) % 1000000U; }
static bool init(void *dev) { return true; }
static bool open_enc(void *dev, void *cfg) { return true; }
static bool read_enc(void *dev, tEncSample *out) { *out = frame; return frame.referenced; }
static const tEncoderOps ops = {.init=init,.open=open_enc,.read=read_enc};
static const tEncDevHandle handles[4] = {{&ops}, {&ops}, {&ops}, {&ops}};
const tEncDevHandle *Get_EncMT6816Handle(void) { return handles; }
const tEncDevHandle *Get_EncMT6835Handle(void) { return handles+1; }
const tEncDevHandle *Get_EncAS5047Handle(void) { return handles+2; }
const tEncDevHandle *Get_EncIntHandle(void) { return handles+3; }

static bool permit(void) { return true; }
static void enable(bool on) { assert(!on); }
static void write_pwm(const tPwm *pwm) { assert(!pwm->enabled); }

int main(void) {
    tParameter defaults = {
#define INIT(id, field, type, value) .field = value,
        PARAM_FIELDS(INIT)
#undef INIT
    };
    tMotorTiming timing = mc_timing_default(0.00005f);
    assert(mc_config_valid(&defaults, &timing) && em_config_valid(&defaults));
    defaults.rotor_enc = ENC_INT;
    defaults.enc_chip = ENC_AS5047;
    assert(!em_config_valid(&defaults));
    defaults.rotor_enc = ENC_NONE;
    assert(em_config_valid(&defaults));
    defaults.theta_offset = NAN;
    assert(!em_config_valid(&defaults));
    tMotorCtrl motor = {0};
    tEncManager em;
    motor.sensor.encoder_enabled = true;
    for (unsigned i = 0; i < 4; ++i) {
        motor.param = (tParameter){.rotor_enc=i==3 ? ENC_INT : ENC_SPI,
            .enc_chip=i%3, .positive_dir=false, .theta_offset=0.2f};
        assert(em_init(&em, &motor.param, &motor, NULL));
        assert(em.enc.handle == handles+i && !em_feedback_ready(&em));
        now = 999990;
        frame = (tEncSample){.ts_us=now,.referenced=true,.raw=i==1 ? 524289 : 4096};
        em_loop_task(&em);
        assert(em_feedback_ready(&em));
        float expected = 1.57079633f + (i==1 ? 0.000002996f : 0);
        assert(fabsf(em.raw_sample.angle_rad-expected) < 1e-6f);
        assert(fabsf(em.theta_r-(6.48318531f-expected)) < 1e-6f);
        now = 50; frame.ts_us = 40;
        em_loop_task(&em);
        assert(em.interval_us==50);
        tMcSample sample = {0};
        em_read_sample(&em,&sample);
        assert(sample.angle_valid && sample.angle_age_us==10);
        frame.errors = 1;
        for (int j=0; j<500; ++j) em_loop_task(&em);
        assert(em.enc.valid_counter==10 && sample.angle_time_us==em.clock_us);
        frame.errors = 11;
        em_loop_task(&em);
        assert(!em_feedback_ready(&em));
        for (int j=0; j<10; ++j) {
            now = frame.ts_us += 50;
            em_loop_task(&em);
        }
        assert(em_feedback_ready(&em));
        tGateDrv gate = {.max_current=4, .min_voltage=12, .max_voltage=30, .max_temp=80};
        gate.sp.zero_ready = true;
        em.gate = &gate;
        motor.port = (tMotorOps){.can_enable=permit,.set_enable=enable,.write_pwm=write_pwm};
        motor.timing.dt = 0.00005f;
        motor.vbus = 16;
        motor.param.motor_polepairs = 7;
        motor.param.motor_rated_current = 3;
        motor.param.motor_rs = 0.3f;
        motor.param.motor_ld = motor.param.motor_lq = 0.001f;
        motor.param.cfalpha = 0.4f;
        assert(em_cal_start(&em, 1, 1) == CAL_OK);
        assert(em.cal.active && motor.mode == MOTOR_STARTING);
        assert(em_cal_start(&em, 1, 1) == CAL_BUSY);
        now += ENC_MAX_AGE_US + 1;
        em_cal_tick(&em);
        eCalibrationResult result;
        assert(em_cal_finished(&em, &result) && result == CAL_ENCODER_SIGNAL);
        assert(!em_cal_apply(&em) && motor.mode == MOTOR_IDLE);
        assert(motor.sensor.current_alpha == motor.param.cfalpha);
        assert(!em_feedback_ready(&em));
    }
    motor.param.rotor_enc = ENC_SINCOS;
    assert(!em_init(&em,&motor.param,&motor,NULL));
    motor.param.rotor_enc = ENC_ABI;
    assert(!em_init(&em,&motor.param,&motor,NULL));
    puts("encoder manager regression passed");
}
