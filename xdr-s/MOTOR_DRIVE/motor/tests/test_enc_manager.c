// Host regression with fake SPI callbacks and a wrapping microsecond clock.
#include "enc_manager.h"
#include "bsp_math.h"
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
static void write_pwm(const tPwmFrame *frame) { assert(!frame); }

static void test_fixed_pole_residual(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        for (int bad = -1; bad <= 1; ++bad) {
            tEncCal_ctx c = {.state=TO_RUNNING, .step=4,
                .cfg={.pole_pairs_expected=14, .fit_max_mse=0.18f*0.18f}};
            for (int dir = -1; dir <= 1; dir += 2) {
                float slope = dir == bad ? 14.09f : 14.0f;
                for (int i = 0; i < 512; ++i) {
                    float x = (i + 0.5f) * MATH_2PI / 512;
                    if (dir < 0) x = MATH_2PI - x;
                    float y = sign * (14*MATH_PI + slope*(x-MATH_PI) + 0.16f*cosf(2*x));
                    enc_cal_accum(&c, dir < 0, x, y);
                }
            }
            eTuneOneState result = enc_cal_finish(&c);
            assert(result == (bad ? TO_DATA_INVALID : TO_DONE));
            assert(c.fit.failure == (bad ? ENC_CAL_FIT_RESIDUAL : ENC_CAL_FIT_NONE));
            float expected = 0.0128f + 0.09f*0.09f*MATH_PI*MATH_PI/3;
            assert(fabsf(c.fit.mse_fwd - (bad == 1 ? expected : 0.0128f)) < 0.00001f);
            assert(fabsf(c.fit.mse_bwd - (bad == -1 ? expected : 0.0128f)) < 0.00001f);
        }
    }
}

static void test_commutation(tParameter settings) {
    settings.motor_polepairs = 14;
    settings.positive_dir = true;
    settings.rotor_enc = ENC_SPI;
    settings.sensorless = SENSORLESS_NONE;
    tMotorCtrl m = {.param=settings, .mode=MOTOR_IDLE};
    tGateDrv gate = {0};
    tEncManager em = {.settings=&settings, .gate=&gate, .motor=&m,
                      .raw_sample={.referenced=true, .angle_rad=0.1f}};
    sensor_init(&m.sensor, &settings, 0.00005f);
    sensor_angle(&m.sensor, 6.2f);
    sensor_zero(&m.sensor);
    sensor_angle(&m.sensor, 0.1f);
    float pos = m.sensor.rotor.pos;
    for (int sign=1; sign>=-1; sign-=2) {
        for (int pole=0; pole<14; ++pole) {
            tEncCal_ctx *c = &em.calibration;
            *c = (tEncCal_ctx){.state=TO_RUNNING, .step=4,
                .cfg={.pole_pairs_expected=14, .fit_max_mse=0.01f},
                .pos_origin=0.365f + pole * MATH_2PI / 14};
            for (int i=0; i<64; ++i) {
                float x = i * 0.01f;
                enc_cal_accum(c, false, x, sign*14*x + 0.02f);
                enc_cal_accum(c, true, -x, -sign*14*x - 0.02f + MATH_2PI);
            }
            assert(enc_cal_finish(c)==TO_DONE);
            assert(fabsf(c->fit.offset_delta_e + 0.04f)<1e-5f);
            assert(fabsf(c->out.theta_offset - 0.365f)<2e-6f);
            em.cal.result = CAL_OK;
            gate.fault = FAULT_CURRENT_SAMPLE;
            assert(!em_cal_apply(&em));
            gate.fault = FAULT_NONE;
            m.pwm.enabled = true;
            assert(!em_cal_apply(&em));
            m.pwm.enabled = false;
            m.ripple_enabled=true;
            m.ripple_slots[0]=24;
            assert(em_cal_apply(&em));
            assert(!m.ripple_enabled && !m.ripple_slots[0]);
            assert(settings.positive_dir==(sign>0) && settings.theta_offset==m.param.theta_offset);
            sensor_angle(&m.sensor, em.theta_r);
            assert(fabsf(m.sensor.rotor.pos - sign*pos)<2e-6f);
            assert(fabsf(MATH_ANGLE_PI(m.sensor.rotor.theta_e -
                         14*(em.theta_r - sign*c->pos_origin)))<0.0001f);
        }
    }

    // The legacy full-turn offset and its normalized value must commute identically.
    for (int sign=-1; sign<=1; sign+=2) {
        settings.positive_dir = sign > 0;
        settings.theta_offset = 5.75f;
        sensor_init(&m.sensor, &settings, 0.00005f);
        em_apply_calibration(&em, &settings);
        sensor_angle(&m.sensor, em.theta_r);
        float legacy = MATH_ANGLE_2PI(sign * (0.1f - 5.75f)) * 14;
        assert(fabsf(MATH_ANGLE_PI(m.sensor.rotor.theta_e - legacy)) < 2e-5f);
        float before = m.sensor.rotor.pos;
        settings.theta_offset = fmodf(5.75f, MATH_2PI/14);
        sensor_apply_encoder(&m.sensor, &settings, false);
        sensor_angle(&m.sensor, em.theta_r);
        assert(m.sensor.rotor.pos == before);
        assert(fabsf(MATH_ANGLE_PI(m.sensor.rotor.theta_e - legacy)) < 2e-5f);
    }
    tEncCal_ctx *bad = &em.calibration;
    bad->state = TO_RUNNING;
    bad->residual[1][1].mean += 1.0f;
    assert(enc_cal_finish(bad)==TO_DATA_INVALID && bad->fit.failure==ENC_CAL_FIT_OFFSET);
    assert(!em_cal_apply(&em));
}

int main(void) {
    tParameter defaults = {
#define INIT(id, field, type, value) .field = value,
        PARAM_FIELDS(INIT)
#undef INIT
    };
    tMotorTiming timing = mc_timing_default(0.00005f);
    assert(mc_config_valid(&defaults, &timing) && em_config_valid(&defaults));
    test_commutation(defaults);
    test_fixed_pole_residual();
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
        assert(fabsf(em.theta_r-(MATH_2PI-expected)) < 1e-6f);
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
