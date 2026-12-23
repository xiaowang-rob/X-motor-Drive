// Host regression with fake SPI callbacks and a wrapping microsecond clock.
#include "enc_manager.h"
#include "enc_sincos_cal.h"
#include "bsp_math.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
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

// Signal phase may track an electrical cycle without referencing a mechanical turn.
// Exercise the bidirectional fit in signal radians, never using the old motor's poles.
static void test_pole_report(void) {
    for (int sign=-1;sign<=1;sign+=2) {
        for (int back=3;back<=4;++back) {
            tEncCal_ctx c={.state=TO_RUNNING,.step=4,
                .cfg={.pole_pairs_expected=14,.fit_max_mse=.0324f}};
            for (int i=0;i<300;++i) {
                float x=i*.02f;
                enc_cal_accum(&c,false,x,sign*3*x);
                enc_cal_accum(&c,true,-x,-sign*back*x);
            }
            assert(enc_cal_finish(&c)==TO_DATA_IMBALANCE);
            assert(c.fit.fitted_ratio==(back==3 ? 3 : 0));
            assert(c.out.pole_pairs==0);
        }
    }
}

static void test_sc_phase_fit(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        tScCal sc = {0};
        tSinCosEncCfg cfg = {0};
        for (int i = 0; i < 2500; i++) {
            float t = sign * i * 0.08f;
            sc_cal_step(&sc, 1280 + 640*sinf(t+0.06f), 1275 + 705*cosf(t), &cfg);
        }
        assert(sc.stage == SC_READY);
        for (int ratio = 1; ratio <= 3; ++ratio) {
            tEncCal_ctx c = {.state=TO_RUNNING, .step=4,
                .cfg={.pole_pairs_expected=7, .multiple_periods=true, .fit_max_mse=0.01f}};
            float position = 0, previous = 0;
            for (int i = 0; i <= 2400; ++i) {
                bool reverse = i > 1200;
                float field = (reverse ? 2400-i : i) * 0.02f;
                float t = 6.25f + sign * (field / ratio + (reverse ? 0.04f : -0.04f));
                float x,y;
                assert(enc_sincos_vector(&cfg, 1280 + 640*sinf(t+0.06f),
                                          1275 + 705*cosf(t), &x,&y));
                float phase = atan2f(y,x);
                if (!i) c.pos_origin = phase;
                else position += MATH_ANGLE_PI(phase-previous);
                previous = phase;
                enc_cal_accum(&c,reverse,position,field);
            }
            if (ratio == 1) {
                assert(enc_cal_finish(&c) == TO_DONE);
                assert(c.out.direction == (sign > 0));
                assert(fabsf(MATH_ANGLE_PI(7*c.out.theta_offset-6.25f)) < 0.004f);
            } else {
                assert(enc_cal_finish(&c) == TO_DATA_IMBALANCE);
                assert(c.fit.fitted_ratio == ratio);
            }
        }
    }
}

static void test_sc_auto(void) {
    for (int mode=0; mode<7; ++mode) {
        tScCal shape;
        tScSweep s;
        em_sc_begin(&s,&shape,1);
        int sign = mode == 1 ? -1 : 1;
        float field=0;
        for (int tick=0; tick<12500 && !s.released; ++tick) {
            tEncCal_ctx *c=&s.sweep;
            float t=6.25f + sign*field*(mode==5 ? 2 : 1);
            uint16_t a=1280+640*sinf(t+0.06f), b=1275+705*cosf(t);
            if (mode==4 && s.tracking) a=4095;
            em_sc_step(&s,a,b,1.f,tick<3,mode!=3 || tick<400);
            if (tick<3) assert(!c->cmd.theta_e);
            if (mode!=2 && !(mode==6 && s.tracking))
                field += MATH_ANGLE_PI(c->cmd.theta_e-field);
        }
        assert(s.released && !s.sweep.cmd.theta_e);
        assert(em_sc_finish(&s,false)==TO_DATA_INVALID);
        eTuneOneState result=em_sc_finish(&s,true);
        if (mode<=1) {
            assert(result==TO_DONE && s.sweep.out.direction==(sign>0));
            assert(fabsf(MATH_ANGLE_PI(s.sweep.out.theta_offset-6.25f))<0.01f);
            printf("sc direction=%d ticks=%u offset=%.5f rms=%.5f\n",
                   sign,(unsigned)s.ticks,s.sweep.out.theta_offset,shape.rms);
        } else if (mode==2 || mode==6) {
            assert(result==TO_TIMEOUT);
            assert(s.ticks < (mode==2 ? 1000U : 6500U));
        }
        else assert(result!=TO_DONE && result!=TO_RUNNING);
    }
}

// A once-per-turn amplitude change must not bias the fit towards the poles
// closest to the starting position. Run both directions from different poles.
static void test_sc_shape_coverage(void) {
    for (int start=0; start<7; ++start) {
        tScCal shape;
        tScSweep s;
        em_sc_begin(&s, &shape, 7);
        float field = 0.f;
        for (int tick=0; tick<9000 && !s.tracking && !s.released; ++tick) {
            float rotor = (start*MATH_2PI + (start%2 ? -field : field))/7.f;
            float scale = 1.f + .05f*sinf(rotor);
            uint16_t a = lroundf(1280 + scale*640*sinf(7.f*rotor));
            uint16_t b = lroundf(1275 + 705*cosf(7.f*rotor));
            em_sc_step(&s, a, b, 1.f, false, true);
            field += MATH_ANGLE_PI(s.sweep.cmd.theta_e - field);
        }
        assert(s.tracking && shape.stage == SC_READY);
        assert(fabsf(1.f/s.fit.sin_gain - 640.f) < 3.f);
        assert(fabsf(1.f/s.fit.cos_gain - 705.f) < 3.f);
    }
}

static void test_sc_sweep_start(void) {
    tScCal shape;
    tScSweep s;
    em_sc_begin(&s, &shape, 7);
    s.sweep.step = 1; // Immediately after the initial hold.
    const unsigned settle = s.sweep.cfg.align_ticks;
    for (unsigned tick = 0; tick <= settle; ++tick) {
        float phase = -s.sweep.cmd.theta_e;
        // Begin half a signal cycle away, then catch up in the first 50 ms.
        if (tick < 50) phase -= MATH_PI * (1.f - tick/50.f);
        uint16_t a = lroundf(1280 + 640*sinf(phase));
        uint16_t b = lroundf(1275 + 705*cosf(phase));
        assert(em_sc_step(&s, a, b, .5f, false, true) == TO_RUNNING);
        assert(shape.count == (tick == settle ? 1 : 0));
        if (tick == settle)
            assert(shape.points[0][0] == a && shape.points[0][1] == b);
    }
    em_sc_begin(&s, &shape, 7);
    s.sweep.step = 1;
    assert(em_sc_step(&s, 1280, 1980, .5f, false, true) == TO_RUNNING);
    assert(em_sc_step(&s, 0, 1980, .5f, false, true) == TO_DATA_INVALID);
    assert(s.released && !shape.count);
}

static void test_sc_observation(void) {
    em_sincos_observe(1234, 2020);
    assert(sc_observation.sin_raw == 1234 && sc_observation.cos_raw == 2020);
    assert(!sc_observation.angle && !sc_observation.sin_norm && !sc_observation.cos_norm);
    for (int i = 0; i < 2400; ++i) {
        float t = i*0.084f;
        uint16_t a = 1600 + 570*sinf(t+0.19f), b = 1850 + 720*cosf(t);
        em_sincos_observe(a,b);
        assert(sc_observation.sin_raw == a && sc_observation.cos_raw == b);
        if (i < 1500) continue;
        assert(fabsf(sc_observation.sin_norm-sinf(t)) < 0.005f);
        assert(fabsf(sc_observation.cos_norm-cosf(t)) < 0.005f);
        assert(fabsf(MATH_ANGLE_PI(sc_observation.angle-t)) < 0.005f);
    }
    em_sincos_observe(4095, 520);
    assert(sc_observation.sin_raw == 4095 && sc_observation.cos_raw == 520);
    assert(!sc_observation.angle && !sc_observation.sin_norm && !sc_observation.cos_norm);
}

static void test_sc_tracking(void) {
    for (int ratio=1;ratio<=3;ratio+=2)
    for (int sign=-1;sign<=1;sign+=2) {
        tParameter p={.rotor_enc=ENC_SINCOS,.motor_polepairs=3,.sincos_ratio=ratio,.positive_dir=sign>0,
            .theta_offset=.31f,.sin_amp=600*3.3f/4095,.cos_amp=700*3.3f/4095,
            .sin_offset=1300*3.3f/4095,.cos_offset=1400*3.3f/4095};
        tMotorCtrl m={.param=p};
        tEncManager em;
        sensor_init(&m.sensor,&p,.00005f);
        assert(em_init(&em,&p,&m,NULL));
        now=995000;
        float initial=0;
        for (int i=0;i<800;++i) {
            float phase=(.93f+sign*i*.15f)/ratio;
            now=(now+1000)%1000000;
            em_sincos_sample(&em,lroundf(1300+600*sinf(phase)),lroundf(1400+700*cosf(phase)),now);
            assert(em_feedback_ready(&em));
            tMcSample s={0};
            em_read_sample(&em,&s);
            sensor_feedback(&m.sensor,&s);
            if (!i) initial=m.sensor.rotor.pos;
            assert(fabsf(m.sensor.rotor.pos-initial-i*.05f)<.002f);
            assert(fabsf(MATH_ANGLE_PI(m.sensor.rotor.theta_e-i*.15f))<.003f*ratio);
        }
        assert(fabsf(m.sensor.rotor.vel_e-150)<2);
        now+=2001;
        assert(!em_feedback_ready(&em));
        assert(!strcmp(em_feedback_error(&em),"STALE"));
        em_sincos_sample(&em,1300,2100,now);
        assert(!strcmp(em_feedback_error(&em),"SC_GAP"));
        em_sincos_sample(&em,1300,2100,now+=1000);
        assert(em_feedback_ready(&em));
        em_sincos_sample(&em,1300,700,now+=1000);
        assert(!strcmp(em_feedback_error(&em),"SC_JUMP"));
        em_sincos_sample(&em,1300,1400,now+=1000);
        assert(!strcmp(em_feedback_error(&em),"SC_NORM"));
        em_sincos_sample(&em,1300,2100,now-2001);
        assert(!strcmp(em_feedback_error(&em),"SC_AGE"));
        em_sincos_sample(&em,4095,1400,now);
        assert(!strcmp(em_feedback_error(&em),"SC_RAIL"));
        assert(!em_feedback_ready(&em));
    }
}

static void sc_feed(tEncManager *em, float phase, unsigned dt) {
    now=(now+dt)%1000000;
    em_sincos_sample(em,lroundf(1300+640*sinf(phase)),lroundf(1300+640*cosf(phase)),now);
}

static void test_sc_fast(void) {
    tParameter p={.rotor_enc=ENC_SINCOS,.motor_polepairs=7,.sincos_ratio=1,
        .positive_dir=true,.sin_amp=640*3.3f/4095,.cos_amp=640*3.3f/4095,.sincos_fl=.4f,
        .sin_offset=1300*3.3f/4095,.cos_offset=1300*3.3f/4095};
    for (int sign=-1;sign<=1;sign+=2) {
        tMotorCtrl m={.param=p};
        tEncManager em;
        sensor_init(&m.sensor,&p,.00005f);
        m.sensor.speed_mode=sign>0;
        assert(em_init(&em,&p,&m,NULL));
        const float w = sign*3000.f/60.f*MATH_2PI*7;
        sc_feed(&em,.5f,1000);
        sc_feed(&em,.5f+w*.001f,1000);
        assert(!strcmp(em_feedback_error(&em),"SC_JUMP"));
        assert(em.sc_dt_us==1000 && fabsf(em.sc_delta-w*.001f)<.003f);

        assert(em_init(&em,&p,&m,NULL) && em_sc_tracking(&em));
        em.sc_fast=true;
        now=999500;
        double travel=0;
        float initial=0;
        for (int i=0;i<=3200;++i) {
            // 0 to 3000 rpm in 10 ms, sixfold stress, then decelerate.
            float scale=i<100 ? i*.01f : i<1300 ? 1.f : i<1500 ? 1.f+(i-1300)*.025f :
                        i<2800 ? 6.f : i<3100 ? (3100-i)*.02f : 0.f;
            travel+=w*scale*.0001;
            sc_feed(&em,(float)remainder(.5+travel,6.283185307179586),100);
            assert(em_feedback_ready(&em));
            for (unsigned age=75;age<=125;age+=50) {
                uint32_t ts=now;
                now=(ts+age)%1000000;
                tMcSample sample={0};
                em_read_sample(&em,&sample);
                assert(sample.angle_valid && sample.angle_age_us==age);
                sensor_feedback(&m.sensor,&sample);
                now=ts;
            }
            if (!i) initial=m.sensor.rotor.pos;
            assert(fabs(m.sensor.rotor.pos-initial-travel/7)<.003);
            if (i==1200 || i==2700) assert(fabsf(m.sensor.rotor.vel_e-w*scale)<3.f);
        }
        sc_feed(&em,em.sc_phase+sign*1.8f,100);
        assert(!strcmp(em_feedback_error(&em),"SC_JUMP") && em.sc_dt_us==100);
        sc_feed(&em,.5f,100);
        sc_feed(&em,.5f,200);
        assert(!strcmp(em_feedback_error(&em),"SC_GAP"));
        sc_feed(&em,.5f,100);
        now+=200;
        assert(!strcmp(em_feedback_error(&em),"STALE"));
        em_sincos_sample(&em,4095,1300,now);
        assert(!strcmp(em_feedback_error(&em),"SC_RAIL"));
    }
}

static void test_sc_filter(void) {
    tParameter p={.rotor_enc=ENC_SINCOS,.motor_polepairs=7,.sincos_ratio=1,
        .sin_amp=640*3.3f/4095,.cos_amp=640*3.3f/4095,.sincos_fl=.6f,
        .sin_offset=1300*3.3f/4095,.cos_offset=1300*3.3f/4095};
    tMotorCtrl m={.param=p};
    tEncManager em;
    sensor_init(&m.sensor,&p,.00005f);
    assert(em_init(&em,&p,&m,NULL));
    float raw=0,filtered=0;
    now=0;
    for (int i=0;i<500;++i) {
        int a=1300+(i%2 ? 2 : -2);
        em_sincos_sample(&em,a,1940,now+=1000);
        assert(em_feedback_ready(&em));
        assert(sc_observation.sin_raw==a);
        raw+=fabsf(MATH_ANGLE_PI(sc_observation.angle));
        filtered+=fabsf(MATH_ANGLE_PI(em.raw_sample.angle_rad*7));
    }
    assert(filtered < .4f*raw);
    for (int sign=-1;sign<=1;sign+=2)
        for (int j=0;j<400;++j) {
            float phase=sign*(sign<0 ? j : j-399)*.15f;
            em_sincos_sample(&em,lroundf(1300+640*sinf(phase)),lroundf(1300+640*cosf(phase)),now+=1000);
            assert(em_feedback_ready(&em));
            assert(fabsf(MATH_ANGLE_PI(em.raw_sample.angle_rad*7-sc_observation.angle))<.002f);
        }
    em_sincos_sample(&em,0,1940,now+=1000);
    assert(!em_feedback_ready(&em));
    em_sincos_sample(&em,1302,1940,now+=1000);
    assert(fabsf(em.raw_sample.angle_rad*7-sc_observation.angle)<.00001f);
}

static void test_sc_command(int poles, int ratio, int noise) {
    tGateDrv gate = {.max_current=4,.min_voltage=12,.max_voltage=30,.max_temp=80};
    gate.sp.zero_ready = true;
    tParameter p = {.rotor_enc=ENC_SINCOS,.motor_rated_current=2,.motor_polepairs=poles,.sincos_cross=2};
    tMotorCtrl m = {.param=p,.vbus=24,.port={.can_enable=permit,.set_enable=enable,.write_pwm=write_pwm}};
    tEncManager em;
    assert(em_init(&em,&p,&m,&gate));
    em_sincos_sample(&em,1280,1980,now);
    assert(em_cal_start(&em,3)==CAL_INVALID_REQUEST);
    assert(em_cal_start(&em,1)==CAL_NOT_READY);
    m.timing.dt = .00005f;
    m.param.dclkp = .3f;
    assert(em_cal_start(&em,2)==CAL_NOT_READY);
    m.param.qclkp = .2f;
    assert(em_cal_start(&em,2)==CAL_OK);
    assert(m.enc_current.target == 2.f && m.ctrl.iref.d == 0.f);
    assert(fabsf(m.enc_current.ramp_step - .001f) < 1e-7f);
    assert(!em_sc_tracking(&em) && !em.sc_fast);
    assert(em_cal_start(&em,1)==CAL_BUSY);
    m.mode=MOTOR_OPENLOOP;
    m.pwm.enabled=true;
    float field=0;
    for (int tick=0; tick<90000 && em.cal.active; ++tick) {
        for (int j=0;j<20;++j) em_cal_tick(&em);
        now=(now+1000)%1000000;
        float angle=1.12f-field/ratio;
        float jitter = noise * (tick%2 ? 1.f : -1.f) / 700.f;
        em_sincos_sample(&em,1280+640*sinf(angle+jitter+0.06f),1275+705*cosf(angle+jitter),now);
        field+=MATH_ANGLE_PI(m.pending_value.value.openloop.value-field);
        m.sensor.i_dq.d=m.enc_current.target;
    }
    eCalibrationResult result;
    assert(em_cal_finished(&em,&result) && result==CAL_OK);
    assert(m.mode==MOTOR_IDLE && !m.pwm.enabled && em_cal_apply(&em));
    assert(!m.enc_current.target && !m.ctrl.iref.d);
    assert(p.sincos_ratio==ratio);
    assert(em_sc_tracking(&em));
    assert(m.param.sincos_fl==p.sincos_fl);
    printf("sc poles=%d ratio=%d jitter=%d weight=%.4f\n",poles,ratio,noise,p.sincos_fl);
    assert(noise ? p.sincos_fl>0 && p.sincos_fl<=.75f : p.sincos_fl==0.f);
    if (noise==1) assert(p.sincos_fl<.75f);
    assert(!p.positive_dir && fabsf(MATH_ANGLE_PI(poles*p.theta_offset-1.12f*ratio))<0.01f);
    assert(fabsf(p.sincos_cross+0.06f)<0.005f);
    m.sensor.encoder_enabled=true;
    assert(!em_feedback_ready(&em));
    now=(now+1000)%1000000;
    em_sincos_sample(&em,1318,1980,now);
    assert(em_feedback_ready(&em));
    assert(em_init(&em,&p,&m,&gate));
    em_sincos_sample(&em,1318,1980,now);
    assert(em_feedback_ready(&em));
    assert(fabsf(sc_observation.cos_norm-1)<0.01f);
    float previous=p.sincos_cross;
    assert(em_cal_start(&em,1)==CAL_OK);
    assert(m.enc_current.target == 1.f && m.ctrl.iref.d == 0.f);
    for(int j=0;j<100;++j) em_cal_tick(&em);
    assert(em_cal_finished(&em,&result) && result==CAL_ENCODER_SIGNAL);
    assert(!em_cal_apply(&em) && p.sincos_cross==previous && m.mode==MOTOR_IDLE);
}

int main(void) {
    test_sc_observation();
    test_sc_filter();
    test_sc_command(3,1,0);
    test_sc_command(7,1,1);
    test_sc_command(7,1,3);
    test_sc_command(7,7,0);
    test_sc_command(14,2,0);
    test_sc_command(3,3,0);
    test_sc_command(16,1,0);
    test_sc_command(17,1,0);
    test_sc_shape_coverage();
    test_sc_sweep_start();
    test_sc_tracking();
    test_sc_fast();
    test_sc_auto();
    test_sc_phase_fit();
    test_pole_report();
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
        motor.param.dclkp = motor.param.qclkp = .15f;
        assert(em_cal_start(&em, 1) == CAL_OK);
        assert(em.cal.active && motor.mode == MOTOR_STARTING);
        assert(motor.enc_current.target == 1.f);
        assert(em_cal_start(&em, 1) == CAL_BUSY);
        motor.sensor.is[0] = 1.1f;
        em_cal_tick(&em);
        assert(em.cal.active && gate.fault == FAULT_NONE);
        now += ENC_MAX_AGE_US + 1;
        em_cal_tick(&em);
        eCalibrationResult result;
        assert(em_cal_finished(&em, &result) && result == CAL_ENCODER_SIGNAL);
        assert(!em_cal_apply(&em) && motor.mode == MOTOR_IDLE);
        assert(motor.sensor.current_alpha == motor.param.cfalpha);
        assert(!em_feedback_ready(&em));
    }
    motor.param.rotor_enc = ENC_SINCOS;
    assert(em_config_valid(&motor.param));
    assert(em_init(&em,&motor.param,&motor,NULL));
    assert(!em.enc_active && !em.raw_sample.referenced);
    assert(motor_cmd_cfg(&motor, &(tCmdCfg){.mode = MOTOR_OPENLOOP}));
    assert(motor.mode == MOTOR_STARTING);
    motor_stop(&motor);
    assert(motor.mode == MOTOR_IDLE);
    motor.sensor.encoder_enabled = true;
    assert(!em_feedback_ready(&em));
    motor.sensor.encoder_enabled = false;
    assert(!em_feedback_ready(&em));
    motor.param.rotor_enc = ENC_ABI;
    assert(!em_init(&em,&motor.param,&motor,NULL));
    puts("encoder manager regression passed");
}
