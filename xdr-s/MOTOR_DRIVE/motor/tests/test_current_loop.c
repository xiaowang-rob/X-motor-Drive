#include "mc_motor.h"
#include "bsp_math.h"
#include <assert.h>
#include <stdio.h>
#include <complex.h>

// Discrete open loop: PI, two half-interval RL transitions, one stale
// measurement, and the same first-order filter as sensor_current.
static double margin(float r, float l, float hz, const tParameter *p) {
    double a = exp(-r/(2.0*l*hz)), b = p->cfalpha;
    for (int f = 1; f < hz/2; ++f) {
        double complex z = cexp(-I*2.0*3.141592653589793*f/hz);
        double complex g = (p->qclkp + p->qclki/hz*z/(1-z)) *
            (1-a)/r*z*(1+a*z)/(1-a*a*z) * b*z/(1-(1-b)*z);
        if (cabs(g) <= 1.0)
            return 180.0 + carg(g)*180.0/3.141592653589793;
    }
    return 0;
}

uint32_t bsp_critical_enter(void) { return 0; }
void bsp_critical_exit(uint32_t key) { (void)key; }

static void run_model(float r, float l, float bus, float coef) {
    const float hz = 20000.0f;
    tMotorTiming timing = mc_timing_default(1.0f / hz);
    tParameter p = {.motor_rs=r, .motor_ld=l, .motor_lq=l, .motor_rated_current=5,
                    .clbw_coef=coef, .dclbw=fminf(2*r/l, MATH_2PI*hz/20)};
    p.qclbw=p.dclbw;
    assert(motor_current_tune(&p, hz));
    timing.modulation_limit = 0.85f;
    tCtrl c;
    ctrl_configure(&c,&p,&timing,&(tCmdCfg){.mode=MOTOR_CURRENT_MODE});
    // Sample at peak, consume one peak later. New voltage latches at valley.
    tMcSensor sensor;
    sensor_init(&sensor,&p,timing.dt);
    float decay=expf(-r/(2*l*hz)), amps=0, previous=0, applied=0;
    float peak=0;
    int rise=-1;
    for (int k=0;k<4000;k++) {
        sensor_current(&sensor,(float[3]){0,previous*MATH_SQRT3_2,-previous*MATH_SQRT3_2});
        previous=amps;
        tDq duty=ctrl_step(&c,&(tRef){.iq=1},sensor.i_dq,bus,0);
        amps=decay*amps+(1-decay)*applied/r;
        applied=duty.q*bus*MATH_INSQRT3;
        amps=decay*amps+(1-decay)*applied/r;
        peak=fmaxf(peak,amps);
        if (amps>=0.9f && rise<0) rise=k+1;
    }
    float final = amps;
    double phase = margin(r,l,hz,&p);
    assert(phase >= 45 && phase <= 180);
    assert(fabsf(amps-1) < 0.02f && rise>0 && peak <= 1.10f);
    // Force clipping with a load voltage, then remove it and check recovery.
    bool clipped = false;
    for (int k=0;k<4000;k++) {
        sensor_current(&sensor,(float[3]){0,previous*MATH_SQRT3_2,-previous*MATH_SQRT3_2});
        previous = amps;
        c.voltage_compensation_duty.q = k<100 ? 1.2f : 0;
        tDq duty = ctrl_step(&c,&(tRef){0},sensor.i_dq,bus,0);
        clipped |= c.saturated;
        assert(fabsf(duty.q) <= timing.modulation_limit+1e-5f);
        assert(fabsf(c.iq.integral) <= bus * MATH_INSQRT3 * timing.modulation_limit);
        amps=decay*amps+(1-decay)*applied/r;
        applied=duty.q*bus*MATH_INSQRT3;
        amps=decay*amps+(1-decay)*applied/r;
    }
    assert(clipped && !c.saturated && fabsf(amps)<0.02f);
    printf("PM=%.1f ", phase);
    printf("R=%.3f L=%.0fu bus=%.0f coef=%.2f t90=%d us peak=%.4f final=%.4f\n",
           r,l*1e6f,bus,coef,rise*50,peak,final);
}
static void test_vector(void) {
    tMotorTiming t = mc_timing_default(0.00005f);
    tParameter p = {.motor_rated_current=5, .dclkp=10, .qclkp=10};
    tCtrl c;
    tCmdCfg cfg = {.mode=MOTOR_CURRENT_MODE};
    ctrl_configure(&c,&p,&t,&cfg);
    tDq u=ctrl_step(&c,&(tRef){.iq=1},(tDq){-2,0},12,0);
    assert(c.saturated && fabsf(u.d/u.q-2)<1e-5f);
    u=ctrl_step(&c,&(tRef){0},(tDq){0},0,0);
    assert(!c.saturated && !u.d && !u.q);
    p.dclkp=p.qclkp=0;
    p.motor_ld=0.001f; p.motor_lq=0.002f; p.motor_psif=0.003f;
    for(int mode=CURRENT_FF_OFF; mode<=CURRENT_FF_FLUX; ++mode) {
        p.current_feedforward=mode;
        ctrl_configure(&c,&p,&t,&cfg);
        ctrl_step(&c,&(tRef){0},(tDq){1,2},16,100);
        assert(fabsf(c.voltage.d-(mode ? -0.4f:0))<1e-5f);
        assert(fabsf(c.voltage.q-(mode==CURRENT_FF_FLUX ? 0.4f : mode ? 0.1f : 0))<1e-5f);
    }
}
int main(void) {
    test_vector();
    for (int v=12;v<=30;v+=6) {
        run_model(0.05f,120e-6f,v,0.5f);
        run_model(0.5f,120e-6f,v,0.5f);
        run_model(0.5f,4e-6f,v,0.5f);
        run_model(0.5f,4e-6f,v,1.0f);
        run_model(0.5f,120e-6f,v,1.0f);
    }
}
