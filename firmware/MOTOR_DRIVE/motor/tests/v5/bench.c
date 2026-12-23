// Host only. The fitted q-axis drop includes the original software compensation.
#include "mc_motor.h"
#include "bsp_math.h"
#include <assert.h>
#include <stdio.h>

uint32_t bsp_critical_enter(void) { return 0; }
void bsp_critical_exit(uint32_t key) { (void)key; }

static float slope(float x, float drive, float r, float l, float cap, float knee, float power) {
    float loss = cap * powf(fminf(fabsf(x) / knee, 1.f), power);
    return (drive - r*x - copysignf(loss, x)) / l;
}

int main(void) {
    const float dt = .00005f;
    tMotorTiming timing = mc_timing_default(dt);
    float r, l, coef, target, bus, cap, knee, power, noise, seed, uq;
    float extra_ns;
    int replay;
    while (scanf("%d%f%f%f%f%f%f%f%f%f%f%f%f", &replay, &r, &l, &coef, &target, &bus,
                 &cap, &knee, &power, &noise, &seed, &uq, &extra_ns) == 13) {
        tParameter p = {.motor_rs=r,.motor_ld=l,.motor_lq=l,.motor_rated_current=5,
                        .clbw_coef=coef,.dclbw=6283.18555f,.qclbw=6283.18555f};
        assert(motor_current_tune(&p, 20000.f));
        tCtrl c;
        ctrl_configure(&c,&p,&timing,&(tCmdCfg){.mode=MOTOR_CURRENT_MODE});
        tMcSensor sensor;
        sensor_init(&sensor,&p,dt);
        // Replay starts one tick before the command. Predictive runs start at rest.
        sensor.current_seeded=true;
        sensor.i_dq.q=seed;
        c.iq.integral=uq+c.iq.kp*seed-c.iq.ki_dt*seed;
        float x=0, prev=0, hold=0;
        for (int k=0;k<160;k++) {
            float raw=prev + (k%2 ? noise : -noise);
            if (replay) {
                int n=scanf("%f",&raw);
                assert(n==1);
            }
            sensor_current(&sensor,(float[3]){0,raw*MATH_SQRT3_2,-raw*MATH_SQRT3_2});
            tDq v=ctrl_step(&c,&(tRef){.iq=k<80 ? target : 0},sensor.i_dq,
                            bus*.85f*MATH_INSQRT3,0);
            printf("%.9g %.9g ",sensor.i_dq.q,v.q);
            if (replay) continue;
            // Sensitivity only: perturb the net drop around the original
            // compensation. No individual gate edge is simulated.
            float correction=bus*extra_ns*1e-9f/dt*fmaxf(-1.f,fminf(1.f,prev/.4f));
            prev=x;
            // First half uses previous preload. Integrate with midpoint substeps.
            for (int j=0;j<8;j++) {
                float drive=j<4 ? hold : v.q+correction;
                float mid=x+dt/16*slope(x,drive,r,l,cap,knee,power);
                x+=dt/8*slope(mid,drive,r,l,cap,knee,power);
            }
            hold=v.q+correction;
        }
        puts("");
    }
    return ferror(stdin) || !feof(stdin);
}
