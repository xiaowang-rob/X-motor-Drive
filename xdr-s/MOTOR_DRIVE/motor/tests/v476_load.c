// Offline only. Mechanical torque is expressed in equivalent q-axis amperes.
#include "control/mc_controller.h"
#include "control/mc_motion.h"
#include "sensor/mc_sensor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

enum load { FREE, CONSTANT, FAN, STEP, LOCK };
static const char *names[]={"free","constant","fan","step","lock"};

static void run(enum load kind, double gain, float kp, float ki, int slow, int noisy) {
    tParameter p={.vlkp=kp,.vlki=ki,.motor_rated_current=5,.velocity_limit=50,
                  .acceleration_limit=100,.deceleration_limit=100};
    tMotorTiming t={.dt=.00005f,.medium_div=10};
    tCmdCfg cfg={.mode=MOTOR_SPEED_MODE,.speed_current_cap=2};
    tMcMotion m;
    tCtrl c;
    tMcSensor s={.encoder_enabled=true,.polepairs=14};
    motion_begin(&m,&cfg,&p,&s.rotor,&t);
    ctrl_configure(&c,&p,&t,&cfg);
    double x=0,v=0,iq=0,delay[11]={0},tick=6.283185307179586/16384;
    double alpha=1-exp(-.00005/(slow?.002:.0005));
    double peak=0,err=0,minspeed=1e6,maxiq=0,reverse=0,tail=0;
    int clipped=0,last_bad=-1;
    unsigned seed=17;
    for(int i=0;i<140000;i++){
        if(i==0 || i==80000 || i==110000)
            motion_accept(&m,&(tCmdValue){.mode=MOTOR_SPEED_MODE,
                .value.vel=i==80000?-20:20},&p);
        delay[i%11]=x;
        if(!noisy || i%4==0){
            seed=1664525u*seed+1013904223u;
            int code=(int)round(delay[(i+(noisy?1:0))%11]/tick);
            if(noisy) code+=(int)((seed>>16)%3)-1;
            sensor_feedback(&s,&(tMcSample){.angle_valid=true,.angle_timed=true,
                .angle_time_us=1000+i*50-(noisy?500:0),.angle_age_us=noisy?500:0,
                .angle=(code&16383)*tick});
        }
        if(i%10==0){
            motion_step(&m);
            ctrl_velocity_step(&c,&m.ref,&s.rotor);
            assert(isfinite(c.qref) && fabsf(c.qref)<=2 && fabsf(c.vel.integral)<=2);
        }
        iq+=alpha*(c.qref-iq);
        double drag=kind==CONSTANT?.7:kind==STEP && i>=20000 && i<60000?1:0;
        double force=iq-.01*v-(kind==FAN?.002*v*fabs(v):0);
        // Coulomb load can hold at rest but cannot drive through zero.
        double free_v=v+.00005*gain*force;
        v=copysign(fmax(0,fabs(free_v)-.00005*gain*drag),free_v);
        if(kind==LOCK && i<60000) v=0;
        assert(isfinite(v));
        x+=.00005*v;
        maxiq=fmax(maxiq,fabs(c.qref));
        if(i<60000 && fabs(c.qref)>=1.99999) ++clipped;
        if(i>=20000 && i<60000) minspeed=fmin(minspeed,v);
        if(i>=56000 && i<60000) err+=fabs(v-20)/4000;
        if(i>=60000 && i<80000){
            peak=fmax(peak,v);
            if(fabs(v-20)>1) last_bad=i-60000;
        }
        if(i>=76000 && i<80000) tail+=fabs(v-20)/4000;
        if(i>=106000 && i<110000) reverse+=fabs(v+20)/4000;
        if(i>=136000) reverse+=fabs(v-20)/4000;
    }
    printf("%s,%.0f,%.2f,%.2f,%d,%d,%.3f,%.2f,%.3f,%.3f,%.3f,%.2f,%.3f,%.3f\n",
        names[kind],gain,kp,ki,slow,noisy,maxiq,clipped*.05,minspeed,err,peak,
        (last_bad+1)*.05,tail,reverse/2);
}

int main(void){
    puts("load,gain,kp,ki,slow,noisy,peak_A,clip_ms,min_v,load_mae,release_peak,settle_ms,tail_mae,reverse_mae");
    for(int k=FREE;k<=LOCK;k++)
    for(int g=0;g<3;g++)
    for(int a=0;a<3;a++)
    for(int b=0;b<3;b++)
    for(int j=0;j<4;j++)
        run(k,(double[]){100,500,2000}[g],(float[]){.05,.1,.15}[a],
            (float[]){.01,.08,.30}[b],j/2,j%2);
}
