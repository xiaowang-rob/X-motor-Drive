// Host sensitivity study. Kt/J and friction are hypotheses, not identified values.
#include "control/mc_controller.h"
#include "control/mc_motion.h"
#include "sensor/mc_sensor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void trial(float kp,float ki,float gain) {
    tParameter p={.vlkp=kp,.vlki=ki,.motor_rated_current=5,.velocity_limit=500};
    tMotorTiming t={.dt=.00005f,.medium_div=10};
    tCmdCfg cfg={.mode=MOTOR_SPEED_MODE,.speed_current_cap=2,.acceleration_cap=180.f/14};
    tCtrl c;
    tMcMotion m;
    tMcSensor s={.encoder_enabled=true,.polepairs=14};
    ctrl_configure(&c,&p,&t,&cfg);
    motion_begin(&m,&cfg,&p,&s.rotor,&t);
    motion_accept(&m,&(tCmdValue){.mode=MOTOR_SPEED_MODE,.value.vel=75.f/14},&p);
    double x=0,v=0,current=0,peak=0,imax=0,minload=100,tail=0;
    int start=-1;
    for(int i=0;i<56000;i++){
        double tick=6.283185307179586/16384;
        int code=(int)round(x/tick);
        sensor_feedback(&s,&(tMcSample){.angle_timed=true,.angle_valid=true,
            .angle_time_us=50*i,.angle=(code&16383)*tick});
        if(i%10==0){
            motion_step(&m);
            ctrl_velocity_step(&c,&m.ref,&s.rotor);
            assert(isfinite(c.qref) && fabsf(c.qref)<=2);
            imax=fmax(imax,fabs(c.qref));
        }
        // 0.5 ms current lag, 0.7 A breakaway, 0.4 A sliding friction.
        current+=.09516*(c.qref-current);
        double force=current-((i>=30000 && i<40000)?.35:0)-.01*v;
        if(v!=0 || fabs(force)>.7){
            double next=v+gain*.00005*(force-copysign(.4,v?v:force));
            v=next*v<0?0:next;
        }
        x+=v*.00005;
        if(v>.1 && start<0) start=i/20;
        peak=fmax(peak,v);
        if(i>=30000 && i<40000) minload=fmin(minload,v);
        if(i>=52000) tail+=v/4000;
    }
    printf("%.2f %.2f %g %d %.2f %.2f %.2f %.3f\n",kp,ki,gain,start,peak,minload,tail,imax);
}

// Compare setpoint weighting with identical integral gain and actuator limits.
// No friction in this case. Speed feedback lag approximates the PLL at low frequency.
static void disturbances(float gain, float beta) {
    tPI pi;
    pi_init(&pi,.1f,2.f,.0005f,-2,2);
    float speed=0, fb=0, iq=0, peak=0, dip=0, unload=0, reverse=0;
    int rise=-1, rev=-1;
    for(int i=0;i<8000;i++){
        float ref=i<6000 ? 10 : -10;
        float load=i>=2000 && i<4000 ? 1.f : 0;
        float cmd;
        if(beta==1) cmd=pi_update(&pi,ref,fb);
        else {
            float p=pi.kp*(beta*ref-fb), delta=pi.ki_dt*(ref-fb);
            float lo=fmaxf(-2,-2-p), hi=fminf(2,2-p);
            pi.integral+=delta>0 ? fminf(delta,fmaxf(0,hi-pi.integral))
                                 : fmaxf(delta,fminf(0,lo-pi.integral));
            cmd=fminf(2,fmaxf(-2,p+pi.integral));
        }
        assert(isfinite(cmd) && fabsf(cmd)<=2);
        iq+=.63212f*(cmd-iq);
        speed+=gain*.0005f*(iq-load-.01f*speed);
        fb+=.10063f*(speed-fb);
        if(i<2000){
            if(speed>=9 && rise<0) rise=i+1;
            peak=fmaxf(peak,speed);
        } else if(i<4000) dip=fmaxf(dip,10-speed);
        else if(i<6000) unload=fmaxf(unload,speed-10);
        else {
            if(speed<=-9 && rev<0) rev=i-5999;
            reverse=fmaxf(reverse,-speed);
        }
    }
    assert(rise>0 && rev>0);
    printf("%g %.1f %.1f %.2f %.2f %.2f %.1f %.2f\n",gain,beta,rise*.5,peak,dip,unload,rev*.5,reverse);
}

int main(void){
    puts("kp ki Kt/J start_ms peak min_load final_mean iq_peak");
    for(int i=0;i<4;i++){
        float g=(float[]){0,100,500,2000}[i];
        trial(.05,.01,g);
        trial(.10,.08,g);
        trial(.15,.30,g);
    }
    puts("Kt/J beta t90_ms peak load_drop unload_rise reverse_ms reverse_peak");
    for(int i=0;i<3;i++){
        float gain=(float[]){100,500,2000}[i];
        disturbances(gain,1);
        disturbances(gain,.7f);
    }
    return 0;
}
