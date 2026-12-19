// Host-only L8.1. Use the existing sensor trial override, never flash this test.
#include "control/mc_controller.h"
#include "control/mc_motion.h"
#include "control/mc_ripple.h"
#include "sensor/mc_sensor.h"
#include <math.h>
#include <stdio.h>
#include <assert.h>

int main(int argc,char **argv){
    (void)argv;
    const int compare=argc>1;
    tRippleMap load;
    tRippleTerm terms[4];
    unsigned count;
    if(scanf("%u",&count)!=1 || !count || count>4) return 1;
    for(unsigned i=0;i<count;i++)
        if(scanf("%hu%f%f",&terms[i].order,&terms[i].cosine,&terms[i].sine)!=3) return 1;
    if(!ripple_build(&load,terms,count)) return 1;
    double kp,ki,gain,scale,drag,target,origin;
    int interval;
    if(compare) printf("bw,delta_rms,unload,");
    puts("kp,ki,gain,scale,drag,target,origin,interval,rmse,reverse,peak,imax,noise,load_peak,load_tail");
    while(scanf("%lf%lf%lf%lf%lf%lf%lf%d",&kp,&ki,&gain,&scale,&drag,&target,&origin,&interval)==8){
        assert(interval>0);
        double bw=0,delta=0,unload=0;
        if(compare && scanf("%lf",&bw)!=1) return 2;
        float prev_v=0,estimate=0;
        const double dt=.00005,tau=6.283185307179586,tick=tau/16384;
        tParameter p={.vlkp=kp,.vlki=ki,.velocity_limit=3,.motor_rated_current=2,
                      .acceleration_limit=12.857f,.deceleration_limit=12.857f};
        tMotorTiming t={.dt=dt,.medium_div=10};
        tCmdCfg cfg={.mode=MOTOR_SPEED_MODE,.speed_current_cap=2.f};
        tCtrl c;
        tMcMotion m;
        tMcSensor s={.encoder_enabled=true,.polepairs=14,.speed_mode=true};
        ctrl_configure(&c,&p,&t,&cfg);
        motion_begin(&m,&cfg,&p,&s.rotor,&t);
        double x=origin,v=0,iq=0,sq=0,peak=0,imax=0,noise=0,load_peak=0,tail=0;
        unsigned rng=123,reverse=0;
        int code=0;
        for(int k=0;k<50000;k++){
            int age=k%interval;
            if(!age){
                rng=1664525u*rng+1013904223u;
                code=(int)round(x/tick+1.32*((rng>>8)/16777216.-.5));
            }
            sensor_feedback(&s,&(tMcSample){.angle_valid=true,.angle_timed=true,
                .angle_time_us=(k-age)*50,.angle_age_us=age*50,.angle=(code&16383)*tick});
            if(k<4000){
                noise+=s.vel*s.vel;
                continue;
            }
            if(k==4000) motion_accept(&m,&(tCmdValue){.mode=MOTOR_SPEED_MODE,.value.vel=target},&p);
            if(k%10==0) motion_step(&m);
            if(k%10==4){
                float previous=c.qref;
                if(bw>0){
                    // Nominal Kt/J 1500, deliberately held fixed across different plants.
                    float accel=k==4004?0:(s.vel-prev_v)/c.medium_dt;
                    prev_v=s.vel;
                    float a=bw*c.medium_dt/(1+bw*c.medium_dt);
                    estimate+=a*(previous-accel/1500.f-estimate);
                    c.ripple_ff=fminf(.2f,fmaxf(-.2f,.6f*estimate));
                }
                ctrl_velocity_step(&c,&m.ref,&s.rotor);
                if(k>=14000 && k<34000) delta+=(c.qref-previous)*(c.qref-previous);
            }
            assert(isfinite(c.qref) && fabs(c.qref)<=2);
            iq+=.09516258*(c.qref-iq);
            double theta=x-tau*floor(x/tau);
            double external=k>=34000 && k<40000?copysign(.25,target):0;
            double force=iq*cos(14*(s.rotor.theta-x))-scale*ripple_current(&load,theta,1)-.01*v-external;
            double next=v+dt*gain*force;
            v=(v==0 && fabs(force)<=1.4*drag)?0:copysign(fmax(0,fabs(next)-dt*gain*drag),next);
            x+=v*dt;
            imax=fmax(imax,fabs(c.qref));
            peak=fmax(peak,fabs(s.vel));
            if(k>=14000 && k<34000){
                sq+=(v-target)*(v-target);
                reverse+=v*target<0;
            }
            if(k>=34000 && k<40000) load_peak=fmax(load_peak,fabs(v-target));
            if(k>=40000) unload=fmax(unload,fabs(v-target));
            if(k>=38000 && k<40000) tail+=fabs(v-target);
        }
        if(compare) printf("%g,%g,%g,",bw,sqrt(delta/2000),unload);
        printf("%g,%g,%g,%g,%g,%g,%g,%d,%g,%g,%g,%g,%g,%g,%g\n",kp,ki,gain,scale,drag,target,
               origin,interval,sqrt(sq/20000),reverse/20000.,peak,imax,sqrt(noise/4000),load_peak,tail/2000);
    }
}
