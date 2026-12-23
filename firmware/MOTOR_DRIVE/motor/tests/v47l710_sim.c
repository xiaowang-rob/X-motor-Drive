// Offline position scan. Kt/J in rad/s^2/A, opposing torque in equivalent A.
#include "control/mc_controller.h"
#include "control/mc_motion.h"
#include "sensor/mc_sensor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "control/mc_ripple.h"
#include <string.h>

static void speed_trial(int gain,double cog,double dist,double drag,double speed,double kp,double ki,double origin,
                        const tRippleMap *map,int sign){
    const double dt=.00005,tick=6.283185307179586/16384;
    tParameter p={.vlkp=kp,.vlki=ki,.velocity_limit=3,.motor_rated_current=2,
                  .acceleration_limit=12.857f,.deceleration_limit=12.857f};
    tMotorTiming t={.dt=dt,.medium_div=10};
    tCmdCfg cfg={.mode=MOTOR_SPEED_MODE};
    tCtrl c;
    tMcMotion m;
    tMcSensor s={.encoder_enabled=true,.polepairs=14};
    ctrl_configure(&c,&p,&t,&cfg);
    motion_begin(&m,&cfg,&p,&s.rotor,&t);
    motion_accept(&m,&(tCmdValue){.mode=MOTOR_SPEED_MODE,.value.vel=speed},&p);
    double x=origin,v=0,iq=0,sum=0,sq=0,amps=0,amps2=0,minimum=1e9;
    int n=40000;
    double peak=0,maxvel=0;
    float weight=0;
    for(int k=0;k<n+20000;k++){
        int code=(int)round((x+dist*sin(24*x+.3))/tick);
        sensor_feedback(&s,&(tMcSample){.angle_valid=true,.angle_timed=true,
                        .angle_time_us=k*50,.angle=(code&16383)*tick});
        if(k%10==0) motion_step(&m);
        if(k%10==4){
            c.ripple_ff=sign*ripple_step(map,s.rotor.theta,m.ref.vel,dt*10,&weight);
            ctrl_velocity_step(&c,&m.ref,&s.rotor);
            assert(isfinite(c.qref) && fabs(c.qref)<=2);
        }
        iq+=.09516258*(c.qref-iq);
        double force=iq*cos(14*(s.rotor.theta-x))-cog*ripple_current(map,x,1)-.01*v;
        double next=v+dt*gain*force;
        v=(v==0 && fabs(force)<=1.4*drag)?0:
            copysign(fmax(0,fabs(next)-dt*gain*drag),next);
        x+=v*dt;
        peak=fmax(peak,fabs(iq));
        maxvel=fmax(maxvel,fabs(s.vel));
        if(k>=20000){
            sum+=v; sq+=v*v; amps+=iq; amps2+=iq*iq;
            minimum=fmin(minimum,speed>0?v:-v);
        }
    }
    printf("%d,%g,%g,%g,%g,%g,%g,%d,%g,%g,%g,%g,%g,%g\n",gain,cog,drag,speed,kp,ki,origin,sign,sum/n,
           sqrt(fmax(0,sq/n-sum/n*sum/n)),sqrt(fmax(0,amps2/n-amps/n*amps/n)),minimum,maxvel,peak);
}
int main(void){
    tRippleTerm h[4];
    tRippleMap map;
    unsigned count;
    if(scanf("%u",&count)!=1 || !count || count>4) return 1;
    for(unsigned i=0;i<count;i++)
        if(scanf("%hu%f%f",&h[i].order,&h[i].cosine,&h[i].sine)!=3) return 1;
    if(!ripple_build(&map,h,count)) return 1;
    puts("gain,cog,drag,speed,kp,ki,origin,on,mean,std,iqstd,minvel,maxvel,peak");
    int gain;
    double cog,drag,speed,kp,ki,origin;
    while(scanf("%d%lf%lf%lf%lf%lf%lf",&gain,&cog,&drag,&speed,&kp,&ki,&origin)==7)
        for(int on=0;on<=1;on++)
            speed_trial(gain,cog,0,drag,speed,kp,ki,origin,&map,on);
}
