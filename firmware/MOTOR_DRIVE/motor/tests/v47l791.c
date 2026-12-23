// Offline short probe, forward two steps then reverse one. No board access.
#include "control/mc_controller.h"
#include "control/mc_motion.h"
#include "sensor/mc_sensor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(int argc,char **argv) {
    int extended=argc>2;
    int span=argc>3?7:2;
    int interval=1,delay=0,cascade=0,trace=0;
    double noise=0,lag=.5,vp=.15,vi=2;
    double filter=.15,accel=80;
    if(argc==5 && sscanf(argv[4],"%lf,%lf",&filter,&accel)!=2) return 2;
    if(argc==5) span=2;
    int div=argc>1?512:128;
    const double tau=6.283185307179586, tick=tau/16384,dt=.00005;
    int gain,h;
    double drag,amp,kp,ki,kd;
    if(!extended) puts("gain,h,drag,amp,kp,ki,kd,step,ok,ms,pos,iq,over,peak,vmax,drift");
    while(scanf("%d%d%lf%lf%lf%lf%lf",&gain,&h,&drag,&amp,&kp,&ki,&kd)==7){
        if(extended && scanf("%d%d%d%d%lf%lf%lf%lf",&interval,&delay,&cascade,&trace,&noise,&lag,&vp,&vi)!=8) return 2;
        assert(delay>=0 && delay<128 && interval>0);
        if(extended) div=trace==2?128:512;
        unsigned rng=917;
        double history[128]={0},alpha=1-exp(-.05/lag);
        int code=0;
        unsigned stamp=0;
        tParameter p={.pos_pidmode=cascade?POS_PID_PVC:POS_PID_PC,.vlkp=vp,.vlki=vi,.plkp=kp,.plki=ki,.plkd=kd,.plalpha=filter,
            .velocity_limit=3,.motor_rated_current=2,.acceleration_limit=accel,.deceleration_limit=accel};
        tMotorTiming t={.dt=dt,.medium_div=10};
        tCmdCfg cfg={.mode=MOTOR_POSITION_MODE};
        tCtrl c;
        tMcMotion m;
        tMcSensor s={.encoder_enabled=true,.polepairs=14,.speed_mode=cascade==2};
        double x=0,v=0,iq=0;
        unsigned time=0;
        ctrl_configure(&c,&p,&t,&cfg);
        motion_begin(&m,&cfg,&p,&s.rotor,&t);
        for(int j=1;j<2*span;j++){
            double target=tau*(j<=span?j:2*span-j)/div;
            motion_accept(&m,&(tCmdValue){.mode=MOTOR_POSITION_MODE,.value.position.pos=target},&p);
            double peak=0,vmax=0,over=0,pos=0,mean=0,first=0;
            // Match the bench report's last 100 samples at 1 kHz in hold mode.
            double tail[100]={0}, total=0;
            int stable=0,k=0;
            int trip=0;
            for(;k<17000;k++,time+=50){
                if(!trace && (argc!=5 || k>=14000) && stable>=2000 && k%20==0) break;
                unsigned n=time/50;
                history[n%128]=x;
                if(n%interval==0){
                    rng=1664525u*rng+1013904223u;
                    double jitter=noise*3.464101615*((rng>>8)/16777216.-.5);
                    code=(int)round(history[(n-delay)%128]/tick+jitter);
                    stamp=time-delay*50u;
                }
                sensor_feedback(&s,&(tMcSample){.angle_valid=true,.angle_timed=true,
                    .angle_time_us=stamp,.angle_age_us=time-stamp,.angle=(code&16383)*tick});
                if(k%10==0) motion_step(&m);
                if(k%10==3) ctrl_position_step(&c,&m.ref,&s.rotor);
                if(k%10==4) ctrl_velocity_step(&c,&m.ref,&s.rotor);
                assert(isfinite(c.qref) && fabs(c.qref)<=2 && fabs(c.pos.integral)<=3);
                peak=fmax(peak,fabs(c.qref));
                vmax=fmax(vmax,fabs(s.vel));
                over=fmax(over,(j>span?-1:1)*(x-target));
                iq+=alpha*(c.qref-iq);
                if(argc==5 && k%20==0){
                    int slot=k/20%100;
                    total+=iq-tail[slot];
                    tail[slot]=iq;
                }
                if(trace && k%20==0) printf("%.7g %.7g %.7g ",s.rotor.pos,s.vel,iq);
                if(fabs(x)>=.16 || vmax*14>=150){trip=1;break;}
                if(k>=1200 && fabs(s.rotor.pos-target)<=tau/(div>128?2880:720) && fabs(s.vel)<=.15)
                    stable++;
                else { stable=0; first=0; }
                if(stable==1) first=iq;
                if(k>=16000){pos+=x/1000;mean+=iq/1000;}
                double force=iq*cos(14*(s.rotor.theta-x))-amp*sin(h*x)-.01*v;
                double next=v+dt*gain*force;
                v=(v==0 && fabs(force)<=1.4*drag)?0:
                    copysign(fmax(0,fabs(next)-dt*gain*drag),next);
                x+=v*dt;
            }
            if(trace){ puts("end"); break; }
            if(extended) printf("%d,%d,%d,%g,%g,%g,%g,",interval,delay,cascade,noise,lag,vp,vi);
            printf("%d,%d,%g,%g,%g,%g,%g,%d,%d,%g,%g,%g,%g,%g,%g,%g\n",
                   gain,h,drag,amp,kp,ki,kd,j,trip?-1:stable>=2000,k*.05,
                   (k==17000?pos:x)*360/tau,argc==5?total/100:(k==17000?mean:iq),over*360/tau,peak,vmax,iq-first);
            if(trip || stable<2000 || vmax*14>=150) break;
        }
    }
}
