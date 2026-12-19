// Host DLL only. Units: rad, s, A. No hardware or firmware entry points.
#include "control/mc_controller.h"
#include "control/mc_motion.h"
#include "sensor/mc_sensor.h"
#include <math.h>

// Last column: actual Iq for L4/L5, simulated feedback for L6.
#ifdef _WIN32
__declspec(dllexport)
#endif
void simulate(double gain,double damping,double cog,double distortion,double friction,
              double scale,int bits,int latency,int stride,double target,int count,
              const double *map,double *out) {
    tParameter p={.vlkp=.1f,.vlki=.3f,.velocity_limit=50,.motor_rated_current=2,
                  .acceleration_limit=40,.deceleration_limit=40};
    tMotorTiming t={.dt=.00005f,.medium_div=10};
    tCmdCfg cfg={.mode=MOTOR_SPEED_MODE};
    tCtrl c;
    tMcMotion m;
    tMcSensor s={.encoder_enabled=true,.polepairs=14};
    ctrl_configure(&c,&p,&t,&cfg);
    motion_begin(&m,&cfg,&p,&s.rotor,&t);
    motion_accept(&m,&(tCmdValue){.mode=MOTOR_SPEED_MODE,.value.vel=target},&p);
    const double dt=.00005,tau=6.283185307179586, tick=tau/(1<<bits);
    double x=.43,v=0,iq=0,history[32],cmd=0;
    for(int i=0;i<32;i++) history[i]=x;
    for(int i=0;i<count*10;i++){
        history[i%32]=x;
        if(i%stride==0){
            double a=history[(i+32-latency)%32];
            a+=distortion*sin(24*a+.3);
            int code=(int)round(a/tick);
            sensor_feedback(&s,&(tMcSample){.angle_valid=true,.angle_timed=true,
                .angle_time_us=2000+(i-latency)*50,.angle_age_us=latency*50,
                .angle=(code&((1<<bits)-1))*tick});
        }
        if(i%10==0){
            motion_step(&m);
            ctrl_velocity_step(&c,&m.ref,&s.rotor);
            double u=s.rotor.theta*512/tau;
            int k=(int)u;
            double ff=map[k%512]+(u-k)*(map[(k+1)%512]-map[k%512]);
#ifdef L6
            double speed=fabs(m.ref.vel);
            double weight=fmax(0,fmin(1,fmin(speed/1.,(16.-speed)/8.)));
            ff*=weight;
#endif
            cmd=fmin(2,fmax(-2,c.qref+ff));
            *out++=s.rotor.theta; *out++=v; *out++=s.vel;
            *out++=c.qref;
#ifdef L6
            *out++=iq*(1+scale*cos(28*x));
#else
            *out++=iq;
#endif
        }
        // Equivalent q feedback gain ripple, not a full three-phase inverter.
        iq+=.09516258*(cmd-iq*(1+scale*cos(28*x)));
        double force=iq*cos(14*(s.rotor.theta-x))-damping*v
                     -cog*(sin(24*x)+.35*cos(28*x));
        double next=v+dt*gain*force;
        if(v==0 && fabs(force)<=1.4*friction) v=0;
        else v=copysign(fmax(0,fabs(next)-dt*gain*friction),next);
        x+=v*dt;
    }
}
