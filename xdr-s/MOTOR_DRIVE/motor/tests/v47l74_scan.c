// Offline position scan. Kt/J in rad/s^2/A, opposing torque in equivalent A.
#include "control/mc_controller.h"
#include "control/mc_motion.h"
#include "sensor/mc_sensor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "control/mc_ripple.h"
#include <string.h>

static double order1=24,order2=28,phase1,phase2,ratio=.35;
static double disturbance(double x,double cog){
    return cog*(sin(order1*x+phase1)+ratio*cos(order2*x+phase2));
}

static void scan(int pvc,int gain,double friction,double cog,double distortion,int pass) {
    const double tau=6.283185307179586, tick=tau/16384, dt=.00005;
    tParameter p={.pos_pidmode=pvc?POS_PID_PVC:POS_PID_PC,.plkp=pvc?30:12,
        .plkd=pvc?0:.18f,.plalpha=.15f,.vlkp=.15f,.vlki=2,
        .velocity_limit=3,.motor_rated_current=2,.acceleration_limit=80,.deceleration_limit=80};
    tMotorTiming t={.dt=dt,.medium_div=10};
    tCmdCfg cfg={.mode=MOTOR_POSITION_MODE};
    tCtrl c;
    tMcMotion m;
    tMcSensor s={.encoder_enabled=true,.polepairs=14};
    double x=0,v=0,iq=0;
    unsigned time=0;
    ctrl_configure(&c,&p,&t,&cfg);
    motion_begin(&m,&cfg,&p,&s.rotor,&t);
    // Approach each index from both sides, passing index zero before reversal.
    for(int j=1;j<=257;j++){
        int index=j<=129?j:258-j;
        float target=tau*(index+(pass==2?.5:0))/128;
        motion_accept(&m,&(tCmdValue){.mode=MOTOR_POSITION_MODE,.value.position.pos=target},&p);
        double pos=0,amp=0,truth=0,err=0,velocity=0,peak=0;
        int stable=0,k=0;
        // Sample only after 50 ms continuously in tolerance, then average 50 ms.
        for(;k<(pass?16000:6000);k++,time+=50){
            if(pass && stable>=2000 && k%10==0) break;
            int code=(int)round((x+distortion*sin(24*x+.3))/tick);
            sensor_feedback(&s,&(tMcSample){.angle_valid=true,.angle_timed=true,
                .angle_time_us=time,.angle=(code&16383)*tick});
            if(k%10==0) motion_step(&m);
            if(k%10==3) ctrl_position_step(&c,&m.ref,&s.rotor);
            if(k%10==4) ctrl_velocity_step(&c,&m.ref,&s.rotor);
            assert(isfinite(c.qref) && fabs(c.qref)<=2);
            peak=fmax(peak,fabs(c.qref));
            iq+=.09516258*(c.qref-iq);
            double load=disturbance(x,cog);
            if(pass){
                if(k>=1200 && fabs(s.rotor.pos-target)<=tau/720 && fabs(s.vel)<=.15)
                    stable++;
                else {
                    stable=0;
                    pos=amp=truth=err=velocity=0;
                }
            }
            if(pass ? stable>1000 && stable<=2000 : k>=5000){
                pos+=s.rotor.pos/1000.;
                amp+=iq/1000.;
                truth+=load/1000.;
                err=fmax(err,fabs(s.rotor.pos-target));
                velocity=fmax(velocity,fabs(s.vel));
            }
            double force=iq*cos(14*(s.rotor.theta-x))-load-.01*v;
            double next=v+dt*gain*force;
            v=(v==0 && fabs(force)<=1.4*friction)?0:
                copysign(fmax(0,fabs(next)-dt*gain*friction),next);
            x+=v*dt;
        }
        if(j!=129 && pass) printf("%d,%d,%d,",pass,stable>=2000,k);
        if(j!=129) printf("%d,%d,%.3f,%.3f,%.3f,%d,%d,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f\n",
            pvc,gain,friction,cog,distortion,j<=128?1:-1,index,pos,amp,truth,err,velocity,peak);
    }
}

static void speed_trial(int gain,double cog,double dist,double drag,double speed,
                        const tRippleMap *map,int sign,int policy,int transition){
    const double dt=.00005,tick=6.283185307179586/16384;
    tParameter p={.vlkp=.10f,.vlki=.30f,.velocity_limit=3,.motor_rated_current=2,
                  .acceleration_limit=80,.deceleration_limit=80};
    tMotorTiming t={.dt=dt,.medium_div=10};
    tCmdCfg cfg={.mode=MOTOR_SPEED_MODE};
    tCtrl c;
    tMcMotion m;
    tMcSensor s={.encoder_enabled=true,.polepairs=14};
    ctrl_configure(&c,&p,&t,&cfg);
    motion_begin(&m,&cfg,&p,&s.rotor,&t);
    motion_accept(&m,&(tCmdValue){.mode=MOTOR_SPEED_MODE,.value.vel=speed},&p);
    double x=0,v=0,iq=0,sum=0,sq=0,amps=0,amps2=0,minimum=1e9;
    int n=(int)ceil(6.283185307179586/fabs(speed)/dt);
    double step=0,peak=0,stop=0;
    float weight=0;
    for(int k=0;k<(transition?120000:n+60000);k++){
        if(transition && (k==40000 || k==80000))
            motion_accept(&m,&(tCmdValue){.mode=MOTOR_SPEED_MODE,.value.vel=k==40000?-speed:0},&p);
        int code=(int)round((x+dist*sin(24*x+.3))/tick);
        sensor_feedback(&s,&(tMcSample){.angle_valid=true,.angle_timed=true,
                        .angle_time_us=k*50,.angle=(code&16383)*tick});
        if(k%10==0) motion_step(&m);
        if(k%10==4){
            float prev=c.ripple_ff;
            if(policy==0) c.ripple_ff=(sign==2?1:sign)*fminf(1,fabsf(m.ref.vel))*ripple_current(map,s.rotor.theta,m.ref.vel);
            else if(policy==2) c.ripple_ff=ripple_step(map,s.rotor.theta,m.ref.vel,dt*10,&weight);
            else {
                float target=m.ref.vel!=0?1.f:0.f;
                weight=policy==1?target:fminf(1,fmaxf(0,weight+(target?.025f:-.025f)));
                c.ripple_ff=weight*ripple_current(map,s.rotor.theta,1);
            }
            step=fmax(step,fabs(c.ripple_ff-prev));
            ctrl_velocity_step(&c,&m.ref,&s.rotor);
            assert(isfinite(c.qref) && fabs(c.qref)<=2);
        }
        iq+=.09516258*(c.qref-iq);
        double force=iq*cos(14*(s.rotor.theta-x))-disturbance(x,cog)-.01*v;
        double next=v+dt*gain*force;
        v=(v==0 && fabs(force)<=1.4*drag)?0:
            copysign(fmax(0,fabs(next)-dt*gain*drag),next);
        x+=v*dt;
        peak=fmax(peak,fabs(iq));
        if(k>=100000) stop=fmax(stop,fabs(v));
        if(k>=60000){
            sum+=v; sq+=v*v; amps+=iq; amps2+=iq*iq;
            minimum=fmin(minimum,speed>0?v:-v);
        }
    }
    if(transition){
        printf("%.6f,%.6f,%d,%.9f,%.9f,%.9f,%.9f\n",drag,speed,policy,step,peak,stop,v);
        return;
    }
    printf("%.6f,%.6f,%d,%.9f,%.9f,%.9f,%.9f\n",drag,speed,sign==2?policy:sign,sum/n,
           sqrt(fmax(0,sq/n-sum/n*sum/n)),sqrt(fmax(0,amps2/n-amps/n*amps/n)),minimum);
}

static int compare(int experiment){
    int gain,count;
    double cog,dist;
    puts(experiment==2?"drag,speed,policy,step,peak,stop,end":"drag,speed,sign,mean,std,iqstd,minimum");
    while(scanf("%d%lf%lf%lf%lf%lf%lf%lf%d",&gain,&cog,&dist,&order1,&order2,&phase1,&phase2,&ratio,&count)==9){
        tRippleTerm terms[4];
        tRippleMap map;
        if(count<1 || count>4) return 1;
        for(int i=0;i<count;i++)
            if(scanf("%hu%f%f",&terms[i].order,&terms[i].sine,&terms[i].cosine)!=3) return 1;
        if(!ripple_build(&map,terms,count)) return 1;
        for(int d=0;d<2;d++)
        for(int dir=-1;dir<=1;dir+=2)
        for(double speed=.25;speed<=(experiment==3?.25:experiment==1?.5:2);speed*=2){
            if(!experiment){
                for(int sign=-1;sign<=1;sign++)
                    speed_trial(gain,cog,dist,d?.08:.02,dir*speed,&map,sign,0,0);
            } else {
                for(int policy=experiment==3?2:0;policy<=2;policy++)
                    speed_trial(gain,cog,dist,d?.08:.02,dir*speed,&map,2,policy,experiment==2);
            }
        }
    }
    return 0;
}

int main(int argc,char **argv){
    if(argc>1 && !strcmp(argv[1],"speed")) return compare(0);
    if(argc>1 && !strcmp(argv[1],"weights")) return compare(1);
    if(argc>1 && !strcmp(argv[1],"transient")) return compare(2);
    if(argc>1 && !strcmp(argv[1],"bias")) return compare(3);
    int adaptive=argc>1;
    if(adaptive) printf("pass,valid,ticks,");
    puts("pvc,gain,friction,cog,distortion,dir,index,pos,amp,truth,err,velocity,peak");
    if(adaptive && !strcmp(argv[1],"random")){
        int gain;
        double cog,dist;
        while(scanf("%d%lf%lf%lf%lf%lf%lf%lf",&gain,&cog,&dist,&order1,&order2,&phase1,&phase2,&ratio)==8)
            for(int pass=1;pass<=2;pass++) scan(0,gain,.02,cog,dist,pass);
        return 0;
    }
    for(int mode=0;mode<(adaptive?1:2);mode++)
    for(int pass=adaptive;pass<=(adaptive?2:0);pass++)
    for(int g=0;g<3;g++)
    for(int f=0;f<3;f++){
        int gain=(int[]){100,500,2000}[g];
        double drag=(double[]){0,.02,.09}[f];
        scan(mode,gain,drag,.055,0,pass);
        scan(mode,gain,drag,.055,.006,pass);
        scan(mode,gain,drag,0,.006,pass);
    }
}
