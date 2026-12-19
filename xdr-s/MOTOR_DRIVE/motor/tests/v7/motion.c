// Host-only motion bench. All port callbacks terminate in this translation unit.
#include "mc_motor.h"
#include "../../../services/gd_modulation.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const double dt=0.00005, tau=6.283185307179586;
static tMcSample sample;
static tAb staged, applied;
static bool enabled;

uint32_t bsp_critical_enter(void) { return 0; }
void bsp_critical_exit(uint32_t token) { (void)token; }
static void read_sample(tMcSample *out) { *out=sample; }
static bool ready(void) { return true; }
static void enable(bool on) { enabled=on; }
static tPwmFrame prepare(const tPwm *out) {
    float d[3];
    assert(gd_modulate(out->voltage,out->vbus,d));
    for(int i=0;i<3;i++) assert(d[i]>=0 && d[i]<=1);
    staged=(tAb){(2*d[0]-d[1]-d[2])*out->vbus/3,
                 (d[1]-d[2])*out->vbus*MATH_INSQRT3};
    return (tPwmFrame){0};
}
static void write_pwm(const tPwmFrame *frame) { applied=frame?staged:(tAb){0}; }

typedef struct {
    double x,v,a,b; // mechanical position/speed and stationary alpha/beta currents
    double inertia,drag,cog,decay;
    int order;
} Plant;

// Friction parameters in equivalent peak amps. Static threshold = 1.4 times kinetic.
static double friction(double v,double drive,double drag,double brake,double gain_dt) {
    if(v==0 && fabs(drive)<=1.4*drag+brake) return 0;
    double next=v+gain_dt*drive;
    return copysign(fmax(0,fabs(next)-gain_dt*(drag+brake)),next);
}

static void advance(Plant *s,const tParameter *p,tAb u,double load,double brake) {
    const double h=dt/2, w=s->v*p->motor_polepairs;
    const double theta=s->x*p->motor_polepairs+w*h/2, sn=sin(theta), cs=cos(theta);
    // Frozen midstep back EMF, exact RL decay, trapezoidal torque.
    double scale=(1-s->decay)/p->motor_rs;
    double a=enabled?s->decay*s->a+scale*(u.alpha+w*p->motor_psif*sn):0;
    double b=enabled?s->decay*s->b+scale*(u.beta-w*p->motor_psif*cs):0;
    double iq=enabled?((b+s->b)*cs-(a+s->a)*sn)/2:0;
    double drive=iq-load-.01*s->v-s->cog*sin(s->order*s->x);
    double v=friction(s->v,drive,s->drag,brake,h*p->motor_ke/s->inertia);
    s->x+=h*(v+s->v)/2;
    s->v=v;
    s->a=a;
    s->b=b;
}

static void command(tMotorCtrl *m,float v) {
    assert(motor_cmd_set(m,&(tCmdValue){.mode=MOTOR_SPEED_MODE,.value.vel=v}));
}

// Host-only candidates, evaluated before the velocity slot. The estimate sees
// the previous fast tick, never the simulated shaft speed or external torque.
enum { PI_BASE, SCHEDULED_I, WEIGHTED_P, OBSERVER, FAST, SHED, DELAY, MAP, PHASE_ERROR, INVERTED };
typedef struct { float last, estimate; bool seeded; } Observer;
static void trial_step(tMotorCtrl *m,int trial,float ki,Observer *o) {
    if(!trial || m->mode!=MOTOR_SPEED_MODE || m->medium_slot!=MC_SLOT_VELOCITY) return;
    tCtrl *c=&m->ctrl;
    float v=m->sensor.rotor.vel, ref=m->motion.ref.vel, h=c->medium_dt;
    if(trial==SCHEDULED_I) {
        // Faster buildup under droop, slower integration during large excursions.
        float error=fabsf(ref-v);
        c->vel.ki_dt=ki*h*fminf(1.f,2.f/fmaxf(.001f,error));
    } else if(trial==WEIGHTED_P) {
        c->ripple_ff=-.25f*c->vel.kp*ref; // beta = 0.75, full error integrated
    } else if(trial>=OBSERVER && trial<=SHED) {
        if(o->seeded) {
            float disturbance=c->qref-(v-o->last)/(1500.f*h);
            float bw=trial==FAST?100.f:40.f;
            o->estimate+=bw*h/(1+bw*h)*(disturbance-o->estimate);
            // Trial only: decay stored effort when overspeed opposes the drive.
            if(trial==SHED && (v-ref)*ref>0 && fabsf(v)>1.25f*fabsf(ref)+.1f) {
                if(c->vel.integral*v>0) c->vel.integral*=.80f;
                if(o->estimate*v>0) o->estimate*=.80f;
            }
            c->ripple_ff=fminf(1.5f,fmaxf(-1.5f,.65f*o->estimate));
        }
        o->last=v;
        o->seeded=true;
    }
}

static tParameter parameters(int model,float kp,float ki) {
    tParameter p={
#define FIELD(id,field,type,value) .field=value,
        PARAM_FIELDS(FIELD)
#undef FIELD
    };
    p.rotor_enc=ENC_SPI;
    p.sensorless=SENSORLESS_NONE;
    p.positive_dir=true;
    p.theta_offset=0;
    p.motor_polepairs=model?7:14;
    p.motor_rs=model?.3f:.074891f;
    p.motor_ld=p.motor_lq=model?100e-6f:9.319e-6f;
    p.motor_psif=model?.002f:.00065803f;
    p.motor_ke=1.5f*p.motor_polepairs*p.motor_psif;
    p.motor_rated_current=5;
    p.current_feedforward=CURRENT_FF_OFF;
    p.clbw_coef=.50f;
    p.dclbw=p.qclbw=fminf(2*p.motor_rs/p.motor_ld,1000*MATH_2PI);
    assert(motor_current_tune(&p,20000));
    p.vlkp=kp;
    p.vlki=ki;
    p.velocity_limit=6;
    p.acceleration_limit=p.deceleration_limit=20;
    return p;
}

static Plant setup(tMotorCtrl *motor,tParameter p,double gain,int rough) {
    tMotorTiming timing=mc_timing_default(dt);
    tMotorOps port={.read_sample=read_sample,.prepare_pwm=prepare,.write_pwm=write_pwm,
                    .can_enable=ready,.set_enable=enable};
    motor_init(motor,&p,&timing,&port);
    Plant s={.inertia=p.motor_ke/gain,.drag=rough?.15:.03,.cog=rough?.12:0,
             .order=6*p.motor_polepairs,.decay=exp(-p.motor_rs*dt/(2*p.motor_ld))};
    sample=(tMcSample){.vbus=16,.voltage_base=gd_voltage_base(16),.angle_timed=true,.angle_valid=true};
    return s;
}

static void run(int model,double gain,int rough,int period,int sign,double load,
                int passive,float kp,float ki,float cap,int trial,FILE *trace) {
    tParameter p=parameters(model,kp,ki);
    tMotorCtrl m;
    Plant s=setup(&m,p,gain,rough);
    tCmdCfg cfg={.mode=MOTOR_SPEED_MODE,.speed_current_cap=cap<p.motor_rated_current?cap:0};
    if(trial>=MAP) {
        // Synthetic map only. Direct table bypasses the 64-order term builder.
        tRippleMap map;
        double phase=trial==MAP?0:trial==PHASE_ERROR?tau/12:tau/2;
        for(int i=0;i<RIPPLE_SIZE;i++)
            map.ma[i]=(int16_t)round(120*sin(tau*i*s.order/RIPPLE_SIZE+phase));
        assert(motor_set_ripple(&m,&map));
    }
    int stopped=0;
    int delay=trial==DELAY?10:0;
    double history[11]={0};
    double sq=0,est=0,dip=0,overshoot=0,tail=0,reverse=0,peak=0,iqmax=0;
    int clipped=0;
    Observer obs={0};
    double peak_i=0;
    for(int k=-2000;k<70000;k++) {
        if(k==0 || k==56000) {
            obs=(Observer){0};
            assert(motor_cmd_cfg(&m,&cfg));
            command(&m,sign*2);
        }
        if(k==38000) command(&m,-sign*2);
        if(k==54000) motor_stop(&m);
        int age=(k+2000)%period;
        history[(k+2000)%11]=s.x;
        if(!age) {
            int code=(int)llround(history[(k+2011-delay)%11]*16384/tau);
            sample.angle=(code&16383)*tau/16384;
            sample.angle_time_us=(k+2000-delay)*50;
        }
        sample.angle_age_us=(age+delay)*50;
        double step=k>=20000 && k<30000?load:0;
        double ext=passive?0:sign*step, brake=passive?step:0;
        tAb prior=applied;
        trial_step(&m,trial,ki,&obs);
        motor_tick(&m);
        assert(enabled==m.pwm.enabled);
        if(k>=54000 && k<56000) assert(!enabled && !m.ctrl.qref);
        if(k==56003) assert(enabled && !m.ctrl.vel.integral && !m.ctrl.qref);
        if((k>=4 && k<54000) || k>=56004) {
            assert(enabled && m.ctrl.imax==cap && fabs(m.ctrl.qref)<=cap && fabs(m.ctrl.vel.integral)<=cap);
            assert(fabs(m.motion.ref.vel)<=p.velocity_limit);
        }
        if(trace && k>=0 && k%10==0)
            fprintf(trace,"%.4f,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%d,%g,%g,%g,%d\n",
                    k*dt,m.motion.ref.vel,s.v,m.sensor.rotor.vel,m.ctrl.qref,m.sensor.i_dq.q,step,enabled,kp,ki,cap,trial);
        if(k>=10000 && k<20000) {
            sq+=pow(s.v-sign*2,2);
            est+=pow(s.v-m.sensor.rotor.vel,2);
        }
        if(k>=20000 && k<30000 && fabs(s.v)<.1) stopped++;
        if(k>=20000 && k<30000) dip=fmax(dip,2-sign*s.v);
        if(k>=28000 && k<30000) tail+=fabs(2-sign*s.v);
        if(k>=30000 && k<38000) overshoot=fmax(overshoot,sign*s.v-2);
        if(k>=52000 && k<54000) reverse+=fabs(-sign*2-s.v);
        clipped+=fabs(m.ctrl.qref)>=cap-.00001;
        iqmax=fmax(iqmax,fabs(m.ctrl.qref));
        peak_i=fmax(peak_i,hypot(s.a,s.b));
        peak=fmax(peak,fabs(s.v));
        // Deliver this sample on the following tick. Latch new PWM at mid-period.
        inv_clarke((tAb){s.a,s.b},sample.current,sample.current+1,sample.current+2);
        advance(&s,&p,prior,ext,brake);
        advance(&s,&p,applied,ext,brake);
        assert(isfinite(s.v) && isfinite(s.a) && isfinite(s.b));
    }
    motor_stop(&m);
    assert(!enabled && m.mode==MOTOR_IDLE);
    printf("%d,%g,%g,%d,%d,%d,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%d,%g,%g,%d,%g\n",
           model,gain,s.inertia,rough,period,sign,load,kp,ki,sqrt(sq/10000),sqrt(est/10000),
           dip,tail/2000,overshoot,reverse/2000,peak,iqmax,clipped*dt,passive,stopped*dt,cap,trial,peak_i);
}
static void check_plant(void) {
    assert(friction(0,.13,.1,0,1)==0 && friction(1,0,.1,0,20)==0);
    assert(fabs(friction(-1,0,.1,0,1)+.9)<1e-12);
    assert(friction(0,-1,0,2,1)==0 && friction(.1,0,0,2,1)==0);
    // A stationary d-axis voltage has an analytic RL response and zero torque.
    tParameter p={.motor_rs=.25f,.motor_ld=.0001f,.motor_polepairs=7,.motor_ke=.02f};
    Plant s={.inertia=1e-5,.decay=exp(-p.motor_rs*dt/(2*p.motor_ld))};
    enabled=true;
    for(int k=0;k<20;k++) advance(&s,&p,(tAb){.alpha=.25f},0,0);
    assert(s.v==0 && fabs(s.a+exp(-10*dt*p.motor_rs/p.motor_ld)-1)<1e-10);
    enabled=false;
    advance(&s,&p,(tAb){0},-.5,0);
    assert(fabs(s.v-.5*p.motor_ke*dt/(2*s.inertia))<1e-10);
}

enum { PC, PVC, IMPEDANCE, DAMPED, FAST_MIT, FAST_DAMPED, SOFT, FAST_SOFT, SOFT_LIGHT, FAST_LIGHT, MID, FAST_MID };
static void position_case(FILE *out,FILE *wave,int kind,int model,int gain,int rough,
                          int sign,int period,int noise) {
    tParameter p=parameters(model,.15f,3);
    p.pos_pidmode=kind==PVC?POS_PID_PVC:POS_PID_PC;
    p.plkp=kind==PVC?24:16;
    p.plki=kind==PVC?0:30;
    p.plkd=kind==PVC?0:.16f;
    p.plalpha=.3f;
    p.pos_limit_mode=POS_LIMIT_BOTH;
    p.pos_min_limit=-.20f;
    p.pos_max_limit=.20f;
    p.mit_kpmax=1;
    p.mit_kdmax=.05f;
    p.mit_kp=(kind>=MID?8:kind>=SOFT?4:16)*p.motor_ke;
    p.mit_kd=(kind>=MID?.115f:kind==DAMPED || kind==FAST_DAMPED?.16f:kind>=SOFT_LIGHT?.04f:kind>=SOFT?.08f:.055f)*p.motor_ke;
    p.mit_tmax=3*p.motor_ke;
    bool mit=kind>=IMPEDANCE;
    tMotorCtrl m;
    Plant s=setup(&m,p,gain,rough);
    tCmdCfg cfg=cmd_default(mit?MOTOR_MIT_MODE:MOTOR_POSITION_MODE,&p);
    double tail_v=0;
    double hold=0,loaded=0,reverse=0,rest=0,peak=0,iq=0,peak_v=0,target=0;
    for(int k=-2000;k<48000;k++) {
        if(!k) motor_zero(&m); // establish a relative origin after encoder warmup
        if(!k || k==38000) assert(motor_cmd_cfg(&m,&cfg));
        if(!k || k==1000 || k==19000 || k==38000) {
            // Initial soft-limit challenge, then shorten the target while accelerating.
            target=sign*(!k?.35:k==1000?.125:k==19000?-.125:0.);
            tCmdValue cmd={.mode=cfg.mode};
            if(mit) cmd.value.mit.pos=target;
            else cmd.value.position.pos=target;
            assert(motor_cmd_set(&m,&cmd));
        }
        if(k==36000) motor_stop(&m);
        int age=(k+2000)%period;
        if(!age) {
            int jitter=noise ? (((k+2000)/period)%3-1) : 0;
            sample.angle=(((int)llround(s.x*16384/tau)+jitter)&16383)*tau/16384;
            sample.angle_time_us=(k+2000)*50;
        }
        sample.angle_age_us=age*50;
        double load=k>=10000 && k<15000?.2*sign:0;
        tAb prior=applied;
        motor_tick(&m);
        if((kind==FAST_MIT || kind==FAST_DAMPED || kind==FAST_SOFT || kind==FAST_LIGHT || kind==FAST_MID)
           && m.mode==MOTOR_MIT_MODE) m.sensor.speed_mode=true;
        bool on=(k>=3 && k<36000) || k>=38003;
        assert(enabled==on);
        if(on) {
            assert(fabs(m.ctrl.qref)<=(mit?3.00001:5));
            assert(fabs(m.motion.ref.vel)<=p.velocity_limit);
            if(k<36000) assert(fabs(m.motion.ref.pos)<=.200001);
            if(k==3) assert((mit?m.motion.ref.pos:m.motion.target_pos)==sign*.20f);
        }
        // CONFIG clears the integrals. POSITION already runs on the next slot.
        if(k==38002) assert(!m.ctrl.vel.integral && !m.ctrl.pos.integral);
        if(k>=8000 && k<10000) hold+=fabs(s.x-target);
        if(k>=13000 && k<15000) loaded+=fabs(s.x-target);
        if(k>=34000 && k<36000) reverse+=fabs(s.x-target);
        if(k>=46000) { rest+=fabs(s.x); tail_v+=s.v*s.v; }
        peak=fmax(peak,fabs(s.x));
        peak_v=fmax(peak_v,fabs(s.v));
        iq=fmax(iq,fabs(m.ctrl.qref));
        if(wave && k>=0 && k%10==0)
            fprintf(wave,"%d,%.4f,%g,%g,%g,%g,%g,%g,%d\n",kind,k*dt,target,
                    m.motion.ref.pos,s.x,s.v,m.ctrl.qref,load,enabled);
        inv_clarke((tAb){s.a,s.b},sample.current,sample.current+1,sample.current+2);
        advance(&s,&p,prior,load,0);
        advance(&s,&p,applied,load,0);
        assert(isfinite(s.x) && isfinite(s.v) && isfinite(s.a) && isfinite(s.b));
    }
    motor_stop(&m);
    assert(!enabled);
    fprintf(out,"%d,%d,%d,%d,%d,%d,%g,%g,%g,%g,%g,%g,%g,%g,%d\n",
            kind,model,gain,rough,sign,period,hold/2000,loaded/2000,reverse/2000,
            rest/2000,peak,peak_v,iq,sqrt(tail_v/2000),noise);
}

// Exercise command changes at different sub-turn and multi-turn coordinates.
static void profiles(void) {
    const float origins[]={0,6.28f,-10000,10000};
    tParameter p=parameters(0,.15f,3);
    tMotorTiming t=mc_timing_default(dt);
    p.velocity_limit=2;
    p.pos_limit_mode=POS_LIMIT_BOTH;
    for(unsigned i=0;i<4;i++)
        for(int sign=-1;sign<=1;sign+=2)
            for(int a=0;a<4;a++)
                for(int j=1;j<=32;j++) {
                    float x=origins[i];
                    p.pos_min_limit=x-.25f;
                    p.pos_max_limit=x+.25f;
                    p.acceleration_limit=(a&1)?8:0;
                    p.deceleration_limit=(a&2)?12:0;
                    tMcMotion m;
                    motion_begin(&m,&(tCmdCfg){.mode=MOTOR_POSITION_MODE},&p,
                                 &(tRotor){.pos=x},&t);
                    for(int k=0;k<2000;k++) {
                        if(!k || k==j*4 || k==j*4+60) {
                            float to=!k?.5f:k==j*4?.005f:-.5f;
                            motion_accept(&m,&(tCmdValue){.mode=MOTOR_POSITION_MODE,
                                .value.position.pos=x+sign*to},&p);
                        }
                        float old=m.ref.vel;
                        motion_step(&m);
                        assert(fabs(m.ref.vel)<=p.velocity_limit && old*m.ref.vel>=0);
                        assert(m.ref.pos>=p.pos_min_limit && m.ref.pos<=p.pos_max_limit);
                    }
                    assert(!m.ref.vel && m.ref.pos==x-sign*.25f);
                }
    // First sample at either side of wrap selects a different absolute turn.
    // Explicit idle zero must remove that ambiguity before relative motion.
    for(int sign=-1;sign<=1;sign+=2) {
        tMotorCtrl m;
        setup(&m,p,1500,0);
        sample.angle=sign<0?tau-tau/16384:tau/16384;
        motor_tick(&m);
        sample.angle=0;
        sample.angle_time_us=200;
        motor_tick(&m);
        assert(fabs(m.sensor.rotor.pos-(sign<0?tau:0))<1e-5);
        motor_zero(&m);
        sample.angle_time_us=400;
        motor_tick(&m);
        assert(m.sensor.rotor.pos==0 && !enabled);
    }
    // Separate feedforward and damping signs from mechanical response.
    tMIT mit={.kp=.1f,.kd=.01f,.tmax=.05f};
    for(int sign=-1;sign<=1;sign+=2) {
        assert(mit_update(&mit,0,0,0,sign,0)*sign<0);
        assert(mit_update(&mit,0,0,0,0,sign)==sign*.05f);
        assert(mit_update(&mit,sign,0,0,0,0)==sign*.05f);
    }
}

static void check_axes(void) {
    FILE *out=fopen("axes.csv","w"),*wave=fopen("axes_wave.csv","w");
    assert(out && wave);
    fputs("kind,model,Kt_J,rough,sign,enc_ticks,hold_mae_rad,loaded_mae_rad,reverse_mae_rad,restart_mae_rad,peak_rad,peak_rad_s,peak_ref_A,rest_rms_rad_s,jitter_counts\n",out);
    fputs("kind,s,target_rad,ref_rad,pos_rad,speed_rad_s,iq_ref_A,load_eq_A,enabled\n",wave);
    for(int kind=PC;kind<=FAST_MID;kind++)
        for(int model=0;model<2;model++)
            for(int gain=750;gain<=3000;gain*=2)
                for(int rough=0;rough<2;rough++)
                    for(int sign=-1;sign<=1;sign+=2)
                        for(int period=4;period<=10;period+=6) {
                            bool save=!model && gain==1500 && rough && sign==1 && period==4;
                            position_case(out,save?wave:NULL,kind,model,gain,rough,sign,period,0);
                            position_case(out,NULL,kind,model,gain,rough,sign,period,1);
                        }
    assert(!fclose(out) && !fclose(wave));
}

int main(int argc,char **argv) {
    (void)argv;
    profiles();
    check_axes();
    if(argc>1) return 0;
    check_plant();
    FILE *f=fopen("wave.csv","w");
    assert(f);
    fputs("s,ref_rad_s,true_rad_s,pll_rad_s,iq_ref_A,iq_fb_A,load_eq_A,enabled,kp,ki,cap_A,trial\n",f);
    puts("model,Kt_J,J_kg_m2,rough,enc_ticks,sign,load_eq_A,kp,ki,rms_rad_s,est_rms_rad_s,dip_rad_s,loaded_mae,unload_peak,reverse_mae,peak_rad_s,max_ref_A,limit_s,passive,near_stop_s,cap_A,trial,peak_vector_A");
    const float gains[][4]={
        {.15f,.30f,2,PI_BASE},{.15f,3,2,PI_BASE},{.30f,4,2,PI_BASE},
        {.15f,.30f,5,PI_BASE},{.15f,3,5,PI_BASE},{.30f,4,5,PI_BASE},
        {.15f,3,5,SCHEDULED_I},{.15f,3,5,WEIGHTED_P},{.15f,3,5,OBSERVER},
        {.15f,3,5,FAST},{.15f,3,5,SHED},{.15f,3,5,DELAY},
        {.15f,3,5,MAP},{.15f,3,5,PHASE_ERROR},{.15f,3,5,INVERTED}
    };
    for(unsigned pi=0;pi<sizeof(gains)/sizeof(gains[0]);pi++)
    for(int model=0;model<2;model++)
        for(int gain=750;gain<=3000;gain*=2)
            for(int rough=0;rough<2;rough++)
                for(int period=4;period<=10;period+=6)
                    for(int sign=-1;sign<=1;sign+=2)
                        for(int scenario=0;scenario<6;scenario++) {
                            bool record=!model && gain==1500 && rough && period==4 && sign==1 && scenario==3;
                            double load=scenario==5?3.5:scenario==4?0:scenario%2?1.65:.25;
                            run(model,gain,rough,period,sign,load,scenario==2 || scenario==3 || scenario==5,
                                gains[pi][0],gains[pi][1],gains[pi][2],gains[pi][3],record?f:NULL);
                        }
    assert(!fclose(f));
}
