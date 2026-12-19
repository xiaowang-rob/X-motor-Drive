// V6 offline bench. Link the same sensor, PI and tuning code as the target.
#include "mc_motor.h"
#include "calibration/mc_discrete_pi.h"
#include "bsp_math.h"
#include <assert.h>
#include <complex.h>
#include <stdio.h>

uint32_t bsp_critical_enter(void) { return 0; }
void bsp_critical_exit(uint32_t key) { (void)key; }

static const float dt = 50e-6f;
static const float flux = .00065803f;
typedef struct { tCtrl c; tMcSensor s; } Loop;

static void init(Loop *m, float r, float l, int profile, int ff, float psi) {
    tMotorTiming timing = mc_timing_default(dt);
    tParameter p = {.motor_rs=r, .motor_ld=l, .motor_lq=l, .motor_rated_current=5,
        .current_feedforward=ff, .motor_psif=psi, .clbw_coef=profile==6 ? .40f : profile%2 ? .44f : .50f,
        .dclbw=fminf(2*r/l,MATH_2PI*1000)};
    p.qclbw=p.dclbw;
    assert(motor_current_tune(&p,20000));
    // Candidate PI zeros, preserving the same integral gain and filter.
    if (profile>=4) {
        p.dclkp=mc_discrete_kp(p.dclki,r,l,1.f/dt);
        p.qclkp=mc_discrete_kp(p.qclki,r,l,1.f/dt);
    } else if (profile>=2) {
        float x=r*dt/l;
        float f=1.f+x*.5f;
        p.dclkp*=f;
        p.qclkp*=f;
    }
    ctrl_configure(&m->c,&p,&timing,&(tCmdCfg){.mode=MOTOR_CURRENT_MODE});
    sensor_init(&m->s,&p,dt);
}

static tDq tick(Loop *m, float d, float q, float ref, float limit, float omega) {
    // Inputs in the preceding sample's synchronous frame, no encoder error.
    sensor_current(&m->s,(float[3]){d,-d*.5f+q*MATH_SQRT3_2,-d*.5f-q*MATH_SQRT3_2});
    tDq v=ctrl_step(&m->c,&(tRef){.iq=ref},m->s.i_dq,limit,omega);
    assert(isfinite(v.d) && isfinite(v.q) && hypotf(v.d,v.q)<=limit+1e-5f);
    assert(fabsf(m->c.id.integral)<=limit+1e-5f && fabsf(m->c.iq.integral)<=limit+1e-5f);
    return v;
}

// Exact two half-period transitions at standstill. Error factors affect
// estimated parameters only. A missed update holds voltage and controller state.
static void step(int profile, float r, float l, float er, float el, int skip) {
    Loop m;
    init(&m,r*er,l*el,profile,0,flux);
    float a=expf(-r*dt/(2*l)), b=(1-a)/r, i=0, prev=0, u=0, peak=0;
    int rise=0, last=0;
    for (int k=0;k<1000;k++) {
        float next=k==skip ? u : tick(&m,0,prev,1,7.8f,0).q;
        prev=i;
        i=a*i+b*u;
        u=next;
        i=a*i+b*u;
        peak=fmaxf(i,peak);
        if (i>=.9f && !rise) rise=k+1;
        if (fabsf(i-1)>.02f) last=k+1;
    }
    assert(rise && isfinite(i) && last<999);
    printf("step,%d,%g,%g,%g,%g,%d,%.7g,%d,%d\n",profile,r,l*1e6f,er,el,skip,peak,rise*50,(last+1)*50);
}

static void recovery(int profile, int sign, int reverse, int ramp, int constrained) {
    const float r=.074891f, l=9.319e-6f;
    Loop m;
    init(&m,r,l,profile,0,flux);
    float a=expf(-r*dt/(2*l)),b=(1-a)/r,prev=0,i=0,u=0,ref=0,peak=0,slew=0;
    int last=-1, clipped=0, crossing=-1;
    for (int k=-100;k<300;k++) {
        float target=sign*(k<0 ? 1.f : reverse ? -1.f : 0.f);
        float limit=constrained && k<0 ? .04f : 7.8f;
        ref+=ramp ? fminf(.1f,fmaxf(-.1f,target-ref)) : target-ref;
        float next=tick(&m,0,prev,ref,limit,0).q;
        clipped+=m.c.saturated;
        prev=i;
        i=a*i+b*u;
        u=next;
        i=a*i+b*u;
        if (k>=0) {
            if (sign*i<=0 && crossing<0) crossing=k+1;
            slew=fmaxf(slew,fabsf(i-prev));
            peak=fmaxf(peak,-sign*(i-target));
            if (fabsf(i-target)>.02f) last=k;
        }
    }
    assert(last<299 && !m.c.saturated && (!!clipped)==constrained);
    printf("recover,%d,%d,%d,%d,%d,%d,%g,%g,%d,%d\n",profile,sign,reverse,ramp,
           constrained,clipped,peak,slew,crossing*50,(last+2)*50);
}

// Isotropic PMSM. During each half interval the stator voltage is fixed in
// alpha/beta while the rotor advances. Exact for piecewise constant speed.
static double complex half_tick(double complex i, double complex u, double w, double r, double l) {
    double h=dt*.5, a=exp(-r*h/l);
    double complex rot=cexp(-I*w*h);
    return a*rot*i + rot*(1-a)*u/r - I*w*flux*(1-a*rot)/(r+I*w*l);
}

static void rotate(int profile, int ff, int speed, float psi_scale, float l_scale) {
    double r=.074891, l=9.319e-6;
    Loop m;
    init(&m,r,l*l_scale,profile,ff,flux*psi_scale);
    double complex i=0,prev=0,hold=0;
    double ramp_err=0, cross=0, qerr=0, tail=0;
    int clips=0;
    for (int k=0;k<1200;k++) {
        double w=speed*fmin(1.,(k+.5)/400.);
        float ref=k<400 ? 0.f : k<800 ? 1.f : -1.f;
        tDq u=tick(&m,creal(prev),cimag(prev),ref,7.8f,w);
        clips+=m.c.saturated;
        prev=i;
        i=half_tick(i,hold,w,r,l);
        hold=(u.d+I*u.q)*cexp(-I*w*dt*.5);
        i=half_tick(i,hold,w,r,l);
        hold*=cexp(-I*w*dt*.5);
        if (k<400) ramp_err=fmax(ramp_err,cabs(i));
        else {
            cross=fmax(cross,fabs(creal(i)));
            qerr+=pow(cimag(i)-ref,2);
            if (k%400>=360) tail=fmax(tail,cabs(i-I*ref));
        }
    }
    assert(isfinite(qerr) && !clips);
    printf("dq,%d,%d,%d,%g,%g,%g,%g,%g,%g\n",profile,ff,speed,psi_scale,l_scale,
            ramp_err,cross,sqrt(qerr/800),tail);
}

int main(void) {
    const float r[]={.05f,.074891f,.15f,.50f}, l[]={4e-6f,9.319e-6f,30e-6f,120e-6f};
    float test_r, test_l, eratio, elatio;
    int miss;
    while (scanf("%f%f%f%f%d",&test_r,&test_l,&eratio,&elatio,&miss)==5)
        for (int p=0;p<7;p++) step(p,test_r,test_l,eratio,elatio,miss);
    assert(feof(stdin));
    for (int p=0;p<7;p++) {
        for (int a=0;a<4;a++)
            for (int b=0;b<4;b++)
                for (int er=-1;er<=1;er++)
                    for (int el=-1;el<=1;el++)
                        for (int miss=-1;miss<=20;miss++)
                            if (miss!=0) step(p,r[a],l[b],1+.1f*er,1+.1f*el,miss);
        // Boundary cases deliberately independent of the random draw.
        for (int a=0;a<4;a++)
            for (int b=0;b<4;b++)
                for (int er=-1;er<=1;er+=2)
                    for (int el=-1;el<=1;el+=2)
                        for (int miss=-1;miss<=20;miss++)
                            if (miss!=0) step(p,r[a],l[b],1+.2f*er,1+.2f*el,miss);
        for(int sign=-1;sign<=1;sign+=2) {
            for(int rev=0;rev<=1;rev++)
                for(int ramp=0;ramp<=1;ramp++)
                    for(int clip=0;clip<=1;clip++) recovery(p,sign,rev,ramp,clip);
            for(int ff=0;ff<3;ff++)
                for(int speed=300;speed<=1200;speed*=2)
                    for(int pe=-1;pe<=1;pe++)
                        for(int le=-1;le<=1;le++)
                            rotate(p,ff,sign*speed,1+.1f*pe,1+.1f*le);
        }
    }
}

