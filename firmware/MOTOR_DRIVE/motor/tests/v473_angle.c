// Host only. Optional stdin: one encoder age (us) per consecutive 50 us frame.
// Replay timing only. Angles and ground truth are synthetic.
#include "sensor/mc_sensor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const double tau = 6.283185307179586;
static unsigned ages[800];

static double position(double t, double speed, double accel) {
    return 6.27 + t * (speed + .5 * accel * t);
}

static void run(unsigned period, unsigned bits, double speed, double accel, unsigned lag) {
    tMcSensor s = {.encoder_enabled=true, .polepairs=14};
    double sum[3]={0}, peak[3]={0};
    unsigned count=0, reused=0, last=0;
    for (unsigned i=0; i<2800; ++i) {
        unsigned now=1000+i*50;
        unsigned age=period ? 25+(i*50)%period : i<2000 ? 250 : ages[i-2000];
        assert(age < now);
        unsigned stamp=now-age;
        // Trace ages are rounded and control entry jitter is unknown.
        if (i && stamp <= last+4) {
            assert(stamp+4 >= last);
            stamp=last;
            age=now-last;
            if (i>=2000) ++reused;
        }
        last=stamp;
        double tick=tau/(1u<<bits);
        double t=now*1e-6-.101;
        double raw=round(position(t-(age+lag)*1e-6,speed,accel)/tick)*tick;
        sensor_feedback(&s, &(tMcSample){.angle_timed=true,.angle_valid=true,
            .angle_time_us=stamp,.angle_age_us=age,.angle=raw-tau*floor(raw/tau)});
        if (i<2000) continue; // 100 ms warmup before the 40 ms trace
        double truth=position(t,speed,accel);
        double theta[]={s.angle_raw,s.angle+s.vel*age*1e-6,s.rotor.theta};
        assert(fabs(remainder(s.rotor.theta-s.angle_raw-s.vel*age*1e-6,tau)) < 2e-6);
        for (int j=0;j<3;++j) {
            double e=fabs(remainder((theta[j]-truth)*14,tau))*360/tau;
            assert(isfinite(e));
            sum[j]+=e*e;
            peak[j]=fmax(peak[j],e);
        }
        ++count;
    }
    printf("%3u %2u %5g %5g %2u %3u",period,bits,speed,accel,lag,reused);
    for (int j=0;j<3;++j) printf("  %.3f/%.3f",sqrt(sum[j]/count),peak[j]);
    puts("");
}

int main(int argc, char **argv) {
    (void)argv;
    if (argc>1)
        for (unsigned i=0;i<800;i++)
            if (scanf("%u",&ages[i])!=1) return 1;
    puts("period bits v0 accel lag reused | hold PLL raw+v (RMS/peak electrical deg)");
    for (unsigned p=argc>1 ? 0 : 50;p<=200;p=p ? p*2 : 50) {
        run(p,14,.1,0,0);
        run(p,14,100,0,0);
        run(p,14,-100,1000,0);
        run(p,14,0,2000,0);
        run(p,12,10,0,0);
        run(p,14,100,0,10);
    }
    return 0;
}
