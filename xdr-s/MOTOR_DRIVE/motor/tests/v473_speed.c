// Host only. Exercise the production timestamp path with synthetic 14-bit angles.
#include "sensor/mc_sensor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void evaluate(unsigned us, bool calibration) {
    const double tick = 6.283185307179586 / 16384;
    const double dt = us * 1e-6;
    printf("omega=%d dt=%u us", calibration ? 750 : 300, us);
    for (int scenario = 0; scenario < 4; ++scenario) {
        tMcSensor s = {.encoder_enabled=true, .polepairs=14, .flux_calibration=calibration};
        double angle = 6.27, sum = 0;
        unsigned n = 0, t90 = 0;
        unsigned seed = 42;
        for (unsigned t = 0; t <= 500000; t += us) {
            double v = scenario == 0 ? 0 : scenario == 1 ? .1 : scenario == 2 ? -20 : 200*(t*1e-6-.25);
            if (t) angle += v*dt;
            seed = seed*1664525u + 1013904223u;
            int jitter = scenario == 0 ? (int)((seed >> 16)%3)-1 : 0;
            int code = (int)round(angle/tick) + jitter;
            sensor_feedback(&s, &(tMcSample){.angle_timed=true, .angle_valid=true,
                .angle_time_us=t, .angle=(float)((code & 16383)*tick)});
            assert(isfinite(s.vel));
            if (scenario == 2 && !t90 && s.vel <= -18) t90 = t;
            if (t >= 50000) {
                sum += (s.vel-v)*(s.vel-v);
                ++n;
            }
        }
        if (scenario == 2) {
            assert(t90);
            printf(" T90=%.2fms", t90*.001);
        }
        printf(" %s=%.5f", (const char*[]){"idle","slow","reverse","ramp"}[scenario], sqrt(sum/n));
    }
    puts("");
}

int main(void) {
    for (unsigned us=50; us<=200; us*=2) {
        evaluate(us, false);
        evaluate(us, true);
    }
    return 0;
}
