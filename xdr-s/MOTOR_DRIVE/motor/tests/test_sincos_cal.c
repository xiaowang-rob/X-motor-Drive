#include "enc_sincos_cal.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(int argc, char **argv) {
    tScCal s = {0};
    tSinCosEncCfg cfg = {.sin_offset = -1};
    for (int mode = 0; mode < 5; ++mode) {
        s = (tScCal){0};
        for (int i = 0; i < 4000; ++i) {
            float t = i*0.084f;
            int a = 1600 + 570*sinf(t);
            int b = 1850 + 720*cosf(t);
            if (mode == 0) { a = 1550; b = 1200; }
            if (mode == 1) b = a;
            if (mode == 2) b = 4095;
            if (mode == 3) a = 1600 + 570*fabsf(sinf(t));
            if (mode == 4 && i >= 512) b = 1900;
            assert(sc_cal_step(&s,a,b,&cfg) != SC_READY);
            assert(cfg.sin_offset == -1);
        }
    }
    for (int dir = -1; dir <= 1; dir += 2) {
        s = (tScCal){0};
        for (int i = 0; i < 2400; ++i) {
            float t = dir*i*0.084f;
            int a = 1600 + 570*sinf(t+0.19f);
            int b = 1850 + 720*cosf(t);
            if (sc_cal_step(&s,a,b,&cfg) != SC_READY) continue;
            float x, y;
            assert(enc_sincos_vector(&cfg,a,b,&x,&y));
            assert(hypotf(x-cosf(t), y-sinf(t)) < 0.005f);
        }
        assert(s.stage == SC_READY);
        float x, y;
        assert(!enc_sincos_vector(&cfg,1600,1850,&x,&y));
        assert(!enc_sincos_vector(&cfg,4095,1850,&x,&y));
    }
    if (argc == 2) {
        FILE *fp = fopen(argv[1], "rb");
        assert(fp);
        s = (tScCal){0};
        uint16_t p[2];
        int frames = 0, ready = 0, validated = 0;
        double total = 0;
        while (fread(p,sizeof(p),1,fp) == 1) {
            ++frames;
            if (sc_cal_step(&s,p[0],p[1],&cfg) != SC_READY) continue;
            if (!ready) ready = frames;
            float x, y;
            assert(enc_sincos_vector(&cfg,p[0],p[1],&x,&y));
            double err = hypot(x,y)-1;
            total += err*err;
            ++validated;
        }
        fclose(fp);
        assert(ready && validated > 1000 && sqrt(total/validated) < 0.08);
        printf("ready=%d frames=%d center=%f %f gains=%g %g cross=%f check=%f remaining=%f\n",
               ready, frames, cfg.sin_offset,cfg.cos_offset,cfg.sin_gain,cfg.cos_gain,
               cfg.cross,s.rms,sqrt(total/validated));
    }
    puts("SinCos OK");
}
