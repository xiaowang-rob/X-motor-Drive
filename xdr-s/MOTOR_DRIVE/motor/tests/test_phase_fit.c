#include "calibration/mc_phase_fit.h"
#include <assert.h>
#include <stdio.h>

int main(void) {
    float phase[3]={.070f,.071f,.072f}, slope[3];
    for(int i=0;i<3;i++) {
        float a=phase[(i+1)%3],b=phase[(i+2)%3];
        slope[i]=(phase[i]+a*b/(a+b))*2/3;
    }
    tStarR r;
    assert(star_resistance(slope,&r));
    assert(fabsf(r.rs-.071f)<1e-6f);
    for(int i=0;i<3;i++) assert(fabsf(r.phase[i]-phase[i])<1e-6f);
    slope[0]*=1.2f;
    assert(!star_resistance(slope,&r));
    slope[0]=NAN;
    assert(!star_resistance(slope,&r));
    xmc_t x={.phase=XMC_FINISHED,.have_l750=1,.have_l1000=1,
        .res={.l0_valid=1,.axis_valid=1,.saliency_valid=1,.status=XMC_OK}};
    tRotorL l;
    for(int k=0;k<360;k++) for(int sign=-1;sign<=1;sign+=2) {
        float a=k*.01745329252f,d=sign*6e-6f;
        x.L11=30e-6f+d*cosf(2*a);
        x.L22=30e-6f-d*cosf(2*a);
        x.L12=d*sinf(2*a);
        assert(rotor_inductance(&x,a,0,true,&l));
        assert(fabsf(l.ld-(30e-6f+d))<1e-10f && fabsf(l.lq-(30e-6f-d))<1e-10f);
        assert(!rotor_inductance(&x,a+.2f,0,true,&l));
        assert(!rotor_inductance(&x,a,.1f,true,&l));
        assert(!rotor_inductance(&x,a,0,false,&l));
    }
    x.res.axis_valid=0;
    assert(!rotor_inductance(&x,0,0,true,&l));
    puts("star resistance and encoder-referenced d/q PASS");
}
