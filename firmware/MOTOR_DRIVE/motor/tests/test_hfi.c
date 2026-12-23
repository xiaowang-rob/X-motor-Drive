#include "sensor/observer/mc_hfi.h"
#include "bsp_math.h"
#include <assert.h>
#include <stdio.h>

static tHfiAxis cycle(float a,float ld,float lq,float noise,int fault) {
    tInjection h={0};
    float c=cosf(a),s=sinf(a);
    tHfiAxis axis={0};
    for(unsigned k=0;k<4;k++) {
        tInjectionFrame f={.seq=k,.ld=ld,.lq=lq,.noise_a=noise,.paired=true};
        assert(hfi_candidate(k,(tAb){3,4},6,.25f,&f.pulse));
        float d=(c*f.pulse.alpha+s*f.pulse.beta)*50e-6f/ld;
        float q=(c*f.pulse.beta-s*f.pulse.alpha)*50e-6f/lq;
        f.delta_i=(tAb){.03f+c*d-s*q+noise*sinf(31*a+k),-.02f+s*d+c*q+noise*cosf(23*a+k)};
        if(k==2 && fault==1) f.paired=false;
        if(k==1 && fault==2) f.seq+=4;
        if(k==3 && fault==3) f.pulse.beta*=-1;
        if(k==3 && fault==4) f.delta_i.alpha=NAN;
        if(k==1 && fault==5) f.delta_i.beta+=.3f;
        axis=hfi_axis(&h,f);
        if(k!=3) assert(!axis.valid);
    }
    return axis;
}

int main(void) {
    tAb u;
    assert(!hfi_candidate(0,(tAb){3,4},5.1f,.25f,&u) && !u.alpha && !u.beta);
    assert(!hfi_candidate(1,(tAb){NAN,0},5,.25f,&u));
    float worst=0;
    for(int j=0;j<2;j++) for(int k=0;k<360;k++) {
        float a=MATH_ANGLE_PI(k*MATH_PI/180.f);
        tHfiAxis r=cycle(a,j ? 36e-6f:24e-6f,j ? 24e-6f:36e-6f,.001f,0);
        assert(r.valid && isnan(hfi_polarity(r,1,1,.001f,1)));
        assert(isnan(hfi_polarity(r,1,.8f,.001f,0)));
        float angle=hfi_polarity(r,1+.05f*cosf(a-r.axis),1,.001f,1);
        float e=fabsf(MATH_ANGLE_PI(angle-a))*180.f/MATH_PI;
        assert(e<1);
        worst=fmaxf(worst,e);
    }
    for(int fault=1;fault<=5;fault++) assert(!cycle(.4f,24e-6f,36e-6f,.001f,fault).valid);
    assert(!cycle(.4f,30e-6f,30e-6f,.001f,0).valid);
    assert(!cycle(.4f,24e-6f,36e-6f,.03f,0).valid);
    for(int direction=-1;direction<=1;direction+=2) {
        tAngleChoice s={0};
        float angle=3.f;
        unsigned changes=0;
        for(unsigned k=0;k<8000;k++) {
            float w=direction*(k<2000 ? .12f*k : k<6000 ? 240.f-.12f*(k-2000) : -240.f+.12f*(k-6000));
            angle=MATH_ANGLE_PI(angle+w*.00005f);
            eAngleSource prev=s.source;
            float before=s.angle;
            angle_choice(&s,k,angle,MATH_ANGLE_PI(angle+.06f),w,false);
            if(k<99) assert(!s.source && isnan(s.angle));
            else {
                assert(s.source && fabsf(MATH_ANGLE_PI(s.angle-angle))<.09f);
                if(prev) assert(fabsf(MATH_ANGLE_PI(s.angle-before))<.02f);
                if(prev!=s.source) ++changes;
            }
        }
        assert(changes==5 && s.source==SOURCE_HFI);
        assert(!angle_choice(&s,8000,angle,NAN,0,true) && isnan(s.angle));
    }
    tAngleChoice s={0};
    for(unsigned k=0;k<100;k++) assert(!angle_choice(&s,k,0,1,150,false));
    for(unsigned k=100;k<200;k++) angle_choice(&s,k,NAN,.1f,220,false);
    assert(s.source==SOURCE_SMO);
    assert(!angle_choice(&s,201,NAN,.1f,220,false) && isnan(s.angle));
    printf("HFI 720 static angles max %.4f deg, bidirectional handoff PASS\n",worst);
}
