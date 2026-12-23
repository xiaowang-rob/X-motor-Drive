#include "control/mc_boost.h"
#include "gd_dpwm.h"
#include <assert.h>
#include <stdio.h>

int main(void) {
    tBoostInput b={3,5,1,2,12,35,75,false,false};
    float id=0;
    for(int k=0;k<3000;k++) id=boost_step(id,1,b);
    assert(id==.5f);
    b.iq=4.999f;
    id=boost_step(id,1,b);
    assert(hypotf(id,b.iq)<=5.000001f && id>0);
    b.iq=-3;
    b.temperature=70;
    for(int k=0;k<3000;k++) id=boost_step(id,1,b);
    assert(fabsf(id-.25f)<1e-5f);
    b.vq=11;
    assert(boost_step(id,1,b)<id);
    b.weakening=true;
    assert(!boost_step(id,1,b));
    b.weakening=false;
    b.saturated=true;
    assert(!boost_step(id,1,b));
    b.saturated=false;
    b.temperature=NAN;
    assert(!boost_step(id,1,b));
    for(int k=0;k<3000;k++) id=boost_step(id,0,(tBoostInput){3,5,1,2,12,35,75,0,0});
    assert(id==0);
    tDpHistory h={0};
    unsigned modes[6]={0},edges[3]={0};
    for(int m=1;m<=9;m++) for(int k=0;k<3600;k++) {
        uint16_t c[3];
        for(int j=0;j<3;j++) c[j]=(uint16_t)lround(2125+210*m*cos((k-1200*j)*.001745329252));
        int lo=c[0],hi=c[0];
        for(int j=1;j<3;j++) {
            if(c[j]<lo) lo=c[j];
            if(c[j]>hi) hi=c[j];
        }
        for(int j=0;j<3;j++) c[j]+=2125-(hi+lo)/2;
        tDpCandidate y=dpwm1_step(&h,c,4249,534,100,40);
        ++modes[y.mode];
        unsigned window=0;
        for(int j=0;j<3;j++) {
            int v=y.compare[j];
            assert(v-c[j]==y.compare[0]-c[0]);
            assert(v>=0 && v<=4250);
            assert(h.high_age[j]<=40);
            if(v+534<4249) ++window;
            if(v && v<4250) {
                edges[j]+=2;
                assert(v>=100 && v<=4150);
            }
            if(y.mode>=DP_PULSE) assert(v==c[j]);
        }
        if(y.mode==DP_HIGH || y.mode==DP_LOW) assert(window>=2);
    }
    assert(modes[DP_ADC] && modes[DP_REFRESH] && modes[DP_LOW] && modes[DP_HIGH]);
    assert(dpwm1_step(&h,(uint16_t[]){1000,1010,1050},4249,10,100,40).mode==DP_PULSE);
    assert(dpwm1_step(&h,(uint16_t[]){2000,2000,2000},4249,534,100,40).mode==DP_BASE);
    printf("low=%u high=%u adc=%u refresh=%u pulse=%u edges=%u/%u/%u vs 64800 each\n",
        modes[1],modes[2],modes[4],modes[5],modes[3],edges[0],edges[1],edges[2]);
}
