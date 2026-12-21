#pragma once
#include <stdint.h>

// Compare-space DPWM1 shadow model. Never write these values to TIM1.
// ARR+1 denotes a theoretical continuous high in up/down PWM mode.
typedef enum { DP_BASE, DP_LOW, DP_HIGH, DP_PULSE, DP_ADC, DP_REFRESH } eDpMode;
typedef struct { uint16_t compare[3]; eDpMode mode; } tDpCandidate;
typedef struct { unsigned high_age[3]; } tDpHistory;

static inline tDpCandidate dpwm1_step(tDpHistory *h,const uint16_t c[3],
        unsigned arr,unsigned margin,unsigned pulse,unsigned max_high_frames) {
    tDpCandidate base={{c[0],c[1],c[2]},DP_BASE};
    unsigned lo=c[0],hi=c[0];
    for(int j=1;j<3;j++) {
        if(c[j]<lo) lo=c[j];
        if(c[j]>hi) hi=c[j];
    }
    if(!arr || arr>=65535 || hi>arr || lo==hi || !pulse || pulse>=arr || margin>=arr) {
        *h=(tDpHistory){0};
        return base;
    }
    unsigned mid=c[0]+c[1]+c[2]-lo-hi;
    // Clamp the phase with largest absolute deviation from the mean.
    int high=hi-mid>=mid-lo;
    int offset=high ? (int)(arr+1-hi) : -(int)lo;
    tDpCandidate out={.mode=high ? DP_HIGH : DP_LOW};
    for(int j=0;j<3;j++) {
        unsigned x=c[j]+offset;
        out.compare[j]=(uint16_t)x;
        if(x && x<=arr && (x<pulse || arr+1-x<pulse)) base.mode=DP_PULSE;
        if(x==arr+1 && h->high_age[j]>=max_high_frames) base.mode=DP_REFRESH;
    }
    // The two lower compares must both leave a valid peak sampling window.
    if((unsigned)((int)mid+offset)+margin>=arr) base.mode=DP_ADC;
    if(base.mode!=DP_BASE) out=base;
    for(int j=0;j<3;j++) {
        if(out.compare[j]==arr+1) ++h->high_age[j];
        else if(arr+1-out.compare[j]>=pulse) h->high_age[j]=0;
    }
    return out;
}
