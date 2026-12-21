// Same electrical speed, bus, PWM rate and q current for both candidates.
// Sum of |phase current| at ideal switching edges is a proxy, not energy.
#include "gd_dpwm.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void sweep(const char *name,double rs,double lq,double psi,double w,double iq) {
    tDpHistory h={0};
    double base=0,trial=0;
    unsigned edges=0,frames=20000;
    for(unsigned k=0;k<frames;k++) {
        double a=k*w/20000., v[3],i[3],lo=24,hi=-24;
        for(int j=0;j<3;j++) {
            double theta=a-j*2.09439510239;
            i[j]=-iq*sin(theta);
            v[j]=-w*lq*iq*cos(theta)-(rs*iq+w*psi)*sin(theta);
            lo=fmin(lo,v[j]);
            hi=fmax(hi,v[j]);
        }
        uint16_t c[3];
        for(int j=0;j<3;j++) c[j]=(uint16_t)lround(2125+4249*(v[j]-.5*(hi+lo))/24);
        tDpCandidate y=dpwm1_step(&h,c,4249,534,100,40);
        for(int j=0;j<3;j++) {
            assert(c[j]>0 && c[j]<4249);
            assert(y.compare[j]-c[j]==y.compare[0]-c[0]);
            base+=2*fabs(i[j]);
            if(y.compare[j] && y.compare[j]<4250) {
                trial+=2*fabs(i[j]);
                edges+=2;
            }
        }
    }
    assert(edges<=6*frames && trial<=base);
    printf("%s,%.0f,%.1f,%u,%.3f,%.3f\n",name,w,iq,edges,
           100*(1.-edges/(6.*frames)),100*(1.-trial/base));
}

int main(void) {
    puts("motor,electrical_rad_s,iq_A,edges,reduction_pct,weighted_reduction_pct");
    for(int sign=-1;sign<=1;sign+=2)
        for(int k=1;k<=3;k++)
            for(int j=1;j<=3;j++) {
                double w=sign*(k==1 ? 140 : k==2 ? 500 : 1100);
                double q=sign*(j==1 ? .5 : j==2 ? 1 : 2);
                sweep("M2006",.19117,26.69e-6,.000664,w,q);
                sweep("M3508",.07179,32.54e-6,.001852,w,q);
            }
}
