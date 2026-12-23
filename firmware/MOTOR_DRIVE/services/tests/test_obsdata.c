#include "obsdata.h"
#include <assert.h>
#include <string.h>

int main(void) {
    float iq=.48617369f;
    uint8_t state=5, out[6], len;
    tObsDataService dm={0};
    float sc[] = {1280, 1980, -0.5f, 0.866f, 5.76f};
    dm_data_init(&dm,&(tObsData){.current_q_ref=&iq,.motor_state=&state,
        .sin_raw=&sc[0],.cos_raw=&sc[1],.sin_norm=&sc[2],.cos_norm=&sc[3],.sincos_angle=&sc[4]});
    for (unsigned i=0;i<5;++i) {
        dm_data_get(&dm,(eObsData)(0x39+i),out+1,&len);
        assert(len==4 && !memcmp(out+1,&sc[i],4));
    }
    for(unsigned i=0;i<2;i++){
        memset(out,0x55,sizeof out);
        dm_data_get(&dm,DATA_CURRENT_Q_REF,out+1,&len);
        assert(len==4 && !memcmp(out+1,&iq,4) && out[0]==0x55 && out[5]==0x55);
        iq=.55810452f;
    }
    dm_data_get(&dm,DATA_MOTOR_STATE,out+1,&len);
    assert(len==1 && out[1]==state);
    dm_data_get(&dm,DATA_CURRENT_Q,out,&len);
    assert(!len);
    dm_data_get(&dm,DATA_NUM,out,&len);
    assert(!len);
}
