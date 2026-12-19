#include "mc_pwm.h"

tAb mc_inv_park(tDq voltage, float sin, float cos) {
    return (tAb){
        voltage.d * cos - voltage.q * sin,
        voltage.d * sin + voltage.q * cos
    };
}
