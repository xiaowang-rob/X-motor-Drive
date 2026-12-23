"""Native gate regression. Run from xdr-s with GCC on PATH. No board access."""
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[3]


def test_gate():
    with TemporaryDirectory(dir=ROOT) as tmp:
        work = Path(tmp)
        (work / "adc.h").write_text("")
        (work / "tim.h").write_text("""#pragma once
struct TIM {unsigned CNT;};
static struct TIM timer1={4096};
#define TIM1 (&timer1)
#define LL_TIM_COUNTERDIRECTION_DOWN 1
#define LL_TIM_GetDirection(t) 1
#define LL_TIM_IsActiveFlag_UPDATE(t) 0
""")
        inc = ["BSP", "BSP/math", "BSP/mcu", "BSP/sample", "BSP/pwm",
               "MOTOR_DRIVE/abs", "MOTOR_DRIVE/motor", "MOTOR_DRIVE/services",
               "MOTOR_DRIVE/utils", "MOTOR_DRIVE/protocol"]
        flags = ["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                 "-DMATH_BACKEND=MATH_BACKEND_LIBM", "-I", tmp, *["-I" + d for d in inc]]
        exe = work / "gate.exe"
        subprocess.run([*flags, "MOTOR_DRIVE/services/gate_drv.c", "MOTOR_DRIVE/abs/pwm.c",
                        "MOTOR_DRIVE/abs/sample.c", Path(__file__).with_suffix(".c"),
                        "-lm", "-o", exe], cwd=ROOT, check=True)
        subprocess.run([exe], check=True)

        # Use the production conversion and table with a synthetic ADC3 snapshot.
        adc = (ROOT / "BSP/sample/bsp_mcu_adc.c").read_text(encoding="utf8")
        table = adc[adc.index("static const uint8_t TEMP_TABLE"):adc.index("typedef struct MCU_ADC_DEVICE")]
        convert = adc[adc.index("static bool sample_vt("):adc.index("const tSampleOps sen_mcu_ops")]
        source = work / "vt.c"
        source.write_text("""
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#define VT_ADC_FULL_SCALE 4095.0f
static uint16_t raw;
static bool vt_read(float *v, uint16_t *t, uint32_t *d) {
    (void)d; *t=raw; *v=16; return true;
}
""" + table + convert + """
int main(void) {
    float v;
    uint8_t t;
    raw=4095;
    assert(!sample_vt(NULL,&v,&t) && v==16);
    raw=0;
    assert(sample_vt(NULL,&v,&t) && t==120);
    raw=1024;
    assert(sample_vt(NULL,&v,&t) && t==TEMP_TABLE[95]);
}
""", encoding="utf8")
        subprocess.run([*flags, source, "-o", exe], cwd=ROOT, check=True)
        subprocess.run([exe], check=True)


if __name__ == "__main__":
    test_gate()
