/* One Full kernel on the control CPU for the Andes simulator's count (count_nds32.py): BLOCKS blocks of 64 samples. */
#include <stdint.h>
#define GP5_FAST
#include "microamp.h"

volatile float probe_sink;

int main(void)
{
    microamp_reset();
    float x = 0.0f, s = 0.0f;
    for (int b = 0; b < BLOCKS; b++)
        for (int n = 0; n < 64; n++) {
            x = x * 0.995f + ((n * 37 + b * 11) % 64 - 32) * 0.0005f;   /* a guitar-sized wobble, volts */
            s += microamp_step(x, MICROAMP_GAIN_COUNT - 1u, 1.0f);
        }
    probe_sink = s;
    return 0;
}
