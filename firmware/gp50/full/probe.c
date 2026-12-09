/* One Full kernel on the control CPU for the Andes simulator's count (count_nds32.py): BLOCKS blocks of 64 samples at the
 * top Gain setting. -DDOD250 picks the DOD 250, else the Micro Amp. */
#include <stdint.h>
#define GP5_FAST
#ifdef DOD250
#define DOD250_GAIN_MAX 16
#include "dod250.h"
#define STEP(x) wdf_step(x, WDF_GAINS - 1u, 1.0f)
#define RESET() wdf_reset()
#else
#include "microamp.h"
#define STEP(x) microamp_step(x, MICROAMP_GAIN_COUNT - 1u, 1.0f)
#define RESET() microamp_reset()
#endif

volatile float probe_sink;

int main(void)
{
    RESET();
    float x = 0.0f, s = 0.0f;
    for (int b = 0; b < BLOCKS; b++)
        for (int n = 0; n < 64; n++) {
            x = x * 0.995f + ((n * 37 + b * 11) % 64 - 32) * 0.0005f;   /* a guitar-sized wobble, volts */
            s += STEP(x);
        }
    probe_sink = s;
    return 0;
}
