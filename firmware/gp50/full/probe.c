/* One Full kernel on the control CPU for the Andes simulator's count (count_nds32.py): BLOCKS blocks of 64 samples at the
 * top Gain / Drive setting. -DTS808 picks the TS808, else the Micro Amp. */
#include <stdint.h>
#define GP5_FAST
#ifdef TS808
#include "ts808.h"
static struct Ts808 model;
#define RESET() (ts808_set_controls(&model, 1.0f, 0.5f, 0.5f), ts808_reset(&model))
#define STEP(x) ts808_step(&model, x)
#else
#include "microamp.h"
#define RESET() microamp_reset()
#define STEP(x) microamp_step(x, MICROAMP_GAIN_COUNT - 1u, 1.0f)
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
