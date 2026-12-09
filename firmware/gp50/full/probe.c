/* One Full kernel for the emulated DSP's and the Andes simulator's count (count_full.py): BLOCKS blocks of 64 samples.
 * -DFULL_HEADER="..." -DFULL_PROBE="..." runs an exported kernel (export_full.cpp) on the two blocks its probe holds,
 * from the state the host had before them (a plan.h one when the header is a plan), PROBE_MEDIAN picking the median
 * block over the worst and BLOCK_ITERATIONS capping its Newton steps per block; else the Micro Amp at its top Gain on a
 * synthetic wobble. */
#include <stdint.h>
#define GP5_FAST
#ifdef FULL_HEADER
#include FULL_HEADER
#include FULL_PROBE
#ifdef PROBE_MEDIAN
#define PROBE(name) probe_##name##_median
#else
#define PROBE(name) probe_##name##_worst
#endif
#ifdef PLAN_EXACT
static struct PlanState state;
static void reset(void)
{
    plan_reset(&plan_model, &state);
    for (unsigned k = 0; k < sizeof state.z / sizeof state.z[0]; ++k) state.z[k] = PROBE(z)[k];
    for (unsigned k = 0; k < PLAN_MAX_LAWS; ++k) state.dq[k] = PROBE(dq)[k];
    for (unsigned k = 0; k < plan_model.amps; ++k) state.pole[k] = PROBE(pole)[k];
    state.railed = PROBE(railed);
}
#define STEP(x) plan_step(&plan_model, &state, x)
#else
static struct FullState state;
#define STEP(x) full_step(&full_model, &state, x)
static void reset(void)
{
    full_reset(&full_model, &state);
    for (unsigned k = 0; k < full_model.states; ++k) state.x[2 + k] = PROBE(x)[2 + k];
    for (unsigned k = 0; k < full_model.currents; ++k) state.unknown[k] = PROBE(unknown)[k];
    for (unsigned k = 0; k < full_model.amps; ++k) state.pole[k] = PROBE(pole)[k];
}
#endif
#define RESET() reset()
#define INPUT(b, n) PROBE(input)[(b) * 64 + (n)]
#else
#include "microamp.h"
#define RESET() microamp_reset()
#define INPUT(b, n) (x = x * 0.995f + (((n) * 37 + (b) * 11) % 64 - 32) * 0.0005f)   /* a guitar-sized wobble, volts */
#define STEP(x) microamp_step(x, MICROAMP_GAIN_COUNT - 1u, 1.0f)
#endif

volatile float probe_sink;

int main(void)
{
    RESET();
    float x = 0.0f, s = 0.0f;
    (void)x;
    for (int b = 0; b < BLOCKS; b++) {
#ifdef BLOCK_ITERATIONS
        state.budget = BLOCK_ITERATIONS;
#endif
        for (int n = 0; n < 64; n++) s += STEP(INPUT(b, n));
    }
    probe_sink = s;
    return 0;
}
