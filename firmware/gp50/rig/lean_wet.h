/* The rig's delay and hall on the control CPU (lean_wet.c). */
#ifndef LEAN_WET_H
#define LEAN_WET_H
#include <stdint.h>

#define LEAN_WET_LEAD 256u      /* samples from the DSP playing a block to its wet arriving: the link's 4 blocks
                                   with link_early (measured: LEAN_ST_LINK_LAG) */
#define LEAN_WET_WORDS 136u     /* link words each way: sequence + 64 mono out, sequence + 64 + 64 stereo back */

typedef struct {
    uint8_t delay_on, delay[3], hall_on, hall[2];   /* the patch's delay knobs mix, feedback, time; hall mix, decay */
} lean_wet;

/* in: 64 samples the DSP played LEAN_WET_LEAD samples before the block left/right will be added to */
void lean_wet_block(const lean_wet *p, const float *in, float *left, float *right);
#endif
