/* The rig's delay and hall on the control CPU (lean_wet.c). */
#ifndef LEAN_WET_H
#define LEAN_WET_H
#include <stdint.h>

#define LEAN_WET_LEAD (4u * GP5_BLOCK)    /* samples from the DSP playing a block to its wet arriving: the link's 4
                                           blocks with link_early (measured: LEAN_ST_LINK_LAG) */
#define LEAN_WET_WORDS (2u * GP5_BLOCK + 8u)   /* link words each way: sequence + a block mono out, sequence + stereo back */

typedef struct {
    uint8_t delay_on, delay[3], hall_on, hall[2];   /* the patch's delay knobs mix, feedback, time; hall mix, decay */
} lean_wet;

/* in: a block the DSP played LEAN_WET_LEAD samples before the block left/right will be added to */
void lean_wet_block(const lean_wet *p, const float *in, float *left, float *right);
#endif
