/* The rig's delay and hall on the control CPU (lean_wet.c). */
#ifndef LEAN_WET_H
#define LEAN_WET_H
#include <stdint.h>

#define LEAN_WET_LEAD ((LEAN_OVF_LAG + 2u) * GP5_BLOCK)   /* samples from the DSP's feed to its wet being added: sent with
                                           the next block's exchange, answered LEAN_OVF_LAG exchanges on, added a block later */

typedef struct {
    uint8_t delay_on, delay[5], hall_on, hall[2];   /* the patch's delay knobs mix, feedback, time, mod, rate; hall mix, decay */
} lean_wet;

/* in: the feed of LEAN_WET_LEAD samples before the block left/right will be added to */
void lean_wet_block(const lean_wet *p, const float *in, float *left, float *right);
#endif
