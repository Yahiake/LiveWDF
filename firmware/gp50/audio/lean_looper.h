/* GP-50 one-button looper (gp50-looper-tuner.md, row E29). Runs on the DSP after the rig ("Post"): it records the
 * rig's output, so a loop keeps its sound when the patch changes, and its playback is summed before the master level.
 *
 * Storage: 22.05 kHz mono (2:1 halfband), 32-sample blocks of block-float, LEAN_LOOP_BITS mantissas and one exponent
 * byte (the NICAM 728 scheme): one codec block per 64-sample DSP block. In stock's 882,048 B loop memory at
 * 0x29000000 that is 25 s at 12 bits, 30 s at 10 (stock: 20 s of int16). The second half of the memory holds the last overdub as its own
 * layer while the loop is at most half the memory long, which gives undo/redo; longer loops overdub in place.
 *
 * Switches (Ditto-style, with B taking the double-tap and hold-when-stopped jobs, since there are two switches):
 *   A press: Empty -> Recording -> Playing -> Overdub -> Playing; Stopped -> Playing from the start.
 *   A hold (1 s): undo / redo the last overdub (a press that started an overdub is dropped first).
 *   B press: Recording / Playing / Overdub -> Stopped.     B hold (1.5 s): clear.
 * Every press acts at once; CANCEL (the other switch joined inside the chord window) takes it back, COMMIT makes it
 * final. An overdub started from Playing stays tentative while A is held, in a ring of encoded blocks, so a hold can
 * drop it without touching the layer it would merge. */
#ifndef LEAN_LOOPER_H
#define LEAN_LOOPER_H
#include <stdint.h>

#define LEAN_LOOP_RATE 22050u
#define LEAN_LOOP_N 32u                 /* samples per codec block (one 64-sample DSP block) */
#define LEAN_LOOP_BITS 12u              /* mantissa bits, 10 or 12: the trade-off is in looper-quality/README.md */
#define LEAN_LOOP_BLOCK_BYTES (1u + LEAN_LOOP_N * LEAN_LOOP_BITS / 8u)
#define LEAN_LOOP_RING 720u             /* codec blocks: longer than the A hold (1 s = 690 blocks) */
#define LEAN_LOOP_SEAM 2u               /* blocks recorded past the loop end, crossfaded into its start */
#define LEAN_LOOP_DRAIN 2u              /* ring blocks committed per DSP block while catching up */
#define LEAN_LOOP_TAPS 31u
#define LEAN_LOOP_WORDS 272u            /* layer bitmap words: half of stock's memory */
#ifndef LEAN_LOOP_HOT
#define LEAN_LOOP_HOT
#endif

enum lean_loop_state { LEAN_LOOP_EMPTY, LEAN_LOOP_RECORDING, LEAN_LOOP_PLAYING, LEAN_LOOP_OVERDUB, LEAN_LOOP_STOPPED };
enum lean_loop_cmd {
    LEAN_LOOP_A_PRESS = 1, LEAN_LOOP_A_RELEASE, LEAN_LOOP_A_HOLD, LEAN_LOOP_B_PRESS, LEAN_LOOP_B_HOLD,
    LEAN_LOOP_CANCEL, LEAN_LOOP_COMMIT
};

typedef struct {
    uint8_t *mem, *ring;
    uint32_t ring_idx[LEAN_LOOP_RING], valid[LEAN_LOOP_WORDS], latest[LEAN_LOOP_WORDS];
    uint32_t cap, half;                 /* codec blocks of audio; the layer starts at half */
    uint32_t len, pos, rec;
    uint32_t ring_head, ring_tail, ring_pending;
    uint8_t rd, state, prev, tent, closing, seam_due, seam_b, pending, layered, has_layer, undone;
    float gain, rec_level, play_level;
    float dec_hist[LEAN_LOOP_TAPS - 1u + 64u], int_hist[LEAN_LOOP_N + 16u];
} lean_looper;

void lean_looper_init(lean_looper *l, uint8_t *mem, uint32_t bytes);
void lean_looper_command(lean_looper *l, int cmd);
/* io: the rig's 64 samples in, the rig plus the loop out. */
void lean_looper_process(lean_looper *l, float *io);
float lean_looper_seconds(uint32_t blocks);
int lean_looper_can_undo(const lean_looper *l);
#endif
