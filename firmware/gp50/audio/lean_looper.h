/* GP-50 one-button looper (gp50-looper-tuner.md, row E29). Runs on the DSP after the rig ("Post"): it records the
 * rig's output, so a loop keeps its sound when the patch changes, and its playback is summed before the master level.
 *
 * Storage: 22.05 kHz mono (2:1 allpass halfband), 4-bit block-scaled DPCM (lean_looper.c), 16 samples in 2 words. Every
 * group costs the same, so no DSP block carries more of the codec than another. In stock's 882,048 B at 0x29000000 that
 * is 67 s, 33 s with undo (stock: 20 s of int16). While the loop is at most half the memory long each chunk has a second
 * copy: an overdub writes the copy that is not playing, and undo/redo switches between the two; longer loops overdub in
 * place.
 *
 * Switches (Ditto-style, with B taking the double-tap and hold-when-stopped jobs, since there are two switches):
 *   A press: Empty -> Recording -> Playing -> Overdub -> Playing; Stopped -> Playing from the start.
 *   A hold (1 s): stop (a press that started an overdub is dropped first; while recording the loop closes there).
 *   B press: undo / redo the last overdub (an overdub ends first).     B hold (1.5 s): clear.
 * Every press acts at once; CANCEL (the other switch joined inside the chord window) takes it back, COMMIT makes it
 * final. An overdub started from Playing stays tentative while A is held, in a ring of what was played, so a hold can
 * drop it without touching the loop. */
#ifndef LEAN_LOOPER_H
#define LEAN_LOOPER_H
#include <stdint.h>

#define LEAN_LOOP_RATE 22050u
#if defined(GP5_BLOCK) && GP5_BLOCK < 64u
#define LEAN_LOOP_IO GP5_BLOCK            /* samples per call: the DSP block, 64 at most */
#else
#define LEAN_LOOP_IO 64u
#endif
#define LEAN_LOOP_HOP (LEAN_LOOP_IO / 2u)  /* samples per call at LEAN_LOOP_RATE */
#define LEAN_LOOP_G 16u                 /* samples a group: 2 words of steps */
#define LEAN_LOOP_N 128u                /* samples a chunk, the unit of position and undo: 8 groups */
#define LEAN_LOOP_CHUNK 72u             /* bytes a chunk: 8 B of first sample, filters and shifts, then its groups */
#define LEAN_LOOP_RING 180u             /* chunks of int16: longer than the A hold (1 s = 173 chunks) */
#define LEAN_LOOP_SEAM 1u               /* chunks recorded past the loop end, crossfaded into its start */
#define LEAN_LOOP_WORDS 181u            /* bitmap words: the chunks of half of stock's memory */
#ifndef LEAN_LOOP_HOT
#define LEAN_LOOP_HOT
#endif
#ifndef LEAN_LOOP_CMD
#define LEAN_LOOP_CMD LEAN_LOOP_HOT
#endif

enum lean_loop_state { LEAN_LOOP_EMPTY, LEAN_LOOP_RECORDING, LEAN_LOOP_PLAYING, LEAN_LOOP_OVERDUB, LEAN_LOOP_STOPPED };
enum lean_loop_cmd {
    LEAN_LOOP_A_PRESS = 1, LEAN_LOOP_A_RELEASE, LEAN_LOOP_A_HOLD, LEAN_LOOP_B_PRESS, LEAN_LOOP_B_HOLD,
    LEAN_LOOP_CANCEL, LEAN_LOOP_COMMIT
};

typedef struct {
    uint8_t *mem;
    uint32_t ring_idx[LEAN_LOOP_RING], cur[LEAN_LOOP_WORDS], latest[LEAN_LOOP_WORDS];
    uint32_t cap, half;                 /* chunks of audio; a chunk's second copy is at half */
    uint32_t len, pos, rec;
    uint32_t ring_head, ring_tail, ring_pending;
    uint8_t rd, state, tent, closing, seam_due, pending, layered, has_layer, undone, phase, rphase;
    uint8_t clk, mode, live, dub_open, dub_g0, commit_g, seam, wipe, copy;
    float gain, rec_level, play_level;
    float dec[6], up[6];                /* the halfbands' allpass states */
    uint32_t coder[7][4];               /* DPCM states: play, record, commit read and write, seam head, tail, fade */
    int32_t play[LEAN_LOOP_G], take[LEAN_LOOP_G];   /* the playing group; the group being recorded or overdubbed */
} lean_looper;

void lean_looper_init(lean_looper *l, uint8_t *mem, uint32_t bytes);
void lean_looper_command(lean_looper *l, int cmd);
/* io: the rig's samples in, the rig plus the loop out. */
void lean_looper_process(lean_looper *l, float *io);
float lean_looper_seconds(uint32_t chunks);
int lean_looper_can_undo(const lean_looper *l);
#endif
