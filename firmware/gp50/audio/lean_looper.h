/* GP-50 one-button looper (gp50-looper-tuner.md, row E29). Runs on the DSP after the rig ("Post"): it records the
 * rig's output, so a loop keeps its sound when the patch changes, and its playback is summed before the master level.
 *
 * Storage: 22.05 kHz mono (2:1 halfband) split into 4 bands by a 48-tap PQMF (Bluetooth SBC's scheme), 128-sample
 * self-contained blocks of LEAN_LOOP_BLOCK_BYTES: a scale per band, then each band's samples with the bits given to
 * the loudest bands (the allocation follows from the scales). Overdubs mix in the band domain. In stock's 882,048 B at
 * 0x29000000 that is 120 s, 60 s with undo (stock: 20 s of int16). The second half of the memory holds the last overdub
 * as its own layer while the loop is at most half the memory long, which gives undo/redo; longer loops overdub in place.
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
#if defined(GP5_BLOCK) && GP5_BLOCK < 64u
#define LEAN_LOOP_IO GP5_BLOCK            /* samples per call: the DSP block, 64 at most */
#else
#define LEAN_LOOP_IO 64u
#endif
#define LEAN_LOOP_HOP (LEAN_LOOP_IO / 2u)  /* samples per call at LEAN_LOOP_RATE */
#define LEAN_LOOP_COLS (LEAN_LOOP_HOP / 4u)     /* columns per band per call, of a codec block's 32 */
#define LEAN_LOOP_N 128u                /* samples per codec block: 32 per band */
#define LEAN_LOOP_BLOCK_BYTES 42u       /* 2.625 bit/sample: the comparison is in gp50-looper-2026-12-09/README.md */
#define LEAN_LOOP_RING 180u             /* codec blocks: longer than the A hold (1 s = 173 blocks) */
#define LEAN_LOOP_SEAM 1u               /* blocks recorded past the loop end, crossfaded into its start */
#define LEAN_LOOP_TAPS 31u
#define LEAN_LOOP_QMF 48u
#define LEAN_LOOP_WORDS 328u            /* layer bitmap words: half of stock's memory */
#ifndef LEAN_LOOP_HOT
#define LEAN_LOOP_HOT
#endif

#define LEAN_LOOP_JOBS 8u
#define LEAN_LOOP_STEPS ((48u * LEAN_LOOP_IO + 255u) / 256u)   /* codec steps a call: 48 a codec block, more than its encode and two merges */

typedef struct { uint8_t b[LEAN_LOOP_BLOCK_BYTES + 2u], sc[4], band; uint16_t at[4], bits[4]; float step[4][2], off[4][2]; } lean_loop_dec;
typedef struct { const char *op; uint8_t *dst; const uint8_t *src; } lean_loop_job;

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
    uint8_t rd, state, prev, tent, closing, seam_due, pending, layered, has_layer, undone, phase, rphase;
    float gain, rec_level, play_level;
    float dec_hist[LEAN_LOOP_TAPS - 1u + 64u], int_hist[LEAN_LOOP_HOP + 16u];
    float ana_hist[LEAN_LOOP_QMF - 1u + LEAN_LOOP_HOP], syn_acc[LEAN_LOOP_QMF + LEAN_LOOP_HOP];
    float rec_b[LEAN_LOOP_N], dub_b[LEAN_LOOP_N];   /* band-major: band k at k * 32 */
    lean_loop_dec play[2], dec;                 /* the playing block and its layer; a job's block being decoded */
    lean_loop_job job[LEAN_LOOP_JOBS];          /* the codec's byte work in order, a few steps a call */
    uint8_t jobs, job_at, play_layer, enc_band, held_busy;
    uint8_t enc_b[LEAN_LOOP_BLOCK_BYTES], enc_sc[4], *enc_o;
    unsigned enc_bits[4], enc_have;
    uint32_t enc_acc;
    float held[LEAN_LOOP_N], work[LEAN_LOOP_N];  /* a finished block waiting for its encode; a job's mix */
} lean_looper;

void lean_looper_init(lean_looper *l, uint8_t *mem, uint32_t bytes);
void lean_looper_command(lean_looper *l, int cmd);
/* io: the rig's 64 samples in, the rig plus the loop out. */
void lean_looper_process(lean_looper *l, float *io);
float lean_looper_seconds(uint32_t blocks);
int lean_looper_can_undo(const lean_looper *l);
#endif
