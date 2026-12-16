/* GP-50 lean firmware: footswitch A and B edges (debounced by the board) to events, timings from
 * gp50-looper-tuner.md §4. A press is reported at once (the looper acts on it) and confirmed as a COMMIT when the
 * chord window passes or the switch is let go; the other switch landing inside the window makes a chord and
 * CANCELs it. Patch mode acts on the COMMIT, so its only added latency is the window. */
#ifndef LEAN_FOOTSWITCH_H
#define LEAN_FOOTSWITCH_H
#include <stdint.h>

#define LEAN_FS_CHORD_MS 50u
#define LEAN_FS_SHORT_MS 600u
#define LEAN_FS_LONG_MS 1000u
#define LEAN_FS_HINT_MS 300u
#define LEAN_FS_HOLD_A_MS 1000u
#define LEAN_FS_HOLD_B_MS 1500u

enum lean_fs_event {
    LEAN_FS_NONE,
    LEAN_FS_A_PRESS, LEAN_FS_B_PRESS,
    LEAN_FS_A_COMMIT, LEAN_FS_B_COMMIT,
    LEAN_FS_CANCEL,                     /* the other switch joined: undo what the press did */
    LEAN_FS_A_RELEASE, LEAN_FS_B_RELEASE,
    LEAN_FS_A_HOLD, LEAN_FS_B_HOLD,
    LEAN_FS_CHORD_HINT, LEAN_FS_CHORD_SHORT, LEAN_FS_CHORD_LONG
};

typedef struct {
    uint32_t t_down[2], t_chord;
    uint8_t down[2], pending, chord, hinted, long_fired, held[2];
    uint8_t q[16], head, tail;
} lean_fs;

void lean_fs_edge(lean_fs *f, unsigned sw, int down, uint32_t ms);   /* sw: 0 = A, 1 = B */
void lean_fs_tick(lean_fs *f, uint32_t ms);
int lean_fs_next(lean_fs *f);                                        /* LEAN_FS_NONE when empty */
#endif
