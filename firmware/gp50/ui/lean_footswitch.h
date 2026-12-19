/* Lean firmware: every control's edges (debounced by the board) to press types for the map (pedal_map.h), timings
 * from gp50-looper-tuner.md §4. A press is reported at once (the looper acts on it). A control of a chord row
 * confirms it as its short when the chord window passes or it is let go, and its partner landing inside the window
 * makes the chord and cancels it, so patch changes wait only the window; any other control's short is its release
 * before its hold. While all of the power hold's controls are down, they report nothing more. */
#ifndef LEAN_FOOTSWITCH_H
#define LEAN_FOOTSWITCH_H
#include <stdint.h>
#include "pedal_map.h"

#define LEAN_FS_CHORD_MS 50u
#define LEAN_FS_SHORT_MS 600u
#define LEAN_FS_LONG_MS 1000u
#define LEAN_FS_HINT_MS 300u

/* an event: its press type and its control, or the two controls of a chord row */
#define LEAN_FS_EVENT(press, a, b) ((press) << 8 | (b) << 4 | (a))
enum {                                  /* the names test_gp50_lean.c checks */
    LEAN_FS_NONE = -1,
    LEAN_FS_A_PRESS = LEAN_FS_EVENT(PEDAL_ON_PRESS, PEDAL_CTL_FS_A, PEDAL_CTL_FS_A),
    LEAN_FS_B_PRESS = LEAN_FS_EVENT(PEDAL_ON_PRESS, PEDAL_CTL_FS_B, PEDAL_CTL_FS_B),
    LEAN_FS_A_COMMIT = LEAN_FS_EVENT(PEDAL_ON_SHORT, PEDAL_CTL_FS_A, PEDAL_CTL_FS_A),
    LEAN_FS_B_COMMIT = LEAN_FS_EVENT(PEDAL_ON_SHORT, PEDAL_CTL_FS_B, PEDAL_CTL_FS_B),
    LEAN_FS_B_RELEASE = LEAN_FS_EVENT(PEDAL_ON_RELEASE, PEDAL_CTL_FS_B, PEDAL_CTL_FS_B),
    LEAN_FS_B_HOLD = LEAN_FS_EVENT(PEDAL_ON_LONG, PEDAL_CTL_FS_B, PEDAL_CTL_FS_B),
    LEAN_FS_CANCEL = LEAN_FS_EVENT(PEDAL_ON_CANCEL, PEDAL_CTL_FS_A, PEDAL_CTL_FS_B),
    LEAN_FS_CHORD_HINT = LEAN_FS_EVENT(PEDAL_ON_HINT, PEDAL_CTL_FS_A, PEDAL_CTL_FS_B),
    LEAN_FS_CHORD_SHORT = LEAN_FS_EVENT(PEDAL_ON_SHORT, PEDAL_CTL_FS_A, PEDAL_CTL_FS_B),
    LEAN_FS_CHORD_LONG = LEAN_FS_EVENT(PEDAL_ON_LONG, PEDAL_CTL_FS_A, PEDAL_CTL_FS_B)
};

typedef struct {
    uint32_t t_down[PEDAL_CONTROLS], t_chord;
    uint16_t down, held, swallow, chord, q[16];         /* chord: the chord held, as its event's controls; 0 none */
    uint8_t pending, hinted, long_fired, head, tail;    /* pending: 1 + the chord control whose short waits */
} lean_fs;

void lean_fs_edge(lean_fs *f, unsigned control, int down, uint32_t ms);
void lean_fs_tick(lean_fs *f, uint32_t ms);
int lean_fs_next(lean_fs *f);                                    /* LEAN_FS_NONE when empty */
void lean_fs_swallow(lean_fs *f, unsigned control);              /* drop the rest of its and its partners' presses */
#endif
