/* Lean firmware: every control's edges (debounced by the board) to press types for the map (pedal_map.h), timings
 * from gp50-looper-tuner.md §4. A press is reported at once (the looper acts on it). A control of a chord row
 * confirms it as its short when the chord window passes or it is let go, and its partner landing inside the window
 * makes the chord and cancels it, so patch changes wait only the window; any other control's short is its release
 * before its hold. While all of the power hold's controls are down, they report nothing more. */
#ifndef LEAN_INPUT_H
#define LEAN_INPUT_H
#include <stdint.h>
#include "pedal_map.h"

#define LEAN_IN_CHORD_MS 50u
#define LEAN_IN_SHORT_MS 600u
#define LEAN_IN_LONG_MS 1000u
#define LEAN_IN_HINT_MS 300u
#define LEAN_IN_NONE (-1)

/* an event: its press type and its control, or a chord's two controls, the lower first (pedal_map's controls) */
#define LEAN_IN_EVENT(press, a, b) ((press) << 8 | (b) << 4 | (a))

typedef struct {
    uint32_t t_down[PEDAL_CONTROLS], t_chord;
    uint16_t down, held, swallow, chord, q[16];         /* chord: the chord held, as its event's controls; 0 none */
    uint8_t pending, hinted, long_fired, head, tail;    /* pending: 1 + the chord control whose short waits */
} lean_input;

void lean_in_edge(lean_input *f, unsigned control, int down, uint32_t ms);
void lean_in_tick(lean_input *f, uint32_t ms);
int lean_in_next(lean_input *f);                                 /* LEAN_IN_NONE when empty */
void lean_in_swallow(lean_input *f, unsigned control);           /* drop the rest of its and its partners' presses */
#endif
