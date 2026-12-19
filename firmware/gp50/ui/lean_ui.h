/* GP-50 lean firmware: the on-device interface (rows E25, E29). Screens: play (the rig), knobs, device picker,
 * looper, tuner. Input comes as panel events, the picture goes into a LEAN_W x LEAN_H frame in the panel's own pixel
 * format (gp5_color); the board layer sends the changed rows.
 *
 *   Play     PARA turn: device, push: its knobs (empty slot: pick), hold: device on/off;
 *            L / M / R: the device's active row of knobs; DRUM: assign mode, then A / B / the jack's switch takes
 *            the device's on / off
 *   Knobs    all of the device's knobs, three a row; PARA turn: active row, push: pick a device; DRUM: assign mode,
 *            PARA turn picks a knob, then A / B / the jack's switch toggles it between its value now and the one it
 *            is turned to while switched on (the switch's LED red: on, green: off)
 *   Global   In / Out / USB level, A4, "Adjusted for", Exp jack (a volume pedal, the Wah's treadle, one switch, or two
 *            for patch down / up, which frees A and B for assigning; heel / toe calibration), Reverse (the two)
 *   Pick     PARA turn / push: choose, each priced by what it adds to the one bar of both processors; one that
 *            does not fit is refused with a message
 *   anywhere FS A / B: patch down / up, A + B short: tuner, A + B held 1 s: looper, DRUM: tap tempo (but above),
 *            DRUM held: metronome, SAVE: store the patch, EXIT: back to play
 *   Metro    L: tempo (the patch's), M: beats per bar, R: level; PARA push: start / stop, DRUM: tap tempo
 *   Looper   see lean_looper.h; PARA turn: patch down / up, L: record level, R: play level, A + B held: leave
 *   Tuner    any footswitch: leave, PARA push: mute / bypass */
#ifndef LEAN_UI_H
#define LEAN_UI_H
#include <stdint.h>

#ifdef GP5_SCREEN_W                        /* the board's panel: the GP-50's, or one the simulator tries */
#define LEAN_W GP5_SCREEN_W
#define LEAN_H GP5_SCREEN_H
#else
#define LEAN_W 160
#define LEAN_H 128
#endif

enum lean_knob_id { LEAN_LEFT, LEAN_MIDDLE, LEAN_RIGHT };
enum lean_button_id { LEAN_BUTTON_DRUM, LEAN_BUTTON_EXIT, LEAN_BUTTON_GLOBAL, LEAN_BUTTON_SAVE };

void lean_ui_init(void);
void lean_ui_tick(uint32_t ms);                          /* every 10 ms */
void lean_ui_footswitch(unsigned action, unsigned sw, unsigned press, uint32_t ms);   /* FOOT, LOOP (sw 0 = A, 1 = B), TUNER, LOOPER */
void lean_ui_knob(unsigned knob, int detents);
void lean_ui_para_turn(int detents);
void lean_ui_para_move(int detents);      /* turned while pushed: the device along the rig */
void lean_ui_para_click(void);
void lean_ui_para_hold(void);
void lean_ui_button(unsigned button, uint32_t ms);       /* pressed */
void lean_ui_drum(unsigned action, uint32_t ms);         /* TAP, ASSIGN or METRONOME */
void lean_ui_global(int hold, uint32_t ms);              /* the Global button: a click opens the global page, a hold the factory rigs */
void lean_ui_expression(uint8_t value);
void lean_ui_jack(unsigned line, int down);              /* a switch on the EXP/FS jack: 0 tip, 1 ring */
unsigned lean_ui_context(void);                          /* the map's context (pedal_map.h) of the screen shown */
int lean_ui_patch(unsigned n);                           /* load patch n as a footswitch would; 0: refused */
/* Draw the whole screen into fb when something changed; returns 1 if it did. */
int lean_ui_render(uint16_t *fb);
#endif
