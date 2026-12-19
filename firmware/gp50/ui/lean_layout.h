/* The lean UI's layout from the panel size: compact below 200 px on the short side (the GP-50's 160 x 128, pixel
 * for pixel), roomy from 200 (larger fonts, knobs, icons and rows). Every position hangs from an edge, the centre
 * or a third of the width, so one drawing path serves every pedal. */
#ifndef LEAN_LAYOUT_H
#define LEAN_LAYOUT_H
#include "lean_ui.h"
#include "lean_icons.h"

#define ROOMY ((LEAN_W < LEAN_H ? LEAN_W : LEAN_H) >= 200)
#define PX(compact, roomy) (ROOMY ? (roomy) : (compact))

#define F_SMALL (ROOMY ? &gp5_font_sans_16 : &gp5_font_sans_12)     /* labels, lists, hints */
#define F_MAIN (ROOMY ? &gp5_font_sans_20 : &gp5_font_sans_12)      /* the patch line, values beside knobs */
#define F_TITLE (ROOMY ? &gp5_font_sans_20 : &gp5_font_sans_16)     /* page titles, the device's name */
#define F_VALUE (ROOMY ? &gp5_font_sans_32 : &gp5_font_sans_20)     /* the play page's knob values */
#define F_HUGE (ROOMY ? &gp5_font_sans_40 : &gp5_font_sans_32)      /* looper state, tempo */
#define NOTE_SCALE PX(1, 2)                                         /* the tuner's note: sans_40 this many times */

#define MARGIN PX(3, 6)
#define RIGHT (LEAN_W - MARGIN)
#define TITLE_RULE PX(18, 24)                                       /* the line under a page's title */
#define TOP (TITLE_RULE + 2)
#define FOOT_Y (LEAN_H - PX(16, 22))                                /* the Load bar's text */
#define HINT_RULE (LEAN_H - PX(19, 26))
#define HINT_Y (LEAN_H - PX(17, 23))
#define COL(i) (((2 * (i) + 1) * LEAN_W + 3) / 6)                  /* centre of the i-th third */
#define COL_W (LEAN_W / 3)
#define NAME_W (COL_W - PX(3, 12))

#define KNOB_R PX(9, 13)
#define KNOB_ROW_H PX(44, 60)
#define KNOB_ROWS ((FOOT_Y - TOP) / KNOB_ROW_H)
#define SECTION_H PX(20, 28)
#define LIST_ROW_H PX(18, 26)
#define LIST_ROWS ((FOOT_Y - 2 - TOP) / LIST_ROW_H)

#define RIG_Y PX(20, 32)
#define ICON_SCALE PX(1, 2)                                         /* the rig strip's largest; fewer if they don't fit */
#define RIG_RULE (RIG_Y + LEAN_ICON_H * ICON_SCALE + 5)
#define BATTERY_X (LEAN_W - 23)
#endif
