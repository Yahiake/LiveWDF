/* The lean UI's layout from the panel size, for lean_ui.c after its fonts. Two densities: compact (the GP-50's
 * 160 x 128, pixel for pixel) and roomy, the same pages in the next larger fonts, taken when the play page's stack of
 * lines fits the panel in them. Positions come from the fonts' line heights, an edge, the centre or a third of the
 * width; the density pairs below are the only numbers that differ. */
#ifndef LEAN_LAYOUT_H
#define LEAN_LAYOUT_H
#include "lean_ui.h"
#include "lean_icons.h"

_Static_assert(LEAN_W >= 160 && LEAN_H >= 128, "the compact layout fills 160 x 128 exactly");

/* the play page from the top: patch line, rig strip of k-size icons, rule, device line, knob names, values, bars, Load */
#define PLAY_H(main, title, small, value, k) ((main)->h + 4 + (k) * LEAN_ICON_H + 6 + (title)->base + 4 + (small)->base \
                                              + 1 + (value)->base + 5 + (small)->base / 4 + 5 + (small)->h)
#define ROOMY_ICONS 2
#define ROOMY (LEAN_W * gp5_font_sans_12.base >= 160 * gp5_font_sans_16.base && LEAN_H >= PLAY_H(&gp5_font_sans_20, \
               &gp5_font_sans_20, &gp5_font_sans_16, &gp5_font_sans_32, ROOMY_ICONS))
#define PX(compact, roomy) (ROOMY ? (roomy) : (compact))

#define F_SMALL PX(&gp5_font_sans_12, &gp5_font_sans_16)     /* labels, lists, hints */
#define F_MAIN PX(&gp5_font_sans_12, &gp5_font_sans_20)      /* the patch line, values beside knobs */
#define F_TITLE PX(&gp5_font_sans_16, &gp5_font_sans_20)     /* page titles, the device's name */
#define F_VALUE PX(&gp5_font_sans_20, &gp5_font_sans_32)     /* the play page's knob values */
#define F_HUGE PX(&gp5_font_sans_32, &gp5_font_sans_40)      /* looper state, tempo */
#define F_BIG_KNOB (&gp5_font_sans_24)                       /* values beside the larger knobs */
#define MARGIN PX(3, 6)
#define ICON_SCALE PX(1, ROOMY_ICONS)                        /* the rig strip's largest, and the battery's */
#define NOTE_SCALE PX(1, 2)                                  /* the tuner's note: the largest font this many times */
#define KNOB_SIZES PX(1, 2)                                  /* roomy: larger knobs where a page's rows fit */
#define DEVICE_X PX(44, 64)                                  /* the play page's device name, right of its kind */
#define TUNER_IDLE_Y(centred) PX(28, centred)                /* the tuner's "--" */

#define RIGHT (LEAN_W - MARGIN)
#define COL(i) (((2 * (i) + 1) * LEAN_W + 3) / 6)          /* centre of the i-th third */
#define COL_W (LEAN_W / 3)
#define NAME_W (COL_W - MARGIN)
#define METER_W (COL_W - MARGIN)                             /* the input meter's 50 dB */
#define TITLE_RULE (F_TITLE->base + 2)
#define TITLE_RIGHT_Y (F_TITLE->base - F_SMALL->base - 2)   /* small text right of a title */
#define TOP (TITLE_RULE + 2)
#define FOOT_Y (LEAN_H - F_SMALL->h)
#define HINT_RULE (FOOT_Y - 3)
#define HINT_Y (FOOT_Y - 1)
#define BAR_H (F_SMALL->base / 4)
#define MARK (F_SMALL->base / 2 - 1)                         /* a list's chosen-row square, the tuner's needle */
#define KNOB_R (F_SMALL->base * 3 / 4)
#define KNOB_ROW_H (2 * KNOB_R + F_SMALL->h + 10)
#define KNOB_ROWS ((FOOT_Y - TOP) / KNOB_ROW_H)
#define SECTION_H (F_SMALL->h + 4)
#define LIST_ROW_H (F_SMALL->h + 2)
#define LIST_ROWS ((FOOT_Y - 2 - TOP) / LIST_ROW_H)
#define RIG_Y (F_MAIN->h + 4)
#endif
