/* Setting ids (control -> DSP, 0x7F10) and status words (DSP -> control, audio link) of the lean firmware. */
#ifndef LEAN_LINK_H
#define LEAN_LINK_H

#define LEAN_LOOP_BYTES 882048u          /* stock's loop region 0x29000000..0x290d757f */

enum { LEAN_ID_SLOT = 0x100, LEAN_ID_LOOPER = 0x300, LEAN_ID_LOOP_LEVELS, LEAN_ID_TUNER, LEAN_ID_TEMPO, LEAN_ID_EXP };
enum { LEAN_FIELD_MODEL, LEAN_FIELD_ON, LEAN_FIELD_KNOB };    /* LEAN_ID_SLOT + slot * 16 + field */
enum { LEAN_LINK_LOOP, LEAN_LINK_POS, LEAN_LINK_LEN, LEAN_LINK_REC, LEAN_LINK_CAP, LEAN_LINK_TUNER,
       LEAN_LINK_IN_PEAK, LEAN_LINK_OUT_PEAK };
#endif
