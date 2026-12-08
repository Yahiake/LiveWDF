/* GP-50 lean firmware: the models stored on the pedal, the patch format, and the DSP budget arithmetic.
 * Budget rule (gp50-link-device.md §3, owner 12-03): a patch is admitted when its slots' worst-case cycles plus
 * the fixed I/O cost and the looper reserve stay under LEAN_HEADROOM_PCT of a block; a patch or a pick that does
 * not fit is refused, never loaded with slots bypassed. A slot that is switched off keeps its cost reserved, so
 * switching it on never needs a check. */
#ifndef LEAN_MODELS_H
#define LEAN_MODELS_H
#include <stdint.h>

#define LEAN_BLOCK_CYCLES 278464u       /* DSP cycles per 64 samples at 44.1 kHz */
#define LEAN_HEADROOM_PCT 85u
/* The looper may start at any moment (gp50-looper-tuner.md §3). Its worst block, overdub with a layer merge at 12-bit,
 * is 14.4k Thumb slots on the emulated M4: 9 % of a block at the guessed 1.6 cycles a slot, rounded up. */
#define LEAN_LOOPER_RESERVE_PCT 9u
#define LEAN_IO_CYCLES 6000u            /* stub: codec, link and level, until the DWT count on the pedal */

enum lean_kind { LEAN_GATE, LEAN_COMP, LEAN_DRIVE, LEAN_DIST, LEAN_AMP, LEAN_MOD, LEAN_EQ, LEAN_CAB, LEAN_DELAY,
                 LEAN_REVERB, LEAN_KINDS };
#define LEAN_SLOTS LEAN_KINDS           /* the fixed Lite-only slot order, one slot per kind */
#define LEAN_KNOBS 6u
#define LEAN_NO_MODEL 0xFFu

typedef struct {
    const char *name;
    uint8_t kind;
    uint8_t knobs;
    uint32_t worst_cycles;              /* per block; stub until the Lite budget stream measures them */
    const char *knob_name[LEAN_KNOBS];  /* the three most useful first: L / M / R */
    uint8_t knob_default[LEAN_KNOBS];
} lean_model;

enum lean_exp { LEAN_EXP_VOLUME, LEAN_EXP_WAH, LEAN_EXP_OFF, LEAN_EXP_MODES };

typedef struct {
    uint8_t model, on, knob[LEAN_KNOBS];
} lean_slot;

typedef struct {
    char name[14];
    uint8_t exp;
    uint8_t level;
    uint16_t bpm10;                     /* tap tempo, tenths of a BPM */
    lean_slot slot[LEAN_SLOTS];
} lean_patch;

extern const lean_model lean_model_table[];
extern const unsigned lean_model_count;
extern const char *const lean_kind_name[LEAN_KINDS];

uint32_t lean_budget_limit(void);                         /* cycles a patch may take */
uint32_t lean_patch_cycles(const lean_patch *p);          /* slots + I/O */
/* The cycles p would take with `model` (or LEAN_NO_MODEL) in `slot`; *fits says whether it is admitted. */
uint32_t lean_budget_try(const lean_patch *p, unsigned slot, unsigned model, int *fits);
unsigned lean_cycles_pct(uint32_t cycles);                /* percent of a block, rounded up */
void lean_slot_set(lean_slot *s, unsigned model);        /* the model with its default knobs, on */
#endif
