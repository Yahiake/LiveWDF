/* GP-50 lean firmware: the models stored on the pedal (lean_pack.c, written by tools/pack_models.py), the patch format,
 * and the DSP budget. Admission is embedded/rig_budget.h's rig_fits (owner 12-03: a patch or a pick that does not fit
 * is refused, never loaded with slots bypassed); a slot that is switched off keeps its cost reserved, so switching it on
 * never needs a check. Costs are the cost table's worst emulated slots per block times the cycles per slot measured on
 * the pedal with the hot code in the 128 KB bank (E23, 12-08); the reserve is the looper's worst block (E29) and the
 * block I/O, in the same units. */
#ifndef LEAN_MODELS_H
#define LEAN_MODELS_H
#include <stdint.h>

#define LEAN_BLOCK_CYCLES 278464u       /* DSP cycles per 64 samples at 44.1 kHz */
#define LEAN_CYCLES_PER_KSLOT 2590u     /* cycles per 1000 emulated slots, code and state in the 128 KB bank */
/* Measured on the pedal (E30, image 11, Champ Clean): the block outside the rig (platform, USB audio, audio link,
 * fw_process, idle looper) and the looper's typical (overdub) and worst (record -> play) blocks. The rig may take what
 * leaves the steady block at the headroom and the looper's worst block under 100 %. */
#define LEAN_OVERHEAD_CYCLES 35200u
#define LEAN_LOOPER_CYCLES 19100u
#define LEAN_LOOPER_WORST_CYCLES 88000u
#define LEAN_RAM_ARENA 7680u            /* per Lite slot: the largest Lite (5150 III) is 7556 B; ten fit the 128 KB bank */

/* the slots in the desktop's default order (ChainSlots.h circuitSlots, defaultOrder), modulation and EQ in the amp's
 * effects loop as there; each circuit slot offers its desktop list */
enum lean_kind { LEAN_GATE, LEAN_WAH, LEAN_COMP, LEAN_DRIVE, LEAN_DIST, LEAN_AMP, LEAN_MOD, LEAN_EQ, LEAN_POWER, LEAN_CAB,
                 LEAN_DELAY, LEAN_REVERB, LEAN_KINDS };
#define LEAN_SLOTS LEAN_KINDS
#define LEAN_LITE_SLOTS 10u             /* every slot but the cab and reverb can play a Lite: an arena each on the DSP */
#define LEAN_KNOBS 11u                  /* the most knobs a model in the pack has (pack_models.py checks) */
#define LEAN_NO_MODEL 0xFFu

typedef struct {
    const char *name;
    uint8_t kind, engine, knobs;
    uint32_t slots;                     /* worst emulated slots per block */
    uint32_t ram;
    float gain;                         /* a Lite's output to the rig's digital level */
    const uint8_t *data;                /* model data sent to the DSP (Lite blob, cab sections), or 0 */
    uint32_t bytes;
    const char *knob_name[LEAN_KNOBS];  /* in the plugin card's order, L / M / R a row of three */
    uint8_t knob_default[LEAN_KNOBS];
} lean_model;

/* A device switch with a Lite per throw (pack_models.py's switch groups) stays one model on the picker: its stepped
 * knob carries the throw and a lean_switch row points at it, the fitted throws following in lean_pack.c as hidden
 * member rows (their throw byte past their knobs). Turning the knob plays that throw's member — its own Lite, gain
 * and knob table, the desktop's Lite switch reloading at the new throw; a throw without a fit rides the nearest
 * member's Lite below it, never Full. */
typedef struct {
    uint8_t model, knob, throws;        /* the device's model row, its stepped knob, its throw count */
    const char *const *name;            /* throw names in knob order */
    const uint8_t member[32];           /* the model that plays each throw (its own fit, else the nearest below) */
} lean_switch;
extern const lean_switch lean_switch_table[];
extern const unsigned lean_switch_count;

unsigned lean_throw_of(unsigned model);      /* a member row's throw, or 0xFFu when it is not a member */
const lean_switch *lean_switch_of(unsigned model);       /* a model's switch (membership by throw byte), or 0 */
unsigned lean_throw_member(unsigned model, unsigned t);  /* the row that plays throw t: its fit, the nearest below */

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
    uint8_t order[LEAN_SLOTS];          /* the slots in signal order; delay and reverb stay last (the control CPU's) */
} lean_patch;

/* lean_global.cab_for picks the amp the pedal plays through: 0 none, else lean_playback_table[v - 1], whose correction
 * (pack_models.py) the control CPU refits into the cab's own sections, so it costs the DSP nothing. */
#define LEAN_ADJUST_POINTS 48u
#define LEAN_ADJUST_SECTIONS 8u          /* the pack's cab fit; a cab with more plays unadjusted */
typedef struct {
    const char *name;
    float correction[2u * LEAN_ADJUST_POINTS];   /* re, im at lean_adjust_w (radians per sample) */
} lean_playback;

extern const lean_model lean_model_table[];
extern const unsigned lean_model_count;
extern const uint32_t lean_pack_id;
extern const lean_patch lean_factory[];
extern const unsigned lean_factory_count;
extern const float lean_adjust_w[LEAN_ADJUST_POINTS];
extern const lean_playback lean_playback_table[];
extern const unsigned lean_playback_count;
extern const char *const lean_kind_name[LEAN_KINDS];

uint32_t lean_model_cycles(unsigned model);               /* 0 for none */
uint32_t lean_budget_limit(void);                         /* cycles a patch may take */
uint32_t lean_patch_cycles(const lean_patch *p);
/* The cycles p would take with `model` (or LEAN_NO_MODEL) in `slot`; *fits says whether it is admitted. */
uint32_t lean_budget_try(const lean_patch *p, unsigned slot, unsigned model, int *fits);
unsigned lean_cycles_pct(uint32_t cycles);                /* percent of a block, rounded up */
void lean_slot_set(lean_slot *s, unsigned model);        /* the model with its default knobs, on */
/* cab model data (lean_link.h) with every transparency step's mixes refitted to the cab times playback amp p's correction */
void lean_cab_adjust(const uint8_t *cab, unsigned p, uint8_t *out);
#endif
