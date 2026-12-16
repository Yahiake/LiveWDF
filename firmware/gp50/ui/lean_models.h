/* GP-50 lean firmware: the models stored on the pedal (lean_pack.c, written by tools/pack_models.py), the patch format,
 * and the budget of both processors. Admission is embedded/rig_budget.h's rig_split (owner 12-03: a patch or a pick that does not fit
 * is refused, never loaded with slots bypassed); a slot that is switched off keeps its cost reserved, so switching it on
 * never needs a check. Costs are the cost table's worst emulated slots per block times the cycles per slot measured on
 * the pedal with the hot code in the 128 KB bank (E23, 12-08); the reserve is the block outside the rig, in the same
 * units. */
#ifndef LEAN_MODELS_H
#define LEAN_MODELS_H
#include <stdint.h>

#define LEAN_BLOCK_CYCLES 278464u       /* DSP cycles per 64 samples at 44.1 kHz */
#define LEAN_CYCLES_PER_KSLOT 2590u     /* cycles per 1000 emulated slots, code and state in the 128 KB bank */
/* Fitted on the pedal (12-10, session 17, image 52a: every factory patch idle, recording and playing, noise in;
 * device-costs-52a.json): a 32-sample block is the devices (their worst marks x 0.853: the worst blocks of different
 * slots don't coincide; tools/measured.json) plus a fixed part per window, idle 50.2k, playing 71.0k, recording
 * 80.9k (platform, audio link, start lag, status replies), rms error 2.4k. A patch takes the block less 10 %, less
 * twice the idle part per 64. The looper is reserved up front, outside every patch, so it can always record: its worst
 * state, the record -> play switch, 4.6k per 32, x 2 x 1.1 = 10.1k per 64 (its window over idle 3.2k per 32 once the
 * main loop runs from code RAM, session 25). */
#define LEAN_FIXED_CYCLES 100340u
#define LEAN_LOOP_CYCLES 10087u
/* A playing Lite follows a turned knob one piece a block (rig/lean_rig.c): the largest piece of the pack's Lites, Bassman
 * 5F6-A's five moving bands, 1,866 emulated slots per 32 (12-11), x 2 per 64; the cost table holds the steady block. */
#define LEAN_KNOB_CYCLES (2u * 1866u * LEAN_CYCLES_PER_KSLOT / 1000u)
/* The metronome (audio/lean_metronome.c) is reserved like the looper: its worst block, a click ringing through it, 476
 * emulated slots per 32 (12-11), x 2 per 64. */
#define LEAN_METRO_CYCLES (2u * 476u * LEAN_CYCLES_PER_KSLOT / 1000u)
#define LEAN_LIMIT_CYCLES (LEAN_BLOCK_CYCLES * 10u / 11u - LEAN_FIXED_CYCLES - LEAN_LOOP_CYCLES - LEAN_KNOB_CYCLES - LEAN_METRO_CYCLES)
#ifndef GP5_BLOCK
#define GP5_BLOCK 64u
#endif
#define LEAN_RAM_ARENA 7560u            /* per Lite slot: the largest Lite (5150 III) is 7556 B; ten fit the 128 KB bank */
#define LEAN_DELAY_EXTRA 4312u          /* the Delay slot's arena (the last) also holds a BBD delay: Carbon Copy 11,868 B */
/* A patch with slots on the control CPU (lean_patch.ctl): the DSP waits for the run's answer, which comes first in
 * the link's exchange; the wire's bytes up to it per 64 samples, 111 cycles a byte (SPI-1 divider 7) */
#define LEAN_OVF_WAIT_CYCLES ((40u + 4u * GP5_BLOCK) * 111u * 64u / GP5_BLOCK)
/* the DSP sends the run's input in the block's exchange, which ends before the block does: its time before the run and
 * the wire (firmware.json's link words and USB audio's, sync, pad) within nine tenths of the block, per 64 samples */
#define LEAN_PRE_CYCLES (LEAN_BLOCK_CYCLES * 9u / 10u - (36u + 4u * ((2u * GP5_BLOCK + 9u) / 8u * 8u + GP5_BLOCK)) * 111u * 64u / GP5_BLOCK)
/* With firmware.json's link_overlap the exchange starts with the block when that time ends LEAN_TX_MARGIN bytes before
 * the wire reaches the run's tag, the frame's last words but the input (lean_link.h LEAN_OVF_OUT, the USB record moved
 * ahead), so it hides that much of the wait; a longer one starts the exchange after it, as before. That time is the
 * placer's, known before the first block: the devices' table cost, one knob piece and rig_front's own work (978
 * emulated slots per 32, test/rig_emu.py), never the worst seen so far, which a louder note or a patch change passes. */
#define LEAN_TX_MARGIN 32u
#define LEAN_OVERLAP_CYCLES ((4u + 4u * ((2u * GP5_BLOCK + 9u) / 8u * 8u - 1u) - LEAN_TX_MARGIN) * 111u * 64u / GP5_BLOCK \
                             - LEAN_KNOB_CYCLES - 2u * 1000u * LEAN_CYCLES_PER_KSLOT / 1000u)
/* The control CPU, in its cycle counter's units (417,920 a 32-sample block), measured on the pedal (session 34, a pad
 * in the link's handler): the DSP misses the run's answer once the handler takes more than about 131k (130.3k answered,
 * 133.4k missed every block); the handler without a run 13.7k with the delay (Mod on) and the hall, 7,104 instructions
 * in the Andes simulator (test/ctl_bench.c), so 1.93 cycles an instruction there; with neither 1,141, the fixed part.
 * A run's instructions times 2.4 (1.8-2.3 measured) plus the hall's and the fixed part stay within nine
 * tenths of the 130k. Measured at 32 only. A run holds at most LEAN_OVF_MAX devices of at most LEAN_CTL_ARENA bytes. */
#define LEAN_CTL_CPI_X10 24u
/* A mod pedal runs far slower per instruction there: the pedal's handler marks (e9i, e14c) put Small Clone and CE-2 at
 * 4.5-5.5 cycles an instruction, so a run with one was admitted at about half its cost. */
#define LEAN_CTL_MOD_CPI_X10 55u
#define LEAN_CTL_WET_CPI_X100 193u
#define LEAN_CTL_WINDOW ((130000u * 9u / 10u - 1141u * LEAN_CTL_WET_CPI_X100 / 100u) * GP5_BLOCK / 32u)
#define LEAN_OVF_MAX 4u
#define LEAN_CTL_ARENA 12288u

/* the slots in the desktop's default order (ChainSlots.h circuitSlots, defaultOrder), modulation and EQ in the amp's
 * effects loop as there; each circuit slot offers its desktop list */
enum lean_kind { LEAN_GATE, LEAN_WAH, LEAN_COMP, LEAN_DRIVE, LEAN_DIST, LEAN_AMP, LEAN_MOD, LEAN_EQ, LEAN_POWER, LEAN_CAB,
                 LEAN_DELAY, LEAN_REVERB, LEAN_KINDS };
#define LEAN_SLOTS LEAN_KINDS
#define LEAN_LITE_SLOTS 10u             /* every slot but the cab and reverb can play a Lite: an arena each on the DSP */
#define LEAN_KNOBS 12u                  /* the most knobs a model in the pack has (pack_models.py checks) */
#define LEAN_NO_MODEL 0xFFFFu
typedef uint16_t lean_model_id;

typedef struct {
    const char *name;
    uint8_t kind, engine, knobs;
    lean_model_id cab;                  /* an amp's recommended cab (the desktop's suggestion), else LEAN_NO_MODEL */
    uint32_t slots;                     /* worst emulated slots per block */
    uint32_t ctl;                       /* on the control CPU: worst instructions per block, a knob move's included */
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
    lean_model_id model;                /* the device's model row */
    uint8_t knob, throws;
    const char *const *name;            /* throw names in knob order */
    const lean_model_id member[32];     /* the model that plays each throw (its own fit, else the nearest below) */
} lean_switch;
extern const lean_switch lean_switch_table[];
extern const unsigned lean_switch_count;

unsigned lean_throw_of(unsigned model);      /* a member row's throw, or 0xFFu when it is not a member */
const lean_switch *lean_switch_of(unsigned model);       /* a model's switch (membership by throw byte), or 0 */
unsigned lean_throw_member(unsigned model, unsigned t);  /* the row that plays throw t: its fit, the nearest below */

typedef struct {
    lean_model_id model;
    uint8_t on, knob[LEAN_KNOBS];
} lean_slot;

#define LEAN_SWITCHES 3u                /* footswitch A, B and the EXP/FS jack's switch */
#define LEAN_ASSIGN_BLOCK 0xFFu
/* a switch's control: slot + 1 (0: none), a knob or LEAN_ASSIGN_BLOCK (the slot on / off), the knob's other value */
typedef struct { uint8_t slot, knob, other, on; } lean_assign;

typedef struct {
    char name[14];
    uint8_t exp;
    uint8_t level;
    uint16_t bpm10;                     /* tap tempo, tenths of a BPM */
    lean_slot slot[LEAN_SLOTS];
    uint8_t order[LEAN_SLOTS];          /* the slots in signal order */
    uint16_t ctl;                       /* bit s: slot s plays on the control CPU (one run in signal order, pack_models.py) */
    lean_assign assign[LEAN_SWITCHES];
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
/* a pack whose saves named models by row (before saves named them by name): per old row this pack's row, then where
 * each of the old row's knobs is here (0xFF: gone) */
typedef struct { lean_model_id model; uint8_t knob[LEAN_KNOBS]; } lean_old_row;
typedef struct { uint32_t pack; unsigned count; const lean_old_row *row; } lean_old_pack;
extern const lean_old_pack lean_old_packs[];
extern const unsigned lean_old_pack_count;
extern const lean_patch lean_factory[];
extern const unsigned lean_factory_count;
extern const float lean_adjust_w[LEAN_ADJUST_POINTS];
extern const lean_playback lean_playback_table[];
extern const unsigned lean_playback_count;
extern const char *const lean_kind_name[LEAN_KINDS];

/* One budget over both processors, one bar: its 100 % is the DSP's limit and the control CPU's window together, each
 * device counted where it plays (on the control CPU at its cycles there times the DSP's limit over the window), the
 * DSP's wait for a run's answer included. Where each plays is lean_patch_place's (rig_split), as the packer places. */
uint32_t lean_model_cycles(unsigned model);               /* on the DSP; 0 for none */
uint32_t lean_model_ctl_cycles(unsigned model);           /* on the control CPU per block; 0 for none */
uint32_t lean_budget_limit(void);                         /* the bar's 100 % */
uint32_t lean_patch_cycles(const lean_patch *p);          /* on the bar */
/* The bar p would take with `model` (or LEAN_NO_MODEL) in `slot`; *fits says whether it is admitted. */
uint32_t lean_budget_try(const lean_patch *p, unsigned slot, unsigned model, int *fits);
unsigned lean_cycles_pct(uint32_t cycles);                /* percent of the bar, rounded up */
uint16_t lean_patch_place(const lean_patch *p);           /* lean_patch.ctl: the slots the control CPU plays */
int lean_patch_early(const lean_patch *p);                /* its run's exchange starts with the block (LEAN_OVERLAP_CYCLES) */
uint32_t lean_slot_bar(const lean_patch *p, unsigned slot, uint32_t *before);   /* its share, *before: the bar's part
                                                                                 * ahead of it in signal order */
void lean_slot_set(lean_slot *s, unsigned model);        /* the model with its default knobs, on */
unsigned lean_switch_knob_of(const lean_switch *sw, unsigned model);
int lean_turn_switch(lean_slot *s, unsigned knob, int detents);
/* cab model data (lean_link.h) with every transparency step's mixes refitted to the cab times playback amp p's correction */
void lean_cab_adjust(const uint8_t *cab, unsigned p, uint8_t *out);
#endif
