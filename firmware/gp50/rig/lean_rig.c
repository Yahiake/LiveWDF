/* The lean firmware's rig on the GP-50 DSP: the slots of lean_models.h in the patch's order. A Lite
 * slot plays an exported Lite (embedded/lite_player.h) from its own arena, a modulation or analog delay
 * embedded/mod_player.h from the same; the cab is a parallel second-order filter
 * (Bank 2008) fitted from a factory IR; the hall and plain Delay run on the control CPU (rig/lean_wet.c). Model data arrives in frames (lean_link.h)
 * between blocks; every arena, line and table is static, sized for the largest model the pack holds, so a block's
 * work is bounded by the slots alone. Each slot's cycles are counted per block for the budget bars. */
#include "../opengp5/lean_link.h"
#include "../ui/lean_models.h"
#include "../embedded/lite_player.h"
#ifndef GP5_HOST
float lite_expf(float x);               /* the maths' copy in code RAM (build.py player_object): from flash a knob's powf took
                                           26k cycles of a block; the modulations' LFOs take it too (the DSP's flash is full) */
#define expf lite_expf
#endif
#include "../embedded/mod_player.h"
#define LEAN_CAB_CODE GP5_CODE_RAM
#define LEAN_CAB_FAST GP5_FAST
#include "lean_cab.h"

#ifndef GP5_HOST
float lite_expf(float x);               /* the maths' copy in code RAM (build.py player_object): from flash a knob's powf took
                                           26k cycles of a block */
#define expf lite_expf
#endif
#if GP5_BLOCK <= 32
#define LEAN_STATUS_RAM GP5_CODE_RAM    /* from flash a status reply holds the main loop past what a 32-sample block leaves free */
#else
#define LEAN_STATUS_RAM
#endif
#define RIG_LITE_ARENA LEAN_RAM_ARENA
#if __has_include("../opengp5/nds32/lean_pack_limits.h")
#include "../opengp5/nds32/lean_pack_limits.h"
#else
#define RIG_DELAY_EXTRA LEAN_DELAY_EXTRA
#endif
#define RIG_ARENA(a) (rig_lite_arena + (a) * RIG_LITE_ARENA)
#define RIG_ROOM(a) ((a) == LEAN_LITE_SLOTS - 1u ? RIG_LITE_ARENA + RIG_DELAY_EXTRA : RIG_LITE_ARENA)

typedef struct {
    uint8_t token, on, engine, ready, warm, knob[LEAN_KNOBS];   /* warm: new data, one silent block still to run */
    uint16_t knob_new;                    /* bit k: knob k changed */
    uint8_t follow;                       /* a playing Lite's next layer to follow its knobs, + 1 (0: none) */
    float gain;
    uint32_t bytes, received, last, worst;
    lite_player *lite;
    mod_player *mod;
    uint8_t header[LEAN_BLOB_HEADER];
} rig_slot;

static rig_slot rig[LEAN_SLOTS];
static uint8_t rig_lite_arena[LEAN_LITE_SLOTS * RIG_LITE_ARENA + RIG_DELAY_EXTRA] __attribute__((aligned(8))) GP5_LARGE;
static float rig_mod_signals[MOD_SIGNALS][MOD_BLOCK];
static const uint8_t rig_lite_index[LEAN_SLOTS] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 0xFF, 9, 0xFF };
static lean_cab cab;
static lean_gate gate;
static uint8_t rig_hold = 1;                      /* silent until the first patch is in: the ADC start-up passes no full-scale samples */
static uint8_t rig_stale, rig_on_time;            /* after a hold, quiet until the run answers 8 blocks in a row (the first
                                                  * made under the hold, dry), at most 64: a change's late blocks and the
                                                  * exchanges they cost stay muted */
static uint8_t rig_order[LEAN_SLOTS] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11 };
static float rig_level = 1.0f, pedal_gain = 1.0f, hold_gain;
static uint32_t rig_total_worst;

static void rig_reset(void)
{
    for (unsigned s = 0; s < LEAN_SLOTS; s++) rig[s].token = LEAN_NO_TOKEN, rig[s].gain = 1.0f;
}

static void slot_knobs(rig_slot *s)
{
    if (s->engine == LEAN_ENGINE_LITE && s->lite)
        for (unsigned k = 0; k < LEAN_KNOBS; k++)
            if (s->knob_new >> k & 1u) lite_player_set_knob(s->lite, (int)k, (float)s->knob[k] / 255.0f);
    if (s->engine == LEAN_ENGINE_MOD && s->mod)
        for (unsigned k = 0; k < LEAN_KNOBS; k++)
            if (s->knob_new >> k & 1u) mod_player_set_knob(s->mod, (int)k, (float)s->knob[k] / 255.0f);
    if (s->engine == LEAN_ENGINE_CAB) s->gain = cab_level(s->knob[0]), cab_mix(&cab, s->knob);
    if (s->engine == LEAN_ENGINE_GATE) gate_knobs(&gate, s->knob[0], s->knob[1]);
}

static uint16_t rig_ctl;                  /* slots on the control CPU, one run in signal order (LEAN_CMD_ORDER) */
static uint8_t rig_early;                 /* the run's exchange may start with the block (lean_patch_early) */
/* a SLOT is answered after the first block that sets up and warms up nothing: the link is stop-and-wait, so the next
 * frame cannot arrive while a setup holds the block past the 16-byte receive FIFO */
static uint8_t rig_ack;
static __attribute__((cold, noinline)) void rig_ack_send(void) { rig_ack = 0; gp5_ack(); }
/* The control CPU's hall (rig/lean_wet.c) takes its feed at order index rig_wet_at and its wet, mono, comes back to it
 * LEAN_WET_LEAD samples later; LEAN_SLOTS: no device plays after it, the feed is the rig's output and the wet is added to
 * it in stereo */
static unsigned rig_wet_at = LEAN_SLOTS;
static float rig_wet_send[GP5_BLOCK];
static int32_t rig_wet_back[GP5_BLOCK];   /* this block's wet, 16-bit left | right << 16 (LEAN_WET_Q) */
/* quiet: held, or a slot's whole knob setup (a load's) has not run yet: a setup lands on a muted block, never on top of a
 * playing rig, so a load's first live block costs what the slots cost */
static struct { float x[GP5_BLOCK], out_gain; uint32_t total; unsigned at; int cabbed, knobbed, warmed, quiet; uint32_t knob_cycles; } run;

/* the slots in signal order from run.at up to the first in stop or the end */
GP5_CODE_RAM static void rig_slots(uint16_t stop)
{
    for (; run.at < LEAN_SLOTS && !(stop >> rig_order[run.at] & 1u); run.at++) {
        if (run.at == rig_wet_at) {
            float k = 0.5f / (LEAN_WET_Q * run.out_gain);
            for (unsigned n = 0; n < GP5_BLOCK; n++) {
                uint32_t w = (uint32_t)rig_wet_back[n];
                rig_wet_send[n] = run.out_gain * run.x[n];
                run.x[n] += k * ((float)(int16_t)w + (float)(int16_t)(w >> 16));
            }
        }
        rig_slot *s = &rig[rig_order[run.at]];
        uint32_t t0 = GP5_CYCLE_COUNT();
        if (s->follow && s->ready && !run.quiet && !run.knobbed && !run.warmed) {
            /* a playing Lite follows a knob over blocks, as a ramped control: one knob and the player's rest in a block,
             * then a layer a block; other knobs wait for the last layer, so a block holds one piece (LEAN_KNOB_CYCLES) */
            s->follow = lite_player_follow_layer(s->lite, s->follow - 1) ? s->follow + 1u : 0u;
            run.knobbed = 1 + rig_order[run.at];
        } else if (s->knob_new && s->ready && !run.knobbed && !run.warmed) {   /* one slot's knobs a block, held ones too: a patch's land before the hold drops */
            s->follow = s->engine == LEAN_ENGINE_LITE && !run.quiet;
            uint16_t later = s->follow ? s->knob_new & (s->knob_new - 1u) : 0u;
            s->knob_new ^= later;
            slot_knobs(s);
            if (s->follow) lite_player_follow_rest(s->lite);
            else if (s->engine == LEAN_ENGINE_LITE) lite_player_process(s->lite, run.x, 0);   /* a load's: every layer now, muted */
            s->knob_new = later, run.knobbed = 1 + rig_order[run.at];
#ifdef GP5_LATE_LATCH
            run.knob_cycles = GP5_CYCLE_COUNT() - t0;
            GP5_LAT_EXTRA[46u + run.quiet]++;
#endif
        }
        if (run.quiet && s->warm && s->ready && !s->knob_new && !run.warmed && !run.knobbed) {   /* a setup and a warm-up never share a block */
            /* a new device's first block runs muted, on silence: on the pedal a first block cost 2.5x the steady one
             * (Phase 90 60.6k against 23.7k), the emulator shows nothing */
            static float hush[GP5_BLOCK];
            memset(hush, 0, sizeof hush);
            if (s->engine == LEAN_ENGINE_LITE) lite_player_process(s->lite, hush, (int)GP5_BLOCK);
            if (s->engine == LEAN_ENGINE_MOD) mod_player_process(s->mod, hush, (int)GP5_BLOCK, rig_mod_signals);
            s->warm = 0, run.warmed = 1;
        }
        if (s->token == LEAN_NO_TOKEN || !s->on || !s->ready || run.quiet) { s->last = run.quiet ? GP5_CYCLE_COUNT() - t0 : 0u; run.total += s->last; continue; }
        if (s->engine == LEAN_ENGINE_LITE && rig_order[run.at] == LEAN_WAH)
            for (unsigned n = 0; n < GP5_BLOCK; n++) run.x[n] *= pedal_gain;   /* the treadle rides this slot: gain here, the wah curve in the player */
        switch (s->engine) {
        case LEAN_ENGINE_LITE:                    /* after the cab (an analog delay) the level is the cab's already */
            lite_player_process(s->lite, run.x, (int)GP5_BLOCK);
            if (!run.cabbed) run.out_gain = s->gain;
            break;
        case LEAN_ENGINE_CAB:
            cab_block(&cab, run.x, s->gain * run.out_gain);
            run.out_gain = 1.0f, run.cabbed = 1;
            break;
        case LEAN_ENGINE_GATE: gate_block(&gate, run.x); break;
        case LEAN_ENGINE_MOD: mod_player_process(s->mod, run.x, (int)GP5_BLOCK, rig_mod_signals); break;
        }
        s->last = GP5_CYCLE_COUNT() - t0;
        if (s->last > s->worst) s->worst = s->last;
        run.total += s->last;
    }
}

/* the block's input; nonzero when the rig before the run goes beyond its cost: the block is quiet (a hold, or a slot
 * set up whole or warmed) or a slot there takes a knob piece (LEAN_KNOB_CYCLES) */
static int rig_in(const float *in)
{
    unsigned moving = 0;
    for (unsigned n = 0; n < GP5_BLOCK; n++) run.x[n] = RIG_VOLTS * in[n];
    run.out_gain = 1.0f / RIG_VOLTS, run.total = 0, run.at = 0, run.cabbed = 0, run.knobbed = 0, run.warmed = 0, run.quiet = rig_hold || rig_stale;
    rig_stale -= rig_stale != 0;
    for (unsigned s = 0; s < LEAN_SLOTS; s++) run.quiet |= rig[s].ready && (rig[s].knob_new == 0xFFFFu || rig[s].warm);
    for (unsigned i = 0; i < LEAN_SLOTS && !(rig_ctl >> rig_order[i] & 1u); i++)
        moving |= rig[rig_order[i]].ready && (rig[rig_order[i]].follow || rig[rig_order[i]].knob_new);
    return run.quiet || moving;
}

/* the rig on the guitar (digital level) up to the control CPU's run: 1 when there is one, its input then in run.x */
static int rig_front(const float *in)
{
    rig_in(in);
    rig_slots(rig_ctl);
    return run.at < LEAN_SLOTS;
}

/* the rest of the rig on the run's output y (when there is a run) into out (digital level) */
GP5_CODE_RAM static void rig_back(const float *y, float *out)
{
    if (run.at < LEAN_SLOTS) memcpy(run.x, y, sizeof run.x);
    for (; run.at < LEAN_SLOTS && rig_ctl >> rig_order[run.at] & 1u; run.at++) {
        rig_slot *s = &rig[rig_order[run.at]];
        s->knob_new = 0, s->warm = 0, s->last = 0;
        if (s->engine == LEAN_ENGINE_LITE && s->token != LEAN_NO_TOKEN && s->on && !run.cabbed) run.out_gain = s->gain;
        if (s->engine == LEAN_ENGINE_CAB && s->token != LEAN_NO_TOKEN && s->on) run.out_gain = 1.0f, run.cabbed = 1;   /* the run's cab took the level */
    }
    rig_slots(0);
    if (rig_ack > (run.knobbed | run.warmed)) rig_ack_send();   /* knobbed, warmed: 0 or 1 + slot, 1 */
#ifdef GP5_LATE_LATCH
    /* the worst rig block since the status reset, slot by slot (latch extra 32..43; audio.h has 0..31), its total, and
     * the blocks since the rig went live | the slot whose knobs it set up (1 + slot, 0 none) << 8 | their cycles / 16 << 16 */
    static uint32_t after;
    after = run.quiet ? 0u : after < 255u ? after + 1u : after;
    if (run.total > rig_total_worst) {
        for (unsigned s = 0; s < LEAN_SLOTS; s++) GP5_LAT_EXTRA[32u + s] = rig[s].last;
        GP5_LAT_EXTRA[44] = run.total;
        GP5_LAT_EXTRA[45] = after | (uint32_t)run.knobbed << 8 | (run.knobbed ? run.knob_cycles >> 4 : 0u) << 16;
    }
#endif
    if (run.total > rig_total_worst) rig_total_worst = run.total;
    float target = run.quiet ? 0.0f : rig_level, step = (target - hold_gain) / GP5_BLOCK, g = hold_gain;
    for (unsigned n = 0; n < GP5_BLOCK; n++) g += step, out[n] = g * run.out_gain * run.x[n];
    hold_gain = target;
}

static void rig_wet_point(void)
{
    int after = 0;
    rig_wet_at = LEAN_SLOTS;
    for (unsigned i = LEAN_SLOTS; i-- > 0;) {
        const rig_slot *s = &rig[rig_order[i]];
        if (s->token == LEAN_NO_TOKEN) continue;
        if (s->engine != LEAN_ENGINE_HALL) after = 1;
        else if (after) rig_wet_at = i;
    }
}

static uint32_t rig_get32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

static int blob_check(rig_slot *s, unsigned arena)
{
    uint32_t magic = rig_get32(s->header), count = rig_get32(s->header + 8);
    if (s->engine == LEAN_ENGINE_LITE) {
        if (arena == 0xFFu || s->bytes - LEAN_BLOB_HEADER > RIG_ROOM(arena) || !lite_player_size(s->header, s->bytes)) return 0;
        s->lite = (lite_player *)(void *)RIG_ARENA(arena);
        lite_player_reset(s->lite);
        return 1;
    }
    if (s->engine == LEAN_ENGINE_MOD) {
        if (arena == 0xFFu || !mod_player_fits_parts(s->header, RIG_ARENA(arena), s->bytes, RIG_ROOM(arena))) return 0;
        s->mod = (mod_player *)(void *)RIG_ARENA(arena);
        mod_player_reset(s->mod);
        return 1;
    }
    if (s->engine == LEAN_ENGINE_CAB && magic == LEAN_CAB_MAGIC) return cab_load(&cab, count, s->bytes, s->knob);
    return 0;
}

/* a rig frame; 1 when it was one */
#ifndef GP5_HOST
__attribute__((noinline, optimize("Os")))
#endif
static int rig_command(uint32_t cmd, const uint8_t *p, uint32_t n)
{
    unsigned slot = n > 4u ? p[4] : LEAN_SLOTS;
    if (cmd == LEAN_CMD_STATUS) return 0;
    if (cmd == LEAN_CMD_HOLD && n >= 5u) {
        if (rig_hold && !p[4] && rig_ctl) rig_stale = 64u, rig_on_time = 0;
        rig_hold = p[4];
        return 1;
    }
    if (cmd == LEAN_CMD_ORDER && n >= 6u + LEAN_SLOTS) {
        unsigned seen = 0;
        for (unsigned i = 0; i < LEAN_SLOTS; i++) seen |= 1u << (p[4 + i] & 31u);
        if (seen == (1u << LEAN_SLOTS) - 1u) memcpy(rig_order, p + 4, LEAN_SLOTS);   /* only a whole permutation */
        uint16_t ctl = (uint16_t)(p[4 + LEAN_SLOTS] | p[5 + LEAN_SLOTS] << 8);
        for (unsigned s = 0; s < LEAN_SLOTS; s++)   /* off the control CPU: rig_back dropped its setup, it gets one here */
            if ((rig_ctl & ~ctl) >> s & 1u) rig[s].knob_new = 0xFFFFu, rig[s].warm = rig[s].ready;
        rig_ctl = ctl, rig_early = n > 6u + LEAN_SLOTS && p[6 + LEAN_SLOTS];
        rig_wet_point();
        return 1;
    }
    if (cmd == LEAN_CMD_KNOB && n >= 7u && slot < LEAN_SLOTS) {
        if (p[5] == LEAN_KNOB_ON) rig[slot].on = p[6];
        else if (p[5] < LEAN_KNOBS) rig[slot].knob[p[5]] = p[6], rig[slot].knob_new |= (uint16_t)(1u << p[5]);
        return 1;
    }
    if (cmd == LEAN_CMD_CAB_MIX && n >= 10u && slot < LEAN_SLOTS) {
        uint32_t at = p[5], count = (n - 6u) / 4u, mixes = LEAN_CAB_STEPS * (1u + 2u * cab.sections);
        if (rig[slot].engine == LEAN_ENGINE_CAB && rig[slot].ready && count <= 2u && at + count <= mixes) {
            memcpy(cab.blob + 3u * cab.sections + at, p + 6, 4u * count);
            if (at + count == mixes) rig[slot].knob_new |= 2u;
        }
        return 1;
    }
    if (cmd < LEAN_CMD_BLOB_BEGIN || cmd > LEAN_CMD_SLOT || slot >= LEAN_SLOTS) return 0;
    rig_slot *s = &rig[slot];
    unsigned arena = rig_lite_index[slot];
    if (cmd == LEAN_CMD_BLOB_BEGIN && n >= 12u) {
        s->ready = 0;
        s->engine = p[5];
        s->token = p[6];
        s->bytes = rig_get32(p + 8);
        s->received = 0;
    } else if (cmd == LEAN_CMD_BLOB_DATA && n >= 12u) {
        uint32_t at = rig_get32(p + 8), len = n - 12u;
        int arenas = s->engine == LEAN_ENGINE_LITE || s->engine == LEAN_ENGINE_MOD;
        uint8_t *dst = arenas && arena != 0xFFu ? RIG_ARENA(arena) : s->engine == LEAN_ENGINE_CAB ? (uint8_t *)cab.blob : 0;
        uint32_t room = arenas ? RIG_ROOM(arena) : sizeof cab.blob;
        if (!dst || at != s->received || at + len > s->bytes) return 1;
        for (uint32_t i = 0; i < len; i++, at++) {
            if (!(i & 63u)) gp5_yield();
            if (at < LEAN_BLOB_HEADER) s->header[at] = p[12 + i];
            else if (at - LEAN_BLOB_HEADER < room) dst[at - LEAN_BLOB_HEADER] = p[12 + i];
        }
        s->received = at;
    } else if (cmd == LEAN_CMD_BLOB_END && !s->ready) {   /* a repeated END would check a slot that plays */
        gp5_yield();
        int ready = s->received == s->bytes && blob_check(s, arena);
        gp5_hold();                                 /* ready last: the block may run the slot from here */
        s->knob_new = ready ? 0xFFFFu : 0u, s->warm = (uint8_t)ready, s->ready = (uint8_t)ready;
        gp5_release();
    } else if (cmd == LEAN_CMD_SLOT && n >= 12u + LEAN_KNOBS) {
        if (rig_ack) return rig_ack = 0, 1;                 /* a resend while it waits (no block ran): no second setup */
        uint8_t engine = p[7];
        s->on = p[6];
        if (p[5] != s->token || engine != s->engine) {    /* a model without data: gate, delay, hall, or none */
            s->token = p[5];
            s->engine = engine;
            s->ready = s->token != LEAN_NO_TOKEN && engine != LEAN_ENGINE_LITE && engine != LEAN_ENGINE_CAB && engine != LEAN_ENGINE_MOD;
        }
        for (unsigned k = 0; k < LEAN_KNOBS; k++) s->knob[k] = p[8 + k];
        uint32_t g = rig_get32(p + 8 + LEAN_KNOBS);
        memcpy(&s->gain, &g, 4);
        s->worst = 0;
        s->knob_new = 0xFFFFu;
        rig_wet_point();
        rig_ack = 1;
    }
    return 1;
}

LEAN_STATUS_RAM static void rig_status(uint32_t *w)
{
    w[LEAN_ST_TOTAL_WORST] = rig_total_worst;
    w[LEAN_ST_LATE] = GP5_LATE_BLOCKS;
    /* slots ready | on with a model << 12 | held << 24 | in a hold's stale blocks << 25 | 1 + the first ready slot
     * still to set up or warm up << 26: why a rig plays nothing */
    unsigned wait = 0;
    w[LEAN_ST_READY] = (uint32_t)rig_hold << 24 | (uint32_t)(rig_stale != 0u) << 25;
    for (unsigned s = 0; s < LEAN_SLOTS; s++) {
        w[LEAN_ST_READY] |= (uint32_t)rig[s].ready << s | (uint32_t)(rig[s].on && rig[s].token != LEAN_NO_TOKEN) << (12u + s);
        if (!wait && rig[s].ready && (rig[s].knob_new == 0xFFFFu || rig[s].warm)) wait = 1u + s;
        w[LEAN_ST_SLOT + 2u * s] = rig[s].last;
        w[LEAN_ST_SLOT + 2u * s + 1u] = rig[s].worst;
    }
    w[LEAN_ST_READY] |= (uint32_t)wait << 26;
}
