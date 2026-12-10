/* The lean firmware's rig on the GP-50 DSP: the slots of lean_models.h in the patch's order. A Lite
 * slot plays an exported Lite (embedded/lite_player.h) from its own arena, a modulation or analog delay
 * embedded/mod_player.h from the same; the cab is a parallel second-order filter
 * (Bank 2008) fitted from a factory IR; delay and hall run on the control CPU (rig/lean_wet.c). Model data arrives in frames (lean_link.h)
 * between blocks; every arena, line and table is static, sized for the largest model the pack holds, so a block's
 * work is bounded by the slots alone. Each slot's cycles are counted per block for the budget bars. */
#include "../opengp5/lean_link.h"
#include "../ui/lean_models.h"
#include "../../../embedded/lite_player.h"
#ifndef GP5_HOST
float lite_expf(float x);               /* the maths' copy in code RAM (build.py player_object): from flash a knob's powf took
                                           26k cycles of a block; the modulations' LFOs take it too (the DSP's flash is full) */
#define expf lite_expf
#endif
#include "../../../embedded/mod_player.h"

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
#define RIG_DELAY_EXTRA 4216u   /* the Delay slot's arena (the last) also holds an analog delay's BBD cells */
#define RIG_ARENA(a) (rig_lite_arena + (a) * RIG_LITE_ARENA)
#define RIG_ROOM(a) ((a) == LEAN_LITE_SLOTS - 1u ? RIG_LITE_ARENA + RIG_DELAY_EXTRA : RIG_LITE_ARENA)
/* ADC full scale at the jack over the plugin's Instrument full scale (-18 dBFS sine = 77.5 mV rms, 0.8706 V peak), so the
 * models hear a guitar as the plugin does. ES7243 AVDD/3.3 = 1 Vrms at 3.3 V with stock's PGA (0x08 = 0x11) gives 1.26 V
 * peak, but the owner's playing reads 24 dB lower at the ADC than in his desktop takes (12-09): the front end attenuates. */
#define RIG_VOLTS (15.848932f * 1.26f / 0.8706f)

typedef struct {
    uint8_t model, on, engine, ready, warm, knob[LEAN_KNOBS];   /* warm: new data, one silent block still to run */
    uint16_t knob_new;                    /* bit k: knob k changed */
    float gain;
    uint32_t bytes, received, last, worst;
    lite_player *lite;
    mod_player *mod;
    uint8_t header[LEAN_BLOB_HEADER];
} rig_slot;

typedef struct { float g1, g2, g3, n1, n2; } cab_section;

static rig_slot rig[LEAN_SLOTS];
static uint8_t rig_lite_arena[LEAN_LITE_SLOTS * RIG_LITE_ARENA + RIG_DELAY_EXTRA] __attribute__((aligned(8))) GP5_LARGE;
static float rig_mod_signals[MOD_SIGNALS][MOD_BLOCK];
static const uint8_t rig_lite_index[LEAN_SLOTS] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 0xFF, 9, 0xFF };
static struct { float direct; cab_section s[LEAN_CAB_SECTIONS]; } cab_data;
static float cab_blob[LEAN_CAB_SECTIONS * 3u + LEAN_CAB_STEPS * (1u + 2u * LEAN_CAB_SECTIONS + 2u * LEAN_CAB_ALLPASS)] GP5_LARGE;   /* poles, mixes, all-passes */
static float cab_to[1u + 2u * LEAN_CAB_SECTIONS];         /* the mix the knobs ask for, reached over a few blocks */
static float cab_state[LEAN_CAB_SECTIONS][2];
static float allpass[2u * LEAN_CAB_ALLPASS], allpass_to[2u * LEAN_CAB_ALLPASS], allpass_state[2];   /* a1, a2 */
static uint32_t cab_sections;
static float gate_env, gate_gain, gate_at;
static uint32_t gate_open;
static uint8_t rig_hold = 1;                      /* silent until the first patch is in: the ADC start-up passes no full-scale samples */
static uint8_t rig_order[LEAN_SLOTS] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11 };
static float rig_level = 1.0f, pedal_gain = 1.0f, hold_gain;
static uint32_t rig_total_worst;

GP5_CODE_RAM static void cab_block(float *x, float level)
{
    static float y[GP5_BLOCK];
    /* a 32nd of the way a block: a whole new cab (Adjusted for) glides in without a click, a quarter clicked */
    cab_data.direct += 0.03125f * (cab_to[0] - cab_data.direct);
    for (unsigned i = 0; i < cab_sections; i++) {
        cab_data.s[i].n1 += 0.03125f * (cab_to[1u + 2u * i] - cab_data.s[i].n1);
        cab_data.s[i].n2 += 0.03125f * (cab_to[2u + 2u * i] - cab_data.s[i].n2);
    }
    for (unsigned i = 0; i < 2u * LEAN_CAB_ALLPASS; i++) allpass[i] += 0.03125f * (allpass_to[i] - allpass[i]);
    for (unsigned n = 0; n < GP5_BLOCK; n++) y[n] = cab_data.direct * x[n];
    for (unsigned i = 0; i < cab_sections; i += 2u) {        /* two sections a pass, as the Lite player pairs them */
        cab_section c = cab_data.s[i], d = cab_data.s[i + 1u];   /* v2 = s2 + g v1, as mod_sect_step */
        float cg = c.g3 / c.g2, dg = d.g3 / d.g2, cn1 = c.n1 + c.n2 * cg, dn1 = d.n1 + d.n2 * dg;
        float s1 = cab_state[i][0], s2 = cab_state[i][1], t1 = cab_state[i + 1u][0], t2 = cab_state[i + 1u][1];
        cg *= 2.0f, dg *= 2.0f;
        for (unsigned n = 0; n < GP5_BLOCK; n++) {
            float v1 = c.g1 * s1 + c.g2 * (x[n] - s2), w1 = d.g1 * t1 + d.g2 * (x[n] - t2);
            y[n] += cn1 * v1 + c.n2 * s2 + dn1 * w1 + d.n2 * t2;
            s1 = 2.0f * v1 - s1, s2 += cg * v1, t1 = 2.0f * w1 - t1, t2 += dg * w1;
        }
        cab_state[i][0] = s1, cab_state[i][1] = s2, cab_state[i + 1u][0] = t1, cab_state[i + 1u][1] = t2;
    }
    float a1 = allpass[0], a2 = allpass[1], d1 = allpass_state[0], d2 = allpass_state[1];
    for (unsigned n = 0; n < GP5_BLOCK; n++) {               /* Tightness moves only the phase, as the plugin's CabShape */
        float v = y[n], o = a2 * v + d1;
        d1 = a1 * (v - o) + d2, d2 = v - a2 * o;
        x[n] = level * o;
    }
    allpass_state[0] = d1, allpass_state[1] = d2;
}

GP5_CODE_RAM static void gate_block(float *x)
{
    const float open_at = gate_at;
    for (unsigned n = 0; n < GP5_BLOCK; n++) {
        float a = x[n] < 0.0f ? -x[n] : x[n];
        gate_env += (a > gate_env ? 0.2f : 0.0005f) * (a - gate_env);
        gate_open = gate_open ? gate_env > 0.7f * open_at : gate_env > open_at;
        gate_gain += (gate_open ? 0.01f : 0.0002f) * ((float)gate_open - gate_gain);
        x[n] *= gate_gain;
    }
}

static void rig_reset(void)
{
    for (unsigned s = 0; s < LEAN_SLOTS; s++) rig[s].model = LEAN_NO_MODEL, rig[s].gain = 1.0f;
}

static void cab_step(const float *table, unsigned n, uint8_t knob, float *to)
{
    float t = (float)knob * ((float)(LEAN_CAB_STEPS - 1u) / 255.0f), f;
    unsigned k = (unsigned)t;
    if (k >= LEAN_CAB_STEPS - 1u) k = LEAN_CAB_STEPS - 2u;
    f = t - (float)k;
    const float *a = table + k * n, *b = a + n;
    for (unsigned i = 0; i < n; i++) to[i] = a[i] + f * (b[i] - a[i]);
}

GP5_CODE_RAM static void cab_mix(const uint8_t *knob)        /* transparency's mix, tightness's all-passes */
{
    unsigned n = 1u + 2u * cab_sections;
    cab_step(cab_blob + 3u * cab_sections, n, knob[1], cab_to);
    cab_step(cab_blob + 3u * cab_sections + LEAN_CAB_STEPS * n, 2u * LEAN_CAB_ALLPASS, knob[2], allpass_to);
}

static void slot_knobs(rig_slot *s)
{
    if (s->engine == LEAN_ENGINE_LITE && s->lite)
        for (unsigned k = 0; k < LEAN_KNOBS; k++)
            if (s->knob_new >> k & 1u) lite_player_set_knob(s->lite, (int)k, (float)s->knob[k] / 255.0f);
    if (s->engine == LEAN_ENGINE_MOD && s->mod)
        for (unsigned k = 0; k < LEAN_KNOBS; k++)
            if (s->knob_new >> k & 1u) mod_player_set_knob(s->mod, (int)k, (float)s->knob[k] / 255.0f);
    if (s->engine == LEAN_ENGINE_CAB) s->gain = expf(((float)s->knob[0] - 128.0f) * (12.0f / 128.0f * 0.115129255f)), cab_mix(s->knob);
    if (s->engine == LEAN_ENGINE_GATE) gate_at = 1e-5f * expf((float)s->knob[0] * (3.0f / 255.0f * 2.30258509f));   /* -100..-40 dB of a volt */
}

static uint16_t rig_ctl;                  /* slots on the control CPU, one run in signal order (LEAN_CMD_ORDER) */
/* quiet: held, or a slot's whole knob setup (a load's) has not run yet: a setup lands on a muted block, never on top of a
 * playing rig, so a load's first live block costs what the slots cost */
static struct { float x[GP5_BLOCK], out_gain; uint32_t total; unsigned at; int cabbed, knobbed, warmed, quiet; uint32_t knob_cycles; } run;

/* the slots in signal order from run.at up to the first in stop or the end */
GP5_CODE_RAM static void rig_slots(uint16_t stop)
{
    for (; run.at < LEAN_SLOTS && !(stop >> rig_order[run.at] & 1u); run.at++) {
        rig_slot *s = &rig[rig_order[run.at]];
        uint32_t t0 = GP5_CYCLE_COUNT();
        if (s->knob_new && s->ready && !run.knobbed && !run.warmed) {   /* one slot's knobs a block, held ones too: a patch's land before the hold drops */
            slot_knobs(s);
            if (s->engine == LEAN_ENGINE_LITE) lite_player_process(s->lite, run.x, 0);   /* its layers follow the knobs now */
            s->knob_new = 0, run.knobbed = 1 + rig_order[run.at];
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
        if (s->model == LEAN_NO_MODEL || !s->on || !s->ready || run.quiet) { s->last = run.quiet ? GP5_CYCLE_COUNT() - t0 : 0u; run.total += s->last; continue; }
        if (s->engine == LEAN_ENGINE_LITE && rig_order[run.at] == LEAN_WAH)
            for (unsigned n = 0; n < GP5_BLOCK; n++) run.x[n] *= pedal_gain;   /* the treadle rides this slot: gain here, the wah curve in the player */
        switch (s->engine) {
        case LEAN_ENGINE_LITE:                    /* after the cab (an analog delay) the level is the cab's already */
            lite_player_process(s->lite, run.x, (int)GP5_BLOCK);
            if (!run.cabbed) run.out_gain = s->gain;
            break;
        case LEAN_ENGINE_CAB:
            cab_block(run.x, s->gain * run.out_gain);
            run.out_gain = 1.0f, run.cabbed = 1;
            break;
        case LEAN_ENGINE_GATE: gate_block(run.x); break;
        case LEAN_ENGINE_MOD: mod_player_process(s->mod, run.x, (int)GP5_BLOCK, rig_mod_signals); break;
        }
        s->last = GP5_CYCLE_COUNT() - t0;
        if (s->last > s->worst) s->worst = s->last;
        run.total += s->last;
    }
}

/* the rig on the guitar (digital level) up to the control CPU's run: 1 when there is one, its input then in run.x */
static int rig_front(const float *in)
{
    for (unsigned n = 0; n < GP5_BLOCK; n++) run.x[n] = RIG_VOLTS * in[n];
    run.out_gain = 1.0f / RIG_VOLTS, run.total = 0, run.at = 0, run.cabbed = 0, run.knobbed = 0, run.warmed = 0, run.quiet = rig_hold;
    for (unsigned s = 0; s < LEAN_SLOTS; s++) run.quiet |= rig[s].ready && (rig[s].knob_new == 0xFFFFu || rig[s].warm);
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
        if (s->engine == LEAN_ENGINE_LITE && s->model != LEAN_NO_MODEL && s->on && !run.cabbed) run.out_gain = s->gain;
    }
    rig_slots(0);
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

static uint32_t rig_get32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

static int blob_check(rig_slot *s, unsigned arena)
{
    uint32_t magic = rig_get32(s->header), count = rig_get32(s->header + 8);
    if (s->engine == LEAN_ENGINE_LITE) {
        if (arena == 0xFFu || s->bytes - LEAN_BLOB_HEADER > RIG_LITE_ARENA || !lite_player_size(s->header, s->bytes)) return 0;
        s->lite = (lite_player *)(void *)RIG_ARENA(arena);
        lite_player_reset(s->lite);
        return 1;
    }
    if (s->engine == LEAN_ENGINE_MOD) {
        if (arena == 0xFFu || !mod_player_fits(s->header, s->bytes, RIG_ROOM(arena))) return 0;
        s->mod = (mod_player *)(void *)RIG_ARENA(arena);
        mod_player_reset(s->mod);
        return 1;
    }
    if (s->engine == LEAN_ENGINE_CAB && magic == LEAN_CAB_MAGIC && count <= LEAN_CAB_SECTIONS && !(count & 1u)
        && s->bytes == LEAN_BLOB_HEADER + 4u * (3u * count + LEAN_CAB_STEPS * (1u + 2u * count + 2u * LEAN_CAB_ALLPASS))) {
        cab_sections = count;
        for (unsigned i = 0; i < count; i++) {
            cab_data.s[i].g1 = cab_blob[3u * i], cab_data.s[i].g2 = cab_blob[3u * i + 1u], cab_data.s[i].g3 = cab_blob[3u * i + 2u];
            cab_state[i][0] = cab_state[i][1] = 0.0f;
        }
        cab_mix(s->knob);
        memcpy(allpass, allpass_to, sizeof allpass), memset(allpass_state, 0, sizeof allpass_state);
        cab_data.direct = cab_to[0];
        for (unsigned i = 0; i < count; i++) cab_data.s[i].n1 = cab_to[1u + 2u * i], cab_data.s[i].n2 = cab_to[2u + 2u * i];
        return 1;
    }
    return 0;
}

/* a rig frame; 1 when it was one */
static int rig_command(uint32_t cmd, const uint8_t *p, uint32_t n)
{
    unsigned slot = n > 4u ? p[4] : LEAN_SLOTS;
    if (cmd == LEAN_CMD_STATUS) return 0;
    if (cmd == LEAN_CMD_HOLD && n >= 5u) { rig_hold = p[4]; return 1; }
    if (cmd == LEAN_CMD_ORDER && n >= 6u + LEAN_SLOTS) {
        unsigned seen = 0;
        for (unsigned i = 0; i < LEAN_SLOTS; i++) seen |= 1u << (p[4 + i] & 31u);
        if (seen == (1u << LEAN_SLOTS) - 1u) memcpy(rig_order, p + 4, LEAN_SLOTS);   /* only a whole permutation */
        uint16_t ctl = (uint16_t)(p[4 + LEAN_SLOTS] | p[5 + LEAN_SLOTS] << 8);
        for (unsigned s = 0; s < LEAN_SLOTS; s++)   /* off the control CPU: rig_back dropped its setup, it gets one here */
            if ((rig_ctl & ~ctl) >> s & 1u) rig[s].knob_new = 0xFFFFu, rig[s].warm = rig[s].ready;
        rig_ctl = ctl;
        return 1;
    }
    if (cmd == LEAN_CMD_KNOB && n >= 7u && slot < LEAN_SLOTS) {
        if (p[5] == LEAN_KNOB_ON) rig[slot].on = p[6];
        else if (p[5] < LEAN_KNOBS) rig[slot].knob[p[5]] = p[6], rig[slot].knob_new |= (uint16_t)(1u << p[5]);
        return 1;
    }
    if (cmd == LEAN_CMD_CAB_MIX && n >= 10u && slot < LEAN_SLOTS) {
        uint32_t at = p[5], count = (n - 6u) / 4u, mixes = LEAN_CAB_STEPS * (1u + 2u * cab_sections);
        if (rig[slot].engine == LEAN_ENGINE_CAB && rig[slot].ready && count <= 2u && at + count <= mixes) {
            memcpy(cab_blob + 3u * cab_sections + at, p + 6, 4u * count);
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
        s->model = p[6];
        s->bytes = rig_get32(p + 8);
        s->received = 0;
    } else if (cmd == LEAN_CMD_BLOB_DATA && n >= 12u) {
        uint32_t at = rig_get32(p + 8), len = n - 12u;
        int arenas = s->engine == LEAN_ENGINE_LITE || s->engine == LEAN_ENGINE_MOD;
        uint8_t *dst = arenas && arena != 0xFFu ? RIG_ARENA(arena) : s->engine == LEAN_ENGINE_CAB ? (uint8_t *)cab_blob : 0;
        uint32_t room = arenas ? RIG_ROOM(arena) : sizeof cab_blob;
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
        if (!s->ready) gp5_log("rig: slot %u model %u refused (%u of %u bytes)", slot, s->model, (unsigned)s->received, (unsigned)s->bytes);
    } else if (cmd == LEAN_CMD_SLOT && n >= 12u + LEAN_KNOBS) {
        uint8_t engine = p[7];
        s->on = p[6];
        if (p[5] != s->model || engine != s->engine) {    /* a model without data: gate, delay, hall, or none */
            s->model = p[5];
            s->engine = engine;
            s->ready = s->model != LEAN_NO_MODEL && engine != LEAN_ENGINE_LITE && engine != LEAN_ENGINE_CAB && engine != LEAN_ENGINE_MOD;
        }
        for (unsigned k = 0; k < LEAN_KNOBS; k++) s->knob[k] = p[8 + k];
        uint32_t g = rig_get32(p + 8 + LEAN_KNOBS);
        memcpy(&s->gain, &g, 4);
        s->worst = 0;
        s->knob_new = 0xFFFFu;

    }
    return 1;
}

LEAN_STATUS_RAM static void rig_status(uint32_t *w)
{
    w[LEAN_ST_TOTAL_WORST] = rig_total_worst;
    w[LEAN_ST_LATE] = GP5_LATE_BLOCKS;
    w[LEAN_ST_READY] = 0;
    for (unsigned s = 0; s < LEAN_SLOTS; s++) {
        w[LEAN_ST_READY] |= (uint32_t)rig[s].ready << s;
        w[LEAN_ST_SLOT + 2u * s] = rig[s].last;
        w[LEAN_ST_SLOT + 2u * s + 1u] = rig[s].worst;
    }
}
