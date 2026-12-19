/* Control half of the lean firmware on the OpenGP5 platform API: panel events into lean_ui, its frame out in strips,
 * the engine interface to the DSP. The rig goes as frames (lean_link.h): a slot whose model has data (a Lite, a cab)
 * is uploaded from the pack in flash (lean_pack.c) under a hold that mutes the output, then every changed slot's state;
 * between them the status is polled. Looper, tuner, tempo and EXP go as settings. */
#include "gp5_firmware.h"
#include <stddef.h>
#include "gp5_math.c"                 /* this processor has no C library: the platform's maths */
#include "../../ui/lean_ui.c"
#include "../../ui/lean_input.c"
#include "../../ui/lean_models.c"
#include "../../audio/lean_looper.c"
#include "../../audio/lean_tuner.c"
#include "../lean_link.h"
#include "../../rig/lean_wet.c"
#pragma GCC push_options
#pragma GCC optimize ("O2")                /* the overflow Lites: -Os costs the player about a third more */
#include "../../embedded/lite_player.c"
#include "../../embedded/mod_player.h"
#include "../../rig/lean_cab.h"
#pragma GCC pop_options

#define STRIP_ROWS (7680u / 2u / LEAN_W)   /* rows sent per main-loop pass: 7.7 KB, the platform's guidance */
#define STATUS_MS 50u

static uint16_t frame[LEAN_W * LEAN_H];
static uint32_t row_hash[LEAN_H];
static uint8_t row_dirty[LEAN_H];
static struct { uint16_t id; uint32_t value; } queue[64];   /* settings for the DSP, in order */
static unsigned q_head, q_tail;
static lean_patch rig_want;                /* what the DSP should play */
static lean_model_id dsp_model[LEAN_SLOTS];  /* whose data the DSP holds per slot */
static uint16_t slot_dirty;
static uint8_t hold_sent, status_reset, order_dirty;
static uint16_t knob_dirty[LEAN_SLOTS];    /* bit k: knob k, bit 15: on / off */
static unsigned blob_slot;
static int32_t blob_at = -1;               /* the current upload: -1 = not begun */
static uint8_t last[LEAN_BLOB_CHUNK + 16u];
static unsigned last_n, resend, fails;
static uint16_t dropped;                   /* frames dropped unanswered (8 bits) | the last one's command << 8 */
static uint32_t quiet_until;              /* after a frame went unanswered three times: the UI loop keeps running */
static uint32_t status_next;
static uint32_t status[LEAN_STATUS_WORDS];
static uint8_t held_reset;
#ifdef GP5_SPI_SWEEP
static uint32_t spi_sweep[16];             /* the DSP's SPI-1 clock sweep (0x7F0F), polled with the status */
#endif
static float cab_adjusted[(LEAN_BLOB_HEADER + 4u * (3u * LEAN_ADJUST_SECTIONS + LEAN_CAB_STEPS * (1u + 2u * LEAN_ADJUST_SECTIONS + 2u * LEAN_CAB_ALLPASS))) / 4u];
static int cab_mix_at = -1;                /* the cab's mixes still to stream to the DSP while it plays, from this one */
static uint8_t cab_for, cab_for_new;       /* the global "Adjusted for" (lean_global), changed since the last frame */

static void send(uint32_t id, uint32_t value)
{
    if (q_head - q_tail >= 64u) return;
    queue[q_head % 64u].id = (uint16_t)id;
    queue[q_head % 64u].value = value;
    q_head++;
}

static void put32(uint8_t *p, uint32_t v) { for (unsigned i = 0; i < 4u; i++) p[i] = (uint8_t)(v >> (8u * i)); }

static unsigned head(uint8_t *p, unsigned cmd, unsigned len)
{
    p[0] = (uint8_t)cmd; p[1] = (uint8_t)(cmd >> 8); p[2] = (uint8_t)len; p[3] = (uint8_t)(len >> 8);
    return len;
}

/* the cab adjusted for the amp it plays through (lean_cab_adjust), or the model's own data */
static const uint8_t *model_data(unsigned s)
{
    const lean_model *m = &lean_model_table[rig_want.slot[s].model];
    return m->engine == LEAN_ENGINE_CAB && cab_for && m->bytes <= sizeof cab_adjusted
           ? (const uint8_t *)cab_adjusted : m->data;
}

static int cab_refit(void)                /* 1: the cab slot holds a cab */
{
    unsigned m = rig_want.slot[LEAN_CAB].model;
    if (m >= lean_model_count || lean_model_table[m].engine != LEAN_ENGINE_CAB) return 0;
    if (cab_for && lean_model_table[m].bytes <= sizeof cab_adjusted) lean_cab_adjust(lean_model_table[m].data, cab_for - 1u, (uint8_t *)cab_adjusted);
    return 1;
}

static int needs_data(unsigned s)
{
    unsigned m = rig_want.slot[s].model;
    return m < lean_model_count && lean_model_table[m].data && dsp_model[s] != m && !(rig_want.ctl >> s & 1u);
}

static uint8_t slot_token(unsigned model)
{
    return model < lean_model_count ? (uint8_t)(model % LEAN_NO_TOKEN) : LEAN_NO_TOKEN;
}

/* The patch's slots on the control CPU, in signal order: their Lites and mod pedals play here in on_block on the DSP's
 * block, which comes back with its tag; set up in the main loop, which the link's interrupt never runs inside of. */
static uint8_t ovf_arena[LEAN_OVF_MAX][LEAN_CTL_ARENA] __attribute__((aligned(8)));
static struct { uint8_t slot, engine, knob[LEAN_KNOBS]; lite_player *lite; mod_player *mod; } ovf[LEAN_OVF_MAX];
static lean_cab ovf_cab;                       /* the cab and gate when they are in the run (rig/lean_cab.h, as the DSP's) */
static lean_gate ovf_gate;
static float ovf_cab_level;
static volatile uint8_t ovf_cab_remix;         /* "Adjusted for" refitted the cab: its mixes glide over in on_block */
static float ovf_sig[MOD_SIGNALS][MOD_BLOCK];
static volatile uint8_t ovf_count, ovf_busy;   /* busy: a new run is being set up, the DSP's old one is answered dry */

static void ovf_knob(unsigned i, unsigned k, uint8_t v)
{
    ovf[i].knob[k] = v;
    if (ovf[i].mod) mod_player_set_knob(ovf[i].mod, (int)k, (float)v / 255.0f);
    else if (ovf[i].lite) lite_player_set_knob(ovf[i].lite, (int)k, (float)v / 255.0f);
    else if (ovf[i].engine == LEAN_ENGINE_CAB) ovf_cab_level = cab_level(ovf[i].knob[0]), cab_mix(&ovf_cab, ovf[i].knob);
    else if (ovf[i].engine == LEAN_ENGINE_GATE) gate_knobs(&ovf_gate, ovf[i].knob[0], ovf[i].knob[1]);
}

/* the level the DSP's rig hands the cab: the last playing Lite's before it, as lean_rig.c's run.out_gain */
static float cab_in_gain(void)
{
    float g = 1.0f / RIG_VOLTS;
    for (unsigned i = 0; i < LEAN_SLOTS && rig_want.order[i] != LEAN_CAB; i++) {
        const lean_slot *s = &rig_want.slot[rig_want.order[i]];
        if (s->model < lean_model_count && s->on && lean_model_table[s->model].engine == LEAN_ENGINE_LITE) g = lean_model_table[s->model].gain;
    }
    return g;
}

static void ovf_setup(void)
{
    unsigned n = 0;
    ovf_busy = 1;
    ovf_count = 0;
    for (unsigned i = 0; i < LEAN_SLOTS && n < LEAN_OVF_MAX; i++) {
        unsigned s = rig_want.order[i], m = rig_want.slot[s].model;
        if (!(rig_want.ctl >> s & 1u) || m >= lean_model_count) continue;
        const lean_model *d = &lean_model_table[m];
        ovf[n].lite = 0, ovf[n].mod = 0, ovf[n].engine = d->engine;
        if (d->engine == LEAN_ENGINE_CAB && cab_refit()) {
            uint32_t count;
            memcpy(&count, model_data(s) + 8, 4);
            memcpy(ovf_cab.blob, model_data(s) + LEAN_BLOB_HEADER, d->bytes - LEAN_BLOB_HEADER < sizeof ovf_cab.blob ? d->bytes - LEAN_BLOB_HEADER : sizeof ovf_cab.blob);
            if (!cab_load(&ovf_cab, count, d->bytes, rig_want.slot[s].knob)) continue;
        } else if (d->engine == LEAN_ENGINE_GATE) memset(&ovf_gate, 0, sizeof ovf_gate);
        else if (d->engine == LEAN_ENGINE_MOD && mod_player_fits(d->data, d->bytes, sizeof ovf_arena[n])) {
            memcpy(ovf_arena[n], d->data + LEAN_BLOB_HEADER, d->bytes - LEAN_BLOB_HEADER);
            mod_player_reset(ovf[n].mod = (mod_player *)(void *)ovf_arena[n]);
        } else if (d->engine == LEAN_ENGINE_LITE && lite_player_size(d->data, d->bytes) <= sizeof ovf_arena[n])
            ovf[n].lite = lite_player_load(ovf_arena[n], d->data, d->bytes);
        if (d->engine == LEAN_ENGINE_LITE ? !ovf[n].lite : d->engine == LEAN_ENGINE_MOD ? !ovf[n].mod
            : d->engine != LEAN_ENGINE_CAB && d->engine != LEAN_ENGINE_GATE && d->engine != LEAN_ENGINE_DELAY) continue;
        ovf[n].slot = (uint8_t)s;
        for (unsigned k = 0; k < LEAN_KNOBS; k++) ovf_knob(n, k, rig_want.slot[s].knob[k]);
        if (!ovf[n].lite && !ovf[n].mod) { n++; continue; }
        /* its first block runs here on silence, not in the link's interrupt: on the pedal E Mistress's first block
         * switched on took 130k of the 131k the answer may take, a second switch-on 103k (as the DSP's warm-up) */
        static float hush[GP5_BLOCK];
        memset(hush, 0, sizeof hush);
        if (ovf[n].mod) mod_player_process(ovf[n].mod, hush, (int)GP5_BLOCK, ovf_sig);
        else lite_player_process(ovf[n].lite, hush, (int)GP5_BLOCK);
        n++;
    }
    ovf_count = (uint8_t)n;
    ovf_busy = 0;
}

/* the next frame; data and whole slot states only under the hold */
static unsigned next_frame(uint8_t *p)
{
    unsigned s = 0;
    if (cab_for_new && cab_refit()) {                  /* the cab already playing glides to the new mixes */
        if (rig_want.ctl >> LEAN_CAB & 1u) ovf_cab_remix = 1;
        else if (dsp_model[LEAN_CAB] == rig_want.slot[LEAN_CAB].model) cab_mix_at = 0;
        else blob_at = -1;                             /* an upload under way starts again with the new data */
    }
    cab_for_new = 0;
    while (s < LEAN_SLOTS && !needs_data(s)) s++;
    if (s == LEAN_SLOTS) blob_at = -1;
    if ((s < LEAN_SLOTS || slot_dirty) && !hold_sent) { hold_sent = 1; p[4] = 1; return head(p, LEAN_CMD_HOLD, 5); }
    if (s < LEAN_SLOTS) {
        const lean_model *m = &lean_model_table[rig_want.slot[s].model];
        if (blob_at < 0 || blob_slot != s) {
            if (s == LEAN_CAB) cab_refit();            /* here, not in lean_engine_load: the patch change never waits */
            p[4] = (uint8_t)s; p[5] = m->engine; p[6] = slot_token(rig_want.slot[s].model); p[7] = 0; put32(p + 8, m->bytes);
            dsp_model[s] = LEAN_NO_MODEL;
            blob_slot = s;
            blob_at = 0;
            return head(p, LEAN_CMD_BLOB_BEGIN, 12);
        }
        if ((uint32_t)blob_at < m->bytes) {
            uint32_t n = m->bytes - (uint32_t)blob_at < LEAN_BLOB_CHUNK ? m->bytes - (uint32_t)blob_at : LEAN_BLOB_CHUNK;
            p[4] = (uint8_t)s; p[5] = p[6] = p[7] = 0; put32(p + 8, (uint32_t)blob_at);
            memcpy(p + 12, model_data(s) + blob_at, n);
            blob_at += (int32_t)n;
            return head(p, LEAN_CMD_BLOB_DATA, 12 + n);
        }
        p[4] = (uint8_t)s;
        dsp_model[s] = rig_want.slot[s].model;
        slot_dirty |= (uint16_t)(1u << s);
        blob_at = -1;
        return head(p, LEAN_CMD_BLOB_END, 5);
    }
    if (slot_dirty) {
        for (s = 0; !(slot_dirty >> s & 1u); s++) {}
        slot_dirty &= (uint16_t)~(1u << s);
        knob_dirty[s] = 0;
        const lean_slot *sl = &rig_want.slot[s];
        float g = sl->model < lean_model_count ? lean_model_table[sl->model].gain : 1.0f;
        uint32_t gw;
        p[4] = (uint8_t)s; p[5] = slot_token(sl->model); p[6] = sl->on;
        p[7] = sl->model < lean_model_count ? lean_model_table[sl->model].engine : 0u;
        memcpy(p + 8, sl->knob, LEAN_KNOBS);
        memcpy(&gw, &g, 4);
        put32(p + 8 + LEAN_KNOBS, gw);
        if (dsp_model[s] != sl->model) dsp_model[s] = LEAN_NO_MODEL;
        return head(p, LEAN_CMD_SLOT, 12 + LEAN_KNOBS);
    }
    if (order_dirty) {
        order_dirty = 0;
        memcpy(p + 4, rig_want.order, LEAN_SLOTS);
        p[4 + LEAN_SLOTS] = (uint8_t)rig_want.ctl, p[5 + LEAN_SLOTS] = (uint8_t)(rig_want.ctl >> 8);
        p[6 + LEAN_SLOTS] = (uint8_t)lean_patch_early(&rig_want);
        ovf_setup();                                   /* with the frame that moves the DSP's run: no block unanswered */
        return head(p, LEAN_CMD_ORDER, 7 + LEAN_SLOTS);
    }
    if (hold_sent) {
        hold_sent = 0;
        gp5_log("rig: patch %u on the DSP", ui.patch_no + 1u);
        p[4] = 0;
        return head(p, LEAN_CMD_HOLD, 5);
    }
    for (s = 0; s < LEAN_SLOTS; s++)
        if (knob_dirty[s]) {
            unsigned k = 0;
            while (!(knob_dirty[s] >> k & 1u)) k++;
            knob_dirty[s] &= (uint16_t)~(1u << k);
            p[4] = (uint8_t)s;
            p[5] = k == 15u ? LEAN_KNOB_ON : (uint8_t)k;
            p[6] = k == 15u ? rig_want.slot[s].on : rig_want.slot[s].knob[k];
            return head(p, LEAN_CMD_KNOB, 7);
        }
    if (cab_mix_at >= 0) {
        const uint8_t *d = model_data(LEAN_CAB);
        uint32_t sections, mixes;
        memcpy(&sections, d + 8, 4);
        mixes = LEAN_CAB_STEPS * (1u + 2u * sections);
        unsigned n = mixes - (uint32_t)cab_mix_at < 2u ? 1u : 2u;
        p[4] = LEAN_CAB; p[5] = (uint8_t)cab_mix_at;
        memcpy(p + 6, d + LEAN_BLOB_HEADER + 4u * (3u * sections + (uint32_t)cab_mix_at), 4u * n);
        cab_mix_at = cab_mix_at + (int)n < (int)mixes ? cab_mix_at + (int)n : -1;
        return head(p, LEAN_CMD_CAB_MIX, 6 + 4 * n);
    }
    if (q_tail != q_head) {
        p[4] = (uint8_t)queue[q_tail % 64u].id; p[5] = (uint8_t)(queue[q_tail % 64u].id >> 8);
        put32(p + 6, queue[q_tail % 64u].value);
        q_tail++;
        return head(p, LEAN_CMD_SET, 10);
    }
    if ((int32_t)(gp5_ms() - status_next) >= 0) {
        status_next = gp5_ms() + STATUS_MS;
#ifdef GP5_SPI_SWEEP
        static uint8_t sweep_turn;
        if ((sweep_turn ^= 1u)) return head(p, 0x7F0F, 4);
#endif
        p[4] = status_reset;
        status_reset = 0;
        return head(p, LEAN_CMD_STATUS, 5);
    }
    return 0;
}

unsigned fw_take_frame(uint8_t *p, unsigned max)
{
    (void)max;
    if ((int32_t)(gp5_ms() - quiet_until) < 0) return 0;
    if (resend && ++fails >= 3u) {         /* dropped: marked again, so the newest want goes out after the pause */
        unsigned cmd = last[0] | last[1] << 8, s = last[4];
        if (cmd >= LEAN_CMD_BLOB_BEGIN && cmd <= LEAN_CMD_BLOB_END) {
            dsp_model[s] = LEAN_NO_MODEL;
            blob_at = -1;
        }
        if (cmd == LEAN_CMD_SLOT) slot_dirty |= (uint16_t)(1u << s);
        if (cmd == LEAN_CMD_ORDER) order_dirty = 1;
        if (cmd == LEAN_CMD_HOLD) hold_sent = !s;
        if (cmd == LEAN_CMD_KNOB) knob_dirty[s] |= (uint16_t)(1u << (last[5] == LEAN_KNOB_ON ? 15u : last[5]));
        if (cmd == LEAN_CMD_CAB_MIX) cab_for_new = 1;
        if (cmd == LEAN_CMD_SET && q_head - q_tail < 64u) q_tail--;
        dropped = (uint16_t)((dropped + 1u) & 0xFFu | (cmd & 0xFFu) << 8);
        resend = fails = 0;
        quiet_until = gp5_ms() + 500u;
        return 0;
    }
    if (!resend) fails = 0, last_n = next_frame(last);
    resend = 0;
    memcpy(p, last, last_n);
    return last_n;
}

void fw_frame_reply(int ok, const uint8_t *r, unsigned n)
{
    resend = !ok && (last[0] | last[1] << 8) != LEAN_CMD_STATUS;    /* a lost status query is just the next one */
    if (!ok && (last[0] | last[1] << 8) == LEAN_CMD_STATUS) status_reset |= last[4];
#ifdef GP5_SPI_SWEEP
    if (ok && n >= 68u && (r[0] | r[1] << 8) == 0x7F0Fu) memcpy(spi_sweep, r + 4, sizeof spi_sweep);
#endif
    if (!ok || n < 4u + 4u * LEAN_STATUS_WORDS || (r[0] | r[1] << 8) != LEAN_CMD_STATUS) return;
    uint32_t peak = status[LEAN_ST_MIX_PEAK], clips = status[LEAN_ST_CLIPS];
    for (unsigned i = 0; i < LEAN_STATUS_WORDS; i++)
        status[i] = r[4 + 4 * i] | r[5 + 4 * i] << 8 | r[6 + 4 * i] << 16 | (uint32_t)r[7 + 4 * i] << 24;
    if (!held_reset) {                     /* the output peak and clamp count hold until the computer has read them */
        status[LEAN_ST_MIX_PEAK] = status[LEAN_ST_MIX_PEAK] > peak ? status[LEAN_ST_MIX_PEAK] : peak;
        status[LEAN_ST_CLIPS] += clips;
    }
    held_reset = 0;
}

static uint8_t pedal = 255u;
static int pedal_mode = LEAN_PEDAL_OFF;   /* lean_ui_init sets it from the saved jack */
static uint32_t pedal_id(void) { return pedal_mode == LEAN_PEDAL_WAH ? (uint32_t)pedal * pedal : 255u * 255u; }
static void send_level(void)                    /* Volume mode: the squared taper sits on the patch's level */
{
    uint32_t l = pedal_mode == LEAN_PEDAL_VOLUME ? (uint32_t)rig_want.level * pedal * pedal / (255u * 255u) : rig_want.level;
    send(LEAN_ID_LEVEL, l);
}

void fw_dsp_ready(void)                    /* a (re)started DSP holds nothing */
{
    for (unsigned s = 0; s < LEAN_SLOTS; s++) dsp_model[s] = LEAN_NO_MODEL;
    slot_dirty = (uint16_t)((1u << LEAN_SLOTS) - 1u);
    order_dirty = 1;
    hold_sent = 0;
    blob_at = -1;
    cab_mix_at = -1;
    resend = 0;
    send_level();
    send(LEAN_ID_PEDAL, pedal_id());
}

void lean_engine_load(const lean_patch *p)
{
    for (unsigned s = 0; s < LEAN_SLOTS; s++) {
        const lean_slot *a = &p->slot[s], *b = &rig_want.slot[s];
        if (a->model != b->model || a->on != b->on || memcmp(a->knob, b->knob, sizeof a->knob)) {
            if (blob_at >= 0 && s == blob_slot && a->model != b->model) blob_at = -1;
            slot_dirty |= (uint16_t)(1u << s);
        }
    }
    order_dirty = 1;                                   /* the ORDER frame also sets up the control CPU's run */
    if (cab_mix_at >= 0) dsp_model[LEAN_CAB] = LEAN_NO_MODEL, blob_at = -1;    /* the cab goes again, whole, under the patch's hold */
    rig_want = *p;
    rig_want.ctl = lean_patch_place(p);
    cab_mix_at = -1;
    status_reset = 1;
    send(LEAN_ID_TEMPO, p->bpm10);
    send_level();
    lean_engine_pedal_wah(pedal, pedal_mode);
}

void lean_engine_knob(unsigned slot, unsigned knob, uint8_t value)
{
    rig_want.slot[slot].knob[knob] = value;
    knob_dirty[slot] |= (uint16_t)(1u << knob);
}

void lean_engine_level(uint8_t level) { rig_want.level = level; send_level(); }

void lean_engine_order(const uint8_t *order)
{
    memcpy(rig_want.order, order, LEAN_SLOTS);
    rig_want.ctl = lean_patch_place(&rig_want);
    order_dirty = 1;
}

void lean_engine_slot_on(unsigned slot, int on)
{
    rig_want.slot[slot].on = (uint8_t)on;
    knob_dirty[slot] |= 0x8000u;
}

void lean_engine_tempo(uint16_t bpm10) { send(LEAN_ID_TEMPO, bpm10); }
void lean_engine_metronome(int on, unsigned beats, unsigned level) { send(LEAN_ID_METRO, (uint32_t)on | beats << 1 | level << 8); }
void lean_engine_pedal_wah(uint8_t value, int mode)
{
    if (value == pedal && mode == pedal_mode) return;
    pedal = value, pedal_mode = mode;
    send(LEAN_ID_PEDAL, (uint32_t)pedal * pedal);
    send_level();
}
int lean_engine_pedal_raw(unsigned *raw) { return gp50_expression_read_raw(raw); }
void lean_engine_ring_led(unsigned sw, int on) { gp50_ring_led(sw, on < 0 ? 0xFFu : on ? 1u : 2u); }
void lean_engine_looper(int cmd) { send(LEAN_ID_LOOPER, (uint32_t)cmd); }
void lean_engine_looper_levels(uint8_t rec, uint8_t play) { send(LEAN_ID_LOOP_LEVELS, (uint32_t)play << 8 | rec); }
void lean_engine_tuner(int on, int mute) { send(LEAN_ID_TUNER, (uint32_t)(on | mute << 1)); }

static float gain_of(uint8_t half_db) { return powf(10.0f, ((float)half_db - (float)LEAN_GAIN_0DB) / 40.0f); }

static void send_float(uint32_t id, float f)
{
    uint32_t w;
    memcpy(&w, &f, 4);
    send(id, w);
}

void lean_engine_global(const lean_global *g)
{
    cab_for_new |= g->cab_for != cab_for;
    cab_for = g->cab_for;
    if (g->exp_toe) gp50_expression_set_range(g->exp_heel, g->exp_toe);
    gp50_jack_dual(g->jack == LEAN_JACK_SWITCHES);
    send_float(LEAN_ID_INPUT, gain_of(g->input));
    send_float(LEAN_ID_VOLUME, gain_of(g->output));
#ifdef GP5_USB_AUDIO
    gp5_usb_audio_set_play_level(gain_of(g->usb));
#endif
}

#ifdef GP5_HOST                             /* the simulator has no battery: LEAN_SIM_BATTERY="bars charging" */
#include <stdio.h>
#include <stdlib.h>
static gp50_status_t battery_status(void)
{
    gp50_status_t b = { -1, -1, 0 };
    if (getenv("LEAN_SIM_BATTERY")) sscanf(getenv("LEAN_SIM_BATTERY"), "%d %d", &b.battery, &b.charging);
    return b;
}
#else
#define battery_status gp50_status
#endif

void lean_engine_status_get(lean_engine_status *s)
{
    uint32_t w = status[LEAN_ST_LOOP];
    memset(s, 0, sizeof *s);
    s->loop_state = (uint8_t)(w & 255u);
    s->loop_can_undo = (uint8_t)((w >> 8) & 1u);
    s->loop_undone = (uint8_t)((w >> 9) & 1u);
    s->loop_pos = status[LEAN_ST_POS];
    s->loop_len = status[LEAN_ST_LEN];
    s->loop_rec = status[LEAN_ST_REC];
    s->loop_cap = status[LEAN_ST_CAP];
    s->tuner_hz = (float)status[LEAN_ST_TUNER] / 1000.0f;
    s->in_peak = (float)status[LEAN_ST_IN_PEAK] / 1e6f;
    s->out_peak = (float)status[LEAN_ST_OUT_PEAK] / 1e6f;
    s->loading = hold_sent || blob_at >= 0;
    gp50_status_t b = battery_status();
    s->battery = (int8_t)b.battery, s->charging = (int8_t)b.charging;
    for (unsigned i = 0; i < LEAN_SLOTS; i++) s->slot_cycles[i] = status[LEAN_ST_SLOT + 2u * i + 1u];
}

static uint32_t store_id(unsigned n) { return 0x4C575231u + n; }   /* "LWR1".. ("LWQ1".. had no control-CPU slots) */
/* A saved patch names each slot's model and knobs by their names' FNV-1a, so it loads with any pack: a knob it does
 * not have takes the model's default, a model the pack lacks leaves the slot empty; where they play is placed anew
 * (lean_patch_place). The record: "LWP2", name, exp, level, bpm10, order, per switch its slot, other, on and knob id
 * (0xFFFF: the slot on / off), then per slot the model id (0: none), on, the knob count and per knob its id and value.
 * Older saves named models by their row in the pack they were saved with (stored_v1): lean_old_packs maps those rows. */
#define STORE_V2 0x3250574Cu
#define STORE_V2_SLOTS 49u
typedef struct {
    uint32_t pack; char name[14]; uint8_t exp, level; uint16_t bpm10;
    struct { uint8_t model, on, knob[11]; } slot[LEAN_SLOTS]; uint8_t order[LEAN_SLOTS]; uint16_t ctl; lean_assign assign[LEAN_SWITCHES];
} stored_v1;
_Static_assert(sizeof(stored_v1) == 204u && offsetof(stored_v1, assign) == 192u, "the saves of the e8 and e9 images");

static uint32_t name_id(const char *s)
{
    uint32_t h = 2166136261u;
    while (*s) h = (h ^ (uint8_t)*s++) * 16777619u;
    return h;
}
static unsigned knob_id(unsigned m, unsigned k)      /* a second knob of the same name counts on from the first's */
{
    const char *const *n = lean_model_table[m].knob_name;
    uint32_t h = name_id(n[k]);
    for (unsigned j = 0; j < k; j++) h += !strcmp(n[j], n[k]);
    return (h ^ h >> 16) & 0xFFFFu;
}
static unsigned knob_of(unsigned m, unsigned id)     /* the model's knob with that id, or 0xFF */
{
    for (unsigned k = 0; m < lean_model_count && k < lean_model_table[m].knobs; k++)
        if (knob_id(m, k) == id) return k;
    return 0xFFu;
}
static unsigned model_of_id(uint32_t id)
{
    if (id == name_id("Noise Gate")) id = name_id("NS-2 (DSP)");   /* saves from before the gate's rename */
    for (unsigned m = 0; id && m < lean_model_count; m++)
        if (name_id(lean_model_table[m].name) == id) return m;
    return LEAN_NO_MODEL;
}

static void slot_of(lean_slot *d, unsigned m, unsigned on)  /* the model at its defaults; the saved knobs go on top */
{
    lean_slot_set(d, m);
    d->on = (uint8_t)(m != LEAN_NO_MODEL && on);
}

/* a gate saved with one knob had the old law, -124..-64 dB of the plugin's scale: its threshold at about the same
 * level on the NS-2's -72.5..-25 (within 2 dB), all but the top 36 steps on the lowest */
static void old_gate(lean_slot *d)
{
    if (d->model < lean_model_count && lean_model_table[d->model].engine == LEAN_ENGINE_GATE)
        d->knob[0] = d->knob[0] > 218u ? (uint8_t)((d->knob[0] - 218u) * 104u / 37u) : 0u;
}

static int load_v1(const stored_v1 *s, lean_patch *p)
{
    const lean_old_pack *o = 0;
    for (unsigned i = 0; i < lean_old_pack_count; i++) if (lean_old_packs[i].pack == s->pack) o = &lean_old_packs[i];
    if (!o) return 0;
    memcpy(p->name, s->name, sizeof p->name);
    p->exp = s->exp, p->level = s->level, p->bpm10 = s->bpm10;
    memcpy(p->order, s->order, sizeof p->order);
    for (unsigned i = 0; i < LEAN_SLOTS; i++) {
        const lean_old_row *r = s->slot[i].model < o->count ? &o->row[s->slot[i].model] : 0;
        slot_of(&p->slot[i], r ? r->model : LEAN_NO_MODEL, s->slot[i].on);
        for (unsigned k = 0; r && r->model != LEAN_NO_MODEL && k < sizeof s->slot[i].knob; k++)
            if (r->knob[k] < LEAN_KNOBS) p->slot[i].knob[r->knob[k]] = s->slot[i].knob[k];
        old_gate(&p->slot[i]);
    }
    for (unsigned w = 0; w < LEAN_SWITCHES; w++) {
        lean_assign a = s->assign[w];
        unsigned m = a.slot && a.slot <= LEAN_SLOTS ? s->slot[a.slot - 1u].model : 0xFFu;
        if (a.knob != LEAN_ASSIGN_BLOCK) a.knob = m < o->count && a.knob < sizeof s->slot[0].knob ? o->row[m].knob[a.knob] : 0xFFu;
        p->assign[w] = m < o->count && a.knob != 0xFFu ? a : (lean_assign){ 0, 0, 0, 0 };
    }
    return 1;
}

int lean_store_load(unsigned n, lean_patch *p)
{
    static uint8_t b[GP5_STORE_MAX];
    unsigned got = gp5_store_load(store_id(n), b, sizeof b), at = STORE_V2_SLOTS;
    memset(p, 0, sizeof *p);
    if (got < 4u) return 0;
    if ((b[0] | b[1] << 8 | b[2] << 16 | (uint32_t)b[3] << 24) != STORE_V2) {   /* one saved before switch assignments: none */
        stored_v1 s;
        memset(&s, 0, sizeof s);
        memcpy(&s, b, got < sizeof s ? got : sizeof s);
        return (got == sizeof s || got == offsetof(stored_v1, assign)) && load_v1(&s, p);
    }
    if (got < at) return 0;
    memcpy(p->name, b + 4, 14);
    p->exp = b[18], p->level = b[19], p->bpm10 = (uint16_t)(b[20] | b[21] << 8);
    memcpy(p->order, b + 22, LEAN_SLOTS);
    for (unsigned i = 0; i < LEAN_SLOTS; i++) {
        if (at + 6u > got) return 0;
        unsigned m = model_of_id(b[at] | b[at + 1] << 8 | b[at + 2] << 16 | (uint32_t)b[at + 3] << 24), k = b[at + 5], one = k == 1u;
        slot_of(&p->slot[i], m, b[at + 4]);
        for (at += 6u; k-- && at + 3u <= got; at += 3u) {
            unsigned q = knob_of(m, b[at] | b[at + 1] << 8);
            if (q < LEAN_KNOBS) p->slot[i].knob[q] = b[at + 2];
        }
        if (one) old_gate(&p->slot[i]);
    }
    for (unsigned w = 0; w < LEAN_SWITCHES; w++) {
        const uint8_t *a = b + 34 + 5u * w;
        unsigned s = a[0], id = a[3] | a[4] << 8;
        lean_assign v = { a[0], LEAN_ASSIGN_BLOCK, a[1], a[2] };
        if (s && s <= LEAN_SLOTS && id != 0xFFFFu) v.knob = (uint8_t)knob_of(p->slot[s - 1u].model, id);
        p->assign[w] = s && s <= LEAN_SLOTS && v.knob != 0xFFu ? v : (lean_assign){ 0, 0, 0, 0 };
    }
    return 1;
}

int lean_store_save(unsigned n, const lean_patch *p)
{
    static uint8_t b[GP5_STORE_MAX];
    unsigned at = STORE_V2_SLOTS;
    put32(b, STORE_V2);
    memcpy(b + 4, p->name, 14);
    b[18] = p->exp, b[19] = p->level, b[20] = (uint8_t)p->bpm10, b[21] = (uint8_t)(p->bpm10 >> 8);
    memcpy(b + 22, p->order, LEAN_SLOTS);
    for (unsigned w = 0; w < LEAN_SWITCHES; w++) {
        const lean_assign *a = &p->assign[w];
        unsigned m = a->slot && a->slot <= LEAN_SLOTS ? p->slot[a->slot - 1u].model : LEAN_NO_MODEL;
        unsigned id = a->knob == LEAN_ASSIGN_BLOCK || m >= lean_model_count ? 0xFFFFu : knob_id(m, a->knob);
        uint8_t *d = b + 34 + 5u * w;
        d[0] = a->slot, d[1] = a->other, d[2] = a->on, d[3] = (uint8_t)id, d[4] = (uint8_t)(id >> 8);
    }
    for (unsigned i = 0; i < LEAN_SLOTS; i++) {
        unsigned m = p->slot[i].model, k = m < lean_model_count ? lean_model_table[m].knobs : 0u;
        put32(b + at, m < lean_model_count ? name_id(lean_model_table[m].name) : 0u);
        b[at + 4] = p->slot[i].on, b[at + 5] = (uint8_t)k;
        for (at += 6u; k; k--, at += 3u) {
            unsigned q = lean_model_table[m].knobs - k, id = knob_id(m, q);
            b[at] = (uint8_t)id, b[at + 1] = (uint8_t)(id >> 8), b[at + 2] = p->slot[i].knob[q];
        }
    }
    return gp5_store_save(store_id(n), b, at);
}

#define GLOBAL_ID 0x4C574731u                                  /* "LWG1" */
int lean_global_load(lean_global *g)       /* one saved before "Adjusted for", the jack or the metronome: None, Volume, 0 */
{
    memset(g, 0, sizeof *g);
    unsigned n = gp5_store_load(GLOBAL_ID, g, sizeof *g);
    return n == sizeof *g || n == offsetof(lean_global, metro_beats) || n == offsetof(lean_global, jack) || n == offsetof(lean_global, cab_for);
}
int lean_global_save(const lean_global *g) { return gp5_store_save(GLOBAL_ID, g, sizeof *g); }

static int slot_plays(unsigned s, unsigned engine)
{
    unsigned m = rig_want.slot[s].model;
    return m < lean_model_count && lean_model_table[m].engine == engine && rig_want.slot[s].on;
}

/* the audio link's interrupt: the feed in, the hall's wet out (rig/lean_wet.c); the
 * run of slots on this CPU on the DSP's block, answered with its tag */
static void on_block(const int32_t *in, int32_t *out)
{
    static float left[GP5_BLOCK], right[GP5_BLOCK];
    uint32_t tag = (uint32_t)in[LEAN_OVF_OUT];
    if ((ovf_count || ovf_busy) && (tag & 0xFFF00000u) == LEAN_OVF_TAG(0)) {
        float *y = (float *)(void *)out;
        memcpy(y, in + LEAN_OVF_OUT + 1u, GP5_BLOCK * sizeof *y);
        for (unsigned i = 0; i < ovf_count && !hold_sent; i++) {   /* under a load's hold the DSP is muted: answered dry */
            const lean_slot *s = &rig_want.slot[ovf[i].slot];
            for (unsigned k = 0; k < LEAN_KNOBS; k++)
                if (s->knob[k] != ovf[i].knob[k]) ovf_knob(i, k, s->knob[k]);
            if (ovf[i].engine == LEAN_ENGINE_CAB && ovf_cab_remix) {
                memcpy(ovf_cab.blob, model_data(LEAN_CAB) + LEAN_BLOB_HEADER, 4u * (3u * ovf_cab.sections + LEAN_CAB_STEPS * (1u + 2u * ovf_cab.sections + 2u * LEAN_CAB_ALLPASS)));
                cab_mix(&ovf_cab, s->knob), ovf_cab_remix = 0;
            }
            if (!s->on) continue;
            if (ovf[i].mod) mod_player_process(ovf[i].mod, y, (int)GP5_BLOCK, ovf_sig);
            else if (ovf[i].lite) lite_player_process(ovf[i].lite, y, (int)GP5_BLOCK);
            else if (ovf[i].engine == LEAN_ENGINE_CAB) cab_block(&ovf_cab, y, ovf_cab_level * cab_in_gain());
            else if (ovf[i].engine == LEAN_ENGINE_DELAY) lean_delay_block(ovf[i].knob, y);
            else gate_block(&ovf_gate, y);
        }
        out[GP5_BLOCK] = (int32_t)tag;
    }
    lean_wet p = { slot_plays(LEAN_REVERB, LEAN_ENGINE_HALL), { rig_want.slot[LEAN_REVERB].knob[0], rig_want.slot[LEAN_REVERB].knob[1] } };
    lean_wet_block(&p, (const float *)(const void *)(in + 1), left, right);
    for (unsigned n = 0; n < GP5_BLOCK; n++) {
        float l = left[n] * LEAN_WET_Q, r = right[n] * LEAN_WET_Q;
        l = l > 32767.0f ? 32767.0f : l < -32767.0f ? -32767.0f : l, r = r > 32767.0f ? 32767.0f : r < -32767.0f ? -32767.0f : r;
        out[LEAN_WET_BACK + n] = (int32_t)((uint32_t)(uint16_t)(int16_t)l | (uint32_t)(int16_t)r << 16);
    }
    out[LEAN_LINK_WORDS - 1u] = in[0];
}

void ctl_bench_tick(uint32_t now) __attribute__((weak));     /* build.py --bench ctl (test/ctl_bench.c) */
int ctl_bench_param(uint32_t id, uint32_t *value) __attribute__((weak));

/* The control CPU's clock against the audio clock (the codec's crystal): cycles between link interrupts over 60 s,
 * logged at 1, 2, 5 and 10 minutes. */
#ifdef GP5_HOST
volatile uint32_t gp5_link_t_in;                        /* audio_link.c, which the simulator does not build */
#else
extern volatile uint32_t gp5_link_t_in;
#endif
static void clock_tick(uint32_t now)
{
    static uint32_t next, t_last, b_last, blocks, logs;
    static uint64_t cycles;
    if ((int32_t)(now - next) < 0 || logs >= 4u) return;
    next = now + 1000u;
    uint32_t b = gp5_link_blocks, t = gp5_link_t_in;
    if (b != gp5_link_blocks || b < 100u) return;          /* an exchange in between, or not running yet */
    if (b_last) cycles += t - t_last, blocks += b - b_last;
    t_last = t, b_last = b;
    if (blocks < 60u * GP5_SAMPLE_RATE / GP5_BLOCK) return;
    static const uint32_t at[4] = { 1u, 2u, 5u, 10u };
    if (blocks < at[logs] * 60u * GP5_SAMPLE_RATE / GP5_BLOCK) return;
    float hz = (float)cycles / (float)blocks * ((float)GP5_SAMPLE_RATE / (float)GP5_BLOCK);
    gp5_log("control clock %u kHz against the audio clock (%u blocks)", (unsigned)(hz / 1000.0f + 0.5f), (unsigned)blocks);
    logs++;
}

void fw_init(void)
{
    for (unsigned s = 0; s < LEAN_SLOTS; s++) rig_want.slot[s].model = LEAN_NO_MODEL;
    fw_dsp_ready();
    lean_ui_init();
    gp5_link_start(on_block);
}

/* for the computer (gp5_link.py set / 7E 11): 0x100 + n loads patch n, 0x200 switches the DSP's test signal, 0x201 sends
 * a looper command (enum lean_loop_cmd) as the footswitches would (0x203: straight to the DSP, past the budget check),
 * 0x204 the tuner on | mute << 1 as its screen would, 0x205 switches slot << 8 | on as its footswitch would,
 * 0x202 sets slot << 16 | knob << 8 | value; 0x300 + 2i and + 1 read the low and high half of the DSP's status word i
 * (lean_link.h), 0x380 + 2i the SPI-1 sweep's (bench), 0x3A0 + 4k the control-CPU bench's cycles and instructions of kernel k (bench),
 * 0x3FC this CPU's FPU configuration (FPCFG, low half), 0x3FE the USB transfers that failed, 0x3FF the patch the DSP plays;
 * right after the status words, as seven more: charging, raw ADC10 (battery voltage), raw ADC11 (current), bars, the control
 * chain's input and output words, the reset cause (0x4002200C bits 0-5) */
int fw_param_get(uint32_t id, uint32_t *value)
{
    if (id >= 0x300u && id < 0x300u + 2u * LEAN_STATUS_WORDS) {
        *value = status[(id - 0x300u) / 2u] >> (16u * (id & 1u)) & 0xFFFFu;
        held_reset |= id == 0x301u + 2u * LEAN_ST_CLIPS;
        return 1;
    }
#ifndef GP5_HOST
    if (id >= 0x300u + 2u * LEAN_STATUS_WORDS && id < 0x30Eu + 2u * LEAN_STATUS_WORDS) {
        gp50_status_t p = gp50_status();
        uint32_t w[7] = { (uint32_t)p.charging, p.voltage_raw, p.current_raw, (uint32_t)p.battery, p.inputs, p.outputs,
                          *(volatile uint32_t *)0x4002200Cu & 0x3Fu };
        *value = w[(id - 0x300u) / 2u - LEAN_STATUS_WORDS] >> (16u * (id & 1u)) & 0xFFFFu;
        return 1;
    }
#endif
#ifdef GP5_SPI_SWEEP
    if (id >= 0x380u && id < 0x3A0u) { *value = spi_sweep[(id - 0x380u) / 2u] >> (16u * (id & 1u)) & 0xFFFFu; return 1; }
#endif
#ifndef GP5_HOST
    extern volatile uint32_t gp5_usb_errors;
    if (id == 0x3FEu) { *value = gp5_usb_errors & 0xFFFFu; return 1; }
#endif
    if (ctl_bench_param && ctl_bench_param(id, value)) return 1;
#ifndef GP5_HOST
    if (id == 0x3FCu) { *value = __nds32__fmfcfg() & 0xFFFFu; return 1; }
#endif
    if (id == 0x3FFu) { *value = (uint32_t)(hold_sent || blob_at >= 0) << 15 | ui.patch_no; return 1; }
    if (id == 0x3FBu) { *value = dropped; return 1; }
    if (id == 0x3FDu) {                            /* the slots wanted on | the patch is a saved one, not the factory one << 15 */
        static uint8_t b[4];
        *value = (uint32_t)(gp5_store_load(store_id(ui.patch_no), b, sizeof b) >= 4u) << 15;
        for (unsigned s = 0; s < LEAN_SLOTS; s++) *value |= (uint32_t)(rig_want.slot[s].on && rig_want.slot[s].model < lean_model_count) << s;
        return 1;
    }
    return 0;
}

int fw_param_set(uint32_t id, uint32_t value)
{
    if (id >= 0x100u && id < 0x100u + lean_factory_count) return lean_ui_patch(id - 0x100u);
    if (id == 0x200u) { send(LEAN_ID_TEST, value); return 1; }
    if (id == 0x201u || id == 0x203u) { lean_engine_looper((int)value); return 1; }
    if (id == 0x204u) { lean_engine_tuner((int)(value & 1u), (int)(value >> 1 & 1u)); return 1; }
    if (id == 0x205u && (value >> 8) < LEAN_SLOTS) { lean_engine_slot_on(value >> 8, (int)(value & 1u)); return 1; }
    if (id == 0x202u && (value >> 16) < LEAN_SLOTS && (value >> 8 & 0xFFu) < LEAN_KNOBS) {
        lean_engine_knob(value >> 16, value >> 8 & 0xFFu, (uint8_t)value);
        return 1;
    }
    return 0;
}

static lean_input input;

static const struct pedal_row *row_of(unsigned context, unsigned controls, unsigned press)
{
    for (const struct pedal_row *r = pedal_map; r < pedal_map + sizeof pedal_map / sizeof *pedal_map; r++)
        if (r->controls == controls && (r->context_press == (context << 4 | press) || r->context_press == (context << 4 | PEDAL_ON_ANY)))
            return r;
    return 0;
}

/* a press of one control or of a chord (lean_input.h's event controls), looked up in the screen's context, then std */
static void pedal_press(unsigned controls, unsigned press, int n)
{
    unsigned context = lean_ui_context();
    uint32_t ms = gp5_ms();
    const struct pedal_row *r = row_of(context, controls, press);
    if (!r && !(r = row_of(PEDAL_CTX_STD, controls, press))) return;
    switch (r->action) {
    case PEDAL_SELECT: lean_ui_para_turn(n); break;     /* clockwise: the next device right, the next row down */
    case PEDAL_MOVE: lean_ui_para_move(n); break;
    case PEDAL_OK: lean_ui_para_click(); break;
    case PEDAL_TOGGLE: lean_ui_para_hold(); break;
    case PEDAL_VALUE: lean_ui_knob(r->arg, n); break;
    case PEDAL_BACK: lean_ui_button(LEAN_BUTTON_EXIT, ms); break;
    case PEDAL_SAVE: lean_ui_button(LEAN_BUTTON_SAVE, ms); break;
    case PEDAL_EXPRESSION: lean_ui_expression((uint8_t)n); break;
    case PEDAL_GLOBAL: case PEDAL_RIGS: lean_ui_global(r->action == PEDAL_RIGS, ms); break;
    case PEDAL_TAP: case PEDAL_ASSIGN: case PEDAL_METRONOME: lean_ui_drum(r->action, ms); break;
    case PEDAL_FOOT: case PEDAL_TUNER: case PEDAL_LOOPER: case PEDAL_LOOP: lean_ui_footswitch(r->action, r->arg, press, ms); break;
    case PEDAL_HOME: case PEDAL_MENU: case PEDAL_VOLUME: case PEDAL_PATCH_STEP: case PEDAL_JUMP_KIND: case PEDAL_TOGGLE_KIND: break;   /* not yet */
    }
    if (lean_ui_context() != context) lean_in_swallow(&input, controls & 15u);   /* a press that leaves the context ends there */
}
static void pedal_input(unsigned control, unsigned press, int n) { pedal_press(LEAN_IN_EVENT(0u, control, control), press, n); }

static void drain_input(void)
{
    for (int e; (e = lean_in_next(&input)) != LEAN_IN_NONE;) pedal_press(e & 0xFFu, (unsigned)e >> 8, 0);
}

static void edge(unsigned control, int down)
{
    lean_in_edge(&input, control, down, gp5_ms());
    drain_input();
}

void fw_tick(void)
{
    lean_in_tick(&input, gp5_ms());
    drain_input();
    lean_ui_tick(gp5_ms());
    clock_tick(gp5_ms());
    if (ctl_bench_tick) ctl_bench_tick(gp5_ms());
}
void fw_foot_down(void) { edge(PEDAL_CTL_FS_A, 1); }
void fw_foot_up(void) { edge(PEDAL_CTL_FS_A, 0); }
void fw_para_click(void) { pedal_input(PEDAL_CTL_PARA, PEDAL_ON_SHORT, 0); }
void fw_para_hold(void) { pedal_input(PEDAL_CTL_PARA, PEDAL_ON_LONG, 0); }
static uint8_t para_pushed;
void fw_para_down(void) { para_pushed = 1; }
void fw_para_up(void) { para_pushed = 0; }
void fw_para_turn(int detents) { pedal_input(PEDAL_CTL_PARA, para_pushed ? PEDAL_ON_TURN_PUSHED : PEDAL_ON_TURN, detents); }
void fw_gp50_encoder_turn(unsigned encoder, int detents)
{
    static const uint8_t control[] = { [GP50_ENCODER_LEFT] = PEDAL_CTL_LEFT, [GP50_ENCODER_MIDDLE] = PEDAL_CTL_MIDDLE,
                                       [GP50_ENCODER_RIGHT] = PEDAL_CTL_RIGHT };
    pedal_input(control[encoder], PEDAL_ON_TURN, detents);
}
void fw_gp50_expression(unsigned value) { pedal_input(PEDAL_CTL_EXP, PEDAL_ON_VALUE, (int)value); }
void fw_gp50_jack_ring(unsigned raw) { lean_ui_jack(1, raw < 100u); }   /* half stock's pedal range */

void fw_gp50_button(unsigned button, int down)
{
    static const uint8_t control[] = { [GP50_BUTTON_DRUM] = PEDAL_CTL_DRUM, [GP50_BUTTON_EXIT] = PEDAL_CTL_EXIT,
                                       [GP50_BUTTON_GLOBAL] = PEDAL_CTL_GLOBAL, [GP50_BUTTON_SAVE] = PEDAL_CTL_SAVE,
                                       [GP50_BUTTON_FS2] = PEDAL_CTL_FS_B };
    edge(control[button], down);
}

int fw_draw(int force)
{
    unsigned sent = 0;
    if (lean_ui_render(frame) || force)
        for (unsigned y = 0; y < LEAN_H; y++) {
            uint32_t h = 2166136261u;
            for (unsigned x = 0; x < LEAN_W; x++) h = (h ^ frame[y * LEAN_W + x]) * 16777619u;
            if (h != row_hash[y] || force) row_dirty[y] = 1;
            row_hash[y] = h;
        }
    for (unsigned y = 0; y < LEAN_H && sent < STRIP_ROWS;) {
        if (!row_dirty[y]) { y++; continue; }
        unsigned n = 0;
        while (y + n < LEAN_H && row_dirty[y + n] && sent + n < STRIP_ROWS) row_dirty[y + n++] = 0;
        gp5_blit(0, y, LEAN_W, n, frame + y * LEAN_W);
        sent += n;
        y += n;
    }
    for (unsigned y = 0; y < LEAN_H; y++) if (row_dirty[y]) return 1;
    return 0;
}
