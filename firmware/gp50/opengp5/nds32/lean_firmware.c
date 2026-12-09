/* Control half of the lean firmware on the OpenGP5 platform API: panel events into lean_ui, its frame out in strips,
 * the engine interface to the DSP. The rig goes as frames (lean_link.h): a slot whose model has data (a Lite, a cab)
 * is uploaded from the pack in flash (lean_pack.c) under a hold that mutes the output, then every changed slot's state;
 * between them the status is polled. Looper, tuner, tempo and EXP go as settings. */
#include "gp5_firmware.h"
#include <stddef.h>
#include "gp5_math.c"                 /* this processor has no C library: the platform's maths */
#include "../../ui/lean_ui.c"
#include "../../ui/lean_footswitch.c"
#include "../../ui/lean_models.c"
#include "../../audio/lean_looper.c"
#include "../../audio/lean_tuner.c"
#include "../lean_link.h"
#include "../../rig/lean_wet.c"

#define STRIP_ROWS 24u                    /* rows sent per main-loop pass: 7.7 KB, the platform's guidance */
#define STATUS_MS 50u
#define DSP_UNKNOWN 0xFEu

static uint16_t frame[LEAN_W * LEAN_H];
static uint32_t row_hash[LEAN_H];
static uint8_t row_dirty[LEAN_H];
static struct { uint16_t id; uint32_t value; } queue[64];   /* settings for the DSP, in order */
static unsigned q_head, q_tail;
static lean_patch rig_want;                /* what the DSP should play */
static uint8_t dsp_model[LEAN_SLOTS];      /* whose data the DSP holds per slot */
static uint16_t slot_dirty;
static uint8_t hold_sent, status_reset, order_dirty;
static uint16_t knob_dirty[LEAN_SLOTS];    /* bit k: knob k, bit 15: on / off */
static int32_t blob_at = -1;               /* the upload of the first slot whose data the DSP lacks: -1 = not begun */
static uint8_t last[LEAN_BLOB_CHUNK + 16u];
static unsigned last_n, resend, fails;
static uint32_t quiet_until;              /* after a frame went unanswered three times: the UI loop keeps running */
static uint32_t status_next;
static uint32_t status[LEAN_STATUS_WORDS];
static uint8_t held_reset;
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
    return m < lean_model_count && lean_model_table[m].data && dsp_model[s] != m;
}

/* the next frame; data and whole slot states only under the hold */
static unsigned next_frame(uint8_t *p)
{
    unsigned s = 0;
    if (cab_for_new && cab_refit()) {                  /* the cab already playing glides to the new mixes */
        if (dsp_model[LEAN_CAB] == rig_want.slot[LEAN_CAB].model) cab_mix_at = 0;
        else blob_at = -1;                             /* an upload under way starts again with the new data */
    }
    cab_for_new = 0;
    while (s < LEAN_SLOTS && !needs_data(s)) s++;
    if ((s < LEAN_SLOTS || slot_dirty) && !hold_sent) { hold_sent = 1; p[4] = 1; return head(p, LEAN_CMD_HOLD, 5); }
    if (s < LEAN_SLOTS) {
        const lean_model *m = &lean_model_table[rig_want.slot[s].model];
        if (blob_at < 0) {
            if (s == LEAN_CAB) cab_refit();            /* here, not in lean_engine_load: the patch change never waits */
            p[4] = (uint8_t)s; p[5] = m->engine; p[6] = rig_want.slot[s].model; p[7] = 0; put32(p + 8, m->bytes);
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
        p[4] = (uint8_t)s; p[5] = sl->model; p[6] = sl->on;
        p[7] = sl->model < lean_model_count ? lean_model_table[sl->model].engine : 0u;
        memcpy(p + 8, sl->knob, LEAN_KNOBS);
        memcpy(&gw, &g, 4);
        put32(p + 8 + LEAN_KNOBS, gw);
        if (sl->model >= lean_model_count || !lean_model_table[sl->model].data) dsp_model[s] = sl->model;
        return head(p, LEAN_CMD_SLOT, 12 + LEAN_KNOBS);
    }
    if (hold_sent) {
        hold_sent = 0;
        gp5_log("rig: patch %u on the DSP", ui.patch_no + 1u);
        p[4] = 0;
        return head(p, LEAN_CMD_HOLD, 5);
    }
    if (order_dirty) {
        order_dirty = 0;
        memcpy(p + 4, rig_want.order, LEAN_SLOTS);
        return head(p, LEAN_CMD_ORDER, 4 + LEAN_SLOTS);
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
    if (resend && ++fails >= 3u) { resend = fails = 0; quiet_until = gp5_ms() + 500u; return 0; }
    if (!resend) fails = 0, last_n = next_frame(last);
    resend = 0;
    memcpy(p, last, last_n);
    return last_n;
}

void fw_frame_reply(int ok, const uint8_t *r, unsigned n)
{
    resend = !ok && (last[0] | last[1] << 8) != LEAN_CMD_STATUS;    /* a lost status query is just the next one */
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
    memset(dsp_model, DSP_UNKNOWN, sizeof dsp_model);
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
    for (unsigned s = 0; s < LEAN_SLOTS; s++)
        if (memcmp(&p->slot[s], &rig_want.slot[s], sizeof p->slot[s])) {
            if (blob_at >= 0 && p->slot[s].model != rig_want.slot[s].model && needs_data(s)) blob_at = -1;
            slot_dirty |= (uint16_t)(1u << s);
        }
    order_dirty |= memcmp(p->order, rig_want.order, LEAN_SLOTS) != 0;
    if (cab_mix_at >= 0) dsp_model[LEAN_CAB] = DSP_UNKNOWN, blob_at = -1;     /* the cab goes again, whole, under the patch's hold */
    rig_want = *p;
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

void lean_engine_order(const uint8_t *order)
{
    memcpy(rig_want.order, order, LEAN_SLOTS);
    order_dirty = 1;
}

void lean_engine_slot_on(unsigned slot, int on)
{
    rig_want.slot[slot].on = (uint8_t)on;
    knob_dirty[slot] |= 0x8000u;
}

void lean_engine_tempo(uint16_t bpm10) { send(LEAN_ID_TEMPO, bpm10); }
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
    for (unsigned i = 0; i < LEAN_SLOTS; i++) s->slot_cycles[i] = status[LEAN_ST_SLOT + 2u * i + 1u];
}

static uint32_t store_id(unsigned n) { return 0x4C575131u + n; }   /* "LWQ1".. ("LWP1".. held eight slots) */
/* a saved patch names models by their place in this pack's table: one saved with another pack is not taken */
typedef struct { uint32_t pack; lean_patch p; } stored_patch;

int lean_store_load(unsigned n, lean_patch *p)       /* one saved before switch assignments loads with none */
{
    stored_patch s;
    memset(&s, 0, sizeof s);
    unsigned got = gp5_store_load(store_id(n), &s, sizeof s);
    if ((got != sizeof s && got != offsetof(stored_patch, p.assign)) || s.pack != lean_pack_id) return 0;
    *p = s.p;
    return 1;
}

int lean_store_save(unsigned n, const lean_patch *p)
{
    stored_patch s = { lean_pack_id, *p };
    return gp5_store_save(store_id(n), &s, sizeof s);
}

#define GLOBAL_ID 0x4C574731u                                  /* "LWG1" */
int lean_global_load(lean_global *g)       /* one saved before "Adjusted for" or the jack loads with None, Volume */
{
    memset(g, 0, sizeof *g);
    unsigned n = gp5_store_load(GLOBAL_ID, g, sizeof *g);
    return n == sizeof *g || n == offsetof(lean_global, jack) || n == offsetof(lean_global, cab_for);
}
int lean_global_save(const lean_global *g) { return gp5_store_save(GLOBAL_ID, g, sizeof *g); }

static int slot_plays(unsigned s, unsigned engine)
{
    unsigned m = rig_want.slot[s].model;
    return m < lean_model_count && lean_model_table[m].engine == engine && rig_want.slot[s].on;
}

/* the audio link's interrupt: the DSP's post-cab block in, the delay and hall to add back out (rig/lean_wet.c) */
static void on_block(const int32_t *in, int32_t *out)
{
    lean_wet p = { slot_plays(LEAN_DELAY, LEAN_ENGINE_DELAY), { rig_want.slot[LEAN_DELAY].knob[0],
                   rig_want.slot[LEAN_DELAY].knob[1], rig_want.slot[LEAN_DELAY].knob[2] },
                   slot_plays(LEAN_REVERB, LEAN_ENGINE_HALL), { rig_want.slot[LEAN_REVERB].knob[0], rig_want.slot[LEAN_REVERB].knob[1] } };
    lean_wet_block(&p, (const float *)(const void *)(in + 1), (float *)(void *)(out + 1), (float *)(void *)(out + 1 + GP5_BLOCK));
    out[0] = in[0];
}

#ifdef GP5_LINK_PIPELINED
#include <nds32_intrinsic.h>
/* bench (build.py --bench pipe16): a series stage here, the DSP's block back at half level, then busy until bench_load %
 * of the block; 10 s phases: answer in the next exchange at 0, 40 and 69 %, one exchange later at 69 %; fw_tick logs each */
extern volatile uint32_t gp5_link_t_in, gp5_link_t_out, gp5_link_mid, gp5_link_lost, gp5_link_early;
#define BENCH_BLOCK (GP5_CTL_MHZ * 1000000u / GP5_SAMPLE_RATE * GP5_BLOCK)
static volatile uint32_t bench_load, bench_n, bench_dur, bench_gap = ~0u, bench_entry, bench_prev_in, bench_dsp[3];
static void bench_block(const int32_t *in, int32_t *out)
{
    uint32_t t = __nds32__mfsr(NDS32_SR_PFMC0), dur = gp5_link_t_out - bench_prev_in, gap = gp5_link_t_in - gp5_link_t_out;
    bench_prev_in = gp5_link_t_in;
    if (bench_n++) {                        /* the handler before this one: its whole run, and the idle time since */
        bench_dur = dur > bench_dur ? dur : bench_dur;
        bench_gap = gap < bench_gap ? gap : bench_gap;
    }
    bench_entry = t - gp5_link_t_in > bench_entry ? t - gp5_link_t_in : bench_entry;
    out[0] = in[0];
    for (unsigned n = 1; n <= GP5_BLOCK; n++) ((float *)(void *)out)[n] = 0.5f * ((const float *)(const void *)in)[n];
    for (unsigned i = 0; i < 3u; i++) bench_dsp[i] = (uint32_t)in[GP5_BLOCK + 1u + i];
    while (__nds32__mfsr(NDS32_SR_PFMC0) - gp5_link_t_in < bench_load * (BENCH_BLOCK / 100u)) {}
}

#include "../../test/ctl_bench.c"
static void bench_tick(uint32_t now)
{
    static uint32_t phase_end, mid, lost, early;
    if (!phase_end) phase_end = now + 10000u, ctl_bench_run();
    if ((int32_t)(now - phase_end) < 0) return;
    gp5_log("pipe bench: answer %s, load %u %%, %u blocks, handler max %u cycles (on_block entry %u), min idle %u of %u; re-armed "
            "mid-exchange %u, lost %u, early %u; DSP repeats %u, skips %u, lag %u blocks",
            gp5_link_now ? "next exchange" : "one later", (unsigned)bench_load, (unsigned)bench_n, (unsigned)bench_dur, (unsigned)bench_entry, (unsigned)bench_gap,
            (unsigned)BENCH_BLOCK, (unsigned)(gp5_link_mid - mid), (unsigned)(gp5_link_lost - lost),
            (unsigned)(gp5_link_early - early), (unsigned)bench_dsp[0], (unsigned)bench_dsp[1], (unsigned)bench_dsp[2]);
    mid = gp5_link_mid, lost = gp5_link_lost, early = gp5_link_early;
    bench_n = bench_dur = bench_entry = 0, bench_gap = ~0u;
    static const uint8_t phases[4][2] = { { 1, 0 }, { 1, 40 }, { 1, 69 }, { 0, 69 } };
    static unsigned phase;
    phase = (phase + 1u) % 4u;
    gp5_link_now = phases[phase][0], bench_load = phases[phase][1];
    phase_end = now + 10000u;
}
#endif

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
#ifdef GP5_LINK_PIPELINED
    gp5_link_start(bench_block);
#else
    gp5_link_start(on_block);
#endif
}

/* for the computer (gp5_link.py set / 7E 11): 0x100 + n loads patch n, 0x200 switches the DSP's test signal, 0x201 sends
 * a looper command (enum lean_loop_cmd) as the footswitches would; 0x300 + 2i
 * and + 1 read the low and high half of the DSP's status word i (lean_link.h), 0x3FF the patch the DSP plays */
int fw_param_get(uint32_t id, uint32_t *value)
{
    if (id >= 0x300u && id < 0x300u + 2u * LEAN_STATUS_WORDS) {
        *value = status[(id - 0x300u) / 2u] >> (16u * (id & 1u)) & 0xFFFFu;
        held_reset |= id == 0x301u + 2u * LEAN_ST_CLIPS;
        return 1;
    }
    if (id == 0x3FFu) { *value = (uint32_t)(hold_sent || blob_at >= 0) << 15 | ui.patch_no; return 1; }
    return 0;
}

int fw_param_set(uint32_t id, uint32_t value)
{
    if (id >= 0x100u && id < 0x100u + lean_factory_count) return lean_ui_patch(id - 0x100u);
    if (id == 0x200u) { send(LEAN_ID_TEST, value); return 1; }
    if (id == 0x201u) { send(LEAN_ID_LOOPER, value); return 1; }
    return 0;
}

void fw_tick(void)
{
    lean_ui_tick(gp5_ms());
    clock_tick(gp5_ms());
#ifdef GP5_LINK_PIPELINED
    bench_tick(gp5_ms());
#endif
}
void fw_foot_down(void) { lean_ui_footswitch(0, 1, gp5_ms()); }
void fw_foot_up(void) { lean_ui_footswitch(0, 0, gp5_ms()); }
void fw_para_click(void) { lean_ui_para_click(); }
void fw_para_hold(void) { lean_ui_para_hold(); }
static uint8_t para_pushed;
void fw_para_down(void) { para_pushed = 1; }
void fw_para_up(void) { para_pushed = 0; }
void fw_para_turn(int detents)              /* clockwise: the next device right, the next row down; pushed: moves it */
{
    if (para_pushed) lean_ui_para_move(detents);
    else lean_ui_para_turn(detents);
}
void fw_gp50_encoder_turn(unsigned encoder, int detents) { lean_ui_knob(encoder, detents); }
void fw_gp50_expression(unsigned value) { lean_ui_expression((uint8_t)value); }
void fw_gp50_jack_ring(unsigned raw) { lean_ui_jack(1, raw < 100u); }   /* half stock's pedal range */

void fw_gp50_button(unsigned button, int down)
{
    if (button == GP50_BUTTON_FS2) lean_ui_footswitch(1, down, gp5_ms());
    else if (button == GP50_BUTTON_GLOBAL) lean_ui_global(down, gp5_ms());
    else if (down) lean_ui_button(button, gp5_ms());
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
