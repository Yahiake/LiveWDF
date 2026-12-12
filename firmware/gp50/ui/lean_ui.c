#include "lean_ui.h"
#include "lean_engine.h"
#include "lean_footswitch.h"
#include "lean_icons.h"
#include "../opengp5/lean_link.h"
#include "../audio/lean_looper.h"
#include "../audio/lean_tuner.h"
#include "gp5_font.h"
#include "fonts/sans_12.h"
#include "fonts/sans_16.h"
#include "fonts/sans_20.h"
#include "fonts/sans_24.h"
#include "fonts/sans_32.h"
#include "fonts/sans_40.h"
#include <math.h>
#include <string.h>

enum { S_PLAY, S_DETAIL, S_PICK, S_LOOPER, S_TUNER, S_GLOBAL, S_PRESETS, S_METRO };
enum { BG = 0x000000, FG = 0xFFFFFF, DIM = 0x8C8C8C, FAINT = 0x3A3A3A, MINT = 0x3FE0B0, RED = 0xFF4A4A,
       AMBER = 0xFFB020, GREEN = 0x45E05A, SEL = 0x1C3A4A };
#define MESSAGE_MS 1800u
#define PATCH_LEVEL_NAME "Patch Lvl"                     /* the patch view's right knob: the patch's level byte */
#define HOLD_MS 600u
#define RIGS_MAX 252u                                    /* the two headings, saved patches and factory rigs */
enum { RIG_FACTORY = 0x80u, RIG_MINE_HEAD = 0xFEu, RIG_FACTORY_HEAD = 0xFFu };
#define TAP_TIMEOUT_MS 2000u
enum { PICK_DEVICE, PICK_CAB_FOR, PICK_JACK };
#define JACK_CALIBRATE 5u                                /* the Exp jack list's row after its choices */

static const char *const jack_name[] = { "Volume", "Wah", "1 switch", "2 switches", "Off", "Calibrate heel / toe" };
static const char *const switch_name[] = { "A", "B", "Jack" };
static const char *const loop_word[] = { "EMPTY", "RECORD", "PLAY", "OVERDUB", "STOPPED" };
static const char *const note_name[12] = { "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B" };

static struct {
    lean_patch patch;
    lean_global global, saved_global;
    lean_fs fs;
    lean_engine_status st;
    uint32_t now, taps[8], ntaps, msg_until, global_t0, drum_t0;
    uint8_t screen, back, patch_no, focus, page, row, pick, swallow, tuner_mute, rec_level, play_level, dirty;
    uint8_t msg_bad, hint, preset, global_down, nrigs, rigs[RIGS_MAX], pick_for, exp_value, calibrating, assigning, knob_sel, jack_down;
    uint8_t drum_down, metro_on;
    unsigned cal_lo, cal_hi;
    char msg[3][28];
} ui;

static void patch_label(char *s);
static void switch_press(unsigned sw);
static int switch_on(unsigned sw);
static int pedal_wah(void);
static int jack_switch(void);

static void factory_patch(unsigned n, lean_patch *p) { *p = lean_factory[n]; }

static void fmt_u(char *s, unsigned v)
{
    char t[12];
    unsigned n = 0;
    do { t[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (n) *s++ = t[--n];
    *s = 0;
}

static char *put(char *s, const char *a) { while (*a) *s++ = *a++; *s = 0; return s; }
static char *put_u(char *s, unsigned v) { fmt_u(s, v); return s + strlen(s); }
static char *put_tenths(char *s, unsigned v) { s = put_u(s, v / 10u); *s++ = '.'; return put_u(s, v % 10u); }

static void message(int bad, const char *a, const char *b, const char *c)
{
    strncpy(ui.msg[0], a, sizeof ui.msg[0] - 1u);
    strncpy(ui.msg[1], b ? b : "", sizeof ui.msg[1] - 1u);
    strncpy(ui.msg[2], c ? c : "", sizeof ui.msg[2] - 1u);
    ui.msg_bad = (uint8_t)bad;
    ui.msg_until = ui.now + MESSAGE_MS;
    ui.dirty = 1;
}

static void focus_first(void)
{
    ui.focus = LEAN_AMP;
    for (unsigned s = 0; s < LEAN_SLOTS && ui.patch.slot[ui.focus].model == LEAN_NO_MODEL; s++)
        if (ui.patch.slot[s].model != LEAN_NO_MODEL) ui.focus = (uint8_t)s;
    ui.row = ui.focus;
    ui.page = 0;
}

static int load(unsigned n)
{
    lean_patch p;
    int fits;
    if (!lean_store_load(n, &p)) factory_patch(n, &p);
    uint32_t c = lean_budget_try(&p, LEAN_SLOTS, 0, &fits);
    if (!fits) {
        char a[28], b[28], *e;
        if (ui.msg_until) return 0;
        e = put(a, n < 9u ? "P0" : "P"); e = put_u(e, n + 1u); put(e, " does not fit");
        e = put(b, "needs "); e = put_u(e, lean_cycles_pct(c)); put(e, "%");
        message(1, a, b, 0);
        return 0;
    }
    ui.patch = p;
    ui.patch_no = (uint8_t)n;
    ui.assigning = 0;
    focus_first();
    lean_engine_load(&ui.patch);
    ui.dirty = 1;
    return 1;
}

static void step_patch(int dir)
{
    ui.msg_until = 0;                                    /* only the first refused patch is named */
    for (unsigned i = 1; i <= lean_factory_count; i++)
        if (load((ui.patch_no + lean_factory_count + (unsigned)(dir * (int)i)) % lean_factory_count)) break;
    if (ui.msg_until) { char *e = put(ui.msg[2], "skipped, now "); patch_label(e); }
}

void lean_ui_init(void)
{
    memset(&ui, 0, sizeof ui);
    ui.rec_level = ui.play_level = 100;
    ui.exp_value = 255u;
    if (!lean_global_load(&ui.global)) ui.global = (lean_global){ LEAN_GAIN_0DB, LEAN_GAIN_0DB, LEAN_GAIN_0DB, 20 };
    if (!ui.global.metro_beats) ui.global.metro_beats = 4, ui.global.metro_level = 50;
    ui.saved_global = ui.global;
    lean_engine_global(&ui.global);
    lean_engine_pedal_wah(ui.exp_value, ui.global.jack == LEAN_JACK_WAH && pedal_wah() ? LEAN_PEDAL_WAH
                                  : ui.global.jack == LEAN_JACK_VOLUME ? LEAN_PEDAL_VOLUME : LEAN_PEDAL_OFF);
    if (!load(0)) load(1);
    ui.dirty = 1;
}

static void tap_tempo(void)                               /* the last up to four intervals, 40..240 BPM */
{
    if (ui.ntaps && ui.now - ui.taps[(ui.ntaps - 1u) & 7u] > TAP_TIMEOUT_MS) ui.ntaps = 0;
    ui.taps[ui.ntaps++ & 7u] = ui.now;
    if (ui.ntaps < 2u) return;
    unsigned n = ui.ntaps < 5u ? ui.ntaps : 5u;
    uint32_t span = ui.taps[(ui.ntaps - 1u) & 7u] - ui.taps[(ui.ntaps - n) & 7u];
    uint32_t bpm10 = span ? 600000u * (n - 1u) / span : 2400u;
    ui.patch.bpm10 = (uint16_t)(bpm10 < 400u ? 400u : bpm10 > 2400u ? 2400u : bpm10);
    lean_engine_tempo(ui.patch.bpm10);
    ui.dirty = 1;
}

static const lean_model *model_of(unsigned slot)
{
    unsigned m = ui.patch.slot[slot].model;
    return m < lean_model_count ? &lean_model_table[m] : 0;
}

static void enter(unsigned screen)
{
    ui.calibrating = ui.assigning = 0;
    if ((ui.screen == S_GLOBAL || ui.screen == S_METRO) && memcmp(&ui.global, &ui.saved_global, sizeof ui.global) && !lean_global_save(&ui.global))
        ui.saved_global = ui.global;
    if (ui.screen == S_TUNER) lean_engine_tuner(0, 0);
    if (screen == S_TUNER) { ui.back = ui.screen == S_LOOPER ? S_LOOPER : S_PLAY; lean_engine_tuner(1, !ui.tuner_mute); }
    if (screen == S_PLAY && model_of(ui.focus) && ui.page * 3u >= model_of(ui.focus)->knobs) ui.page = 0;
    ui.screen = (uint8_t)screen;
    ui.msg_until = 0;
    ui.dirty = 1;
}

int lean_ui_patch(unsigned n)
{
    ui.msg_until = 0;
    if (n >= lean_factory_count || !load(n)) return 0;
    enter(S_PLAY);
    return 1;
}

static void footswitch_event(int e)
{
    static const uint8_t to_looper[] = {
        [LEAN_FS_A_PRESS] = LEAN_LOOP_A_PRESS, [LEAN_FS_B_PRESS] = LEAN_LOOP_B_PRESS,
        [LEAN_FS_A_COMMIT] = LEAN_LOOP_COMMIT, [LEAN_FS_B_COMMIT] = LEAN_LOOP_COMMIT, [LEAN_FS_CANCEL] = LEAN_LOOP_CANCEL,
        [LEAN_FS_A_RELEASE] = LEAN_LOOP_A_RELEASE, [LEAN_FS_A_HOLD] = LEAN_LOOP_A_HOLD, [LEAN_FS_B_HOLD] = LEAN_LOOP_B_HOLD,
    };
    if (ui.swallow) return;
    if (ui.screen == S_TUNER) {
        if (e == LEAN_FS_A_PRESS || e == LEAN_FS_B_PRESS) { enter(ui.back); ui.swallow = 1; }
        return;
    }
    if (e == LEAN_FS_CHORD_SHORT) { enter(S_TUNER); return; }
    if (e == LEAN_FS_CHORD_HINT) { ui.hint = 1; ui.msg_until = 0; ui.dirty = 1; return; }
    if (e == LEAN_FS_CHORD_LONG) { ui.hint = 0; enter(ui.screen == S_LOOPER ? S_PLAY : S_LOOPER); return; }
    if (ui.screen == S_LOOPER) {
        if (e < (int)sizeof to_looper && to_looper[e]) lean_engine_looper(to_looper[e]);
        return;
    }
    if (e != LEAN_FS_A_COMMIT && e != LEAN_FS_B_COMMIT) return;
    /* A and B are mappable only while the jack holds one or two switches; otherwise they change patches */
    if (jack_switch() || ui.assigning) switch_press(e == LEAN_FS_B_COMMIT);
    else step_patch(e == LEAN_FS_A_COMMIT ? -1 : 1);
}

static void drain_footswitch(void)
{
    for (int e; (e = lean_fs_next(&ui.fs)) != LEAN_FS_NONE;) footswitch_event(e);
    if (ui.swallow && !ui.fs.down[0] && !ui.fs.down[1]) ui.swallow = 0;
    if (ui.hint && !(ui.fs.down[0] && ui.fs.down[1])) { ui.hint = 0; ui.dirty = 1; }
}

void lean_ui_footswitch(unsigned sw, int down, uint32_t ms)
{
    ui.now = ms;
    lean_fs_edge(&ui.fs, sw, down, ms);
    drain_footswitch();
}

static void rig_of(uint8_t item, lean_patch *p)
{
    if (item & RIG_FACTORY) factory_patch(item & 0x7Fu, p);
    else lean_store_load(item, p);
}

/* the rig list: the saved patches, then the factory rigs, each under its heading */
static void open_rigs(void)
{
    lean_patch p;
    ui.nrigs = 0;
    for (unsigned n = 0; n < lean_factory_count; n++)
        if (lean_store_load(n, &p)) {
            if (!ui.nrigs) ui.rigs[ui.nrigs++] = RIG_MINE_HEAD;
            ui.rigs[ui.nrigs++] = (uint8_t)n;
        }
    ui.rigs[ui.nrigs++] = RIG_FACTORY_HEAD;
    for (unsigned n = 0; n < lean_factory_count; n++) ui.rigs[ui.nrigs++] = (uint8_t)(RIG_FACTORY | n);
    ui.preset = 1;
    enter(S_PRESETS);
}

void lean_ui_tick(uint32_t ms)
{
    lean_engine_status st;
    ui.now = ms;
    lean_fs_tick(&ui.fs, ms);
    drain_footswitch();
    if (ui.msg_until && (int32_t)(ms - ui.msg_until) >= 0) { ui.msg_until = 0; ui.dirty = 1; }
    if (ui.global_down && ms - ui.global_t0 >= HOLD_MS) { ui.global_down = 0; open_rigs(); }
    if (ui.drum_down && ms - ui.drum_t0 >= HOLD_MS) { ui.drum_down = 0; ui.ntaps = 0; if (ui.screen != S_METRO) enter(S_METRO); }
    unsigned raw;
    if (ui.calibrating && lean_engine_pedal_raw(&raw) && (raw < ui.cal_lo || raw > ui.cal_hi)) {
        if (raw < ui.cal_lo) ui.cal_lo = raw;
        if (raw > ui.cal_hi) ui.cal_hi = raw;
        ui.dirty = 1;
    }
    for (unsigned sw = 0; sw < 2u; sw++)
        lean_engine_ring_led(sw, jack_switch() && (ui.assigning || ui.global.jack == LEAN_JACK_SWITCHES)
                                  ? switch_on(sw) : -1);
    lean_engine_status_get(&st);
    if (ui.screen != S_GLOBAL) st.in_peak = 0.0f;       /* only the global page has a meter: no redraw for it elsewhere */
    st.out_peak = 0.0f;
    if (memcmp(&st, &ui.st, sizeof st)) { ui.st = st; ui.dirty = 1; }
}

/* the global page: two rows of three knobs like a device's, a gap where nothing is yet */
static const char *const global_name[6] = { "In dB", 0, "Out dB", "USB dB", "A Hz", 0 };
static const int global_max[6] = { LEAN_GAIN_0DB + 48, 0, LEAN_GAIN_0DB + 12, LEAN_GAIN_0DB, 40, 0 };

static uint8_t *global_cell(unsigned k)
{
    switch (k) {
    case 0: return &ui.global.input;
    case 2: return &ui.global.output;
    case 3: return &ui.global.usb;
    case 4: return &ui.global.a4;
    }
    return 0;
}

static void turn_knob(unsigned slot, unsigned k, int detents)
{
    const lean_model *m = model_of(slot);
    if (!m || k >= m->knobs) return;
    const lean_switch *sw = lean_switch_of(ui.patch.slot[slot].model);
    if (sw && sw->knob == k) {                    /* a switch's knob snaps between the throws its Lites were fitted at */
        unsigned t = (unsigned)((ui.patch.slot[slot].knob[k] * (sw->throws - 1u) + 127u) / 255u);
        t = (unsigned)((int)t + detents + (int)sw->throws) % sw->throws;
        ui.patch.slot[slot].knob[k] = (uint8_t)(t * 255u / (sw->throws - 1u));
        ui.patch.slot[slot].model = (uint8_t)lean_throw_member(sw->model, t);   /* the throw's own Lite plays (PR 302:
                                                                                   a throw's move reloads the Lite) */
        lean_engine_load(&ui.patch);
        ui.dirty = 1;
        return;
    }
    int v = ui.patch.slot[slot].knob[k] + detents * 5;
    ui.patch.slot[slot].knob[k] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
    lean_engine_knob(slot, k, ui.patch.slot[slot].knob[k]);
    ui.dirty = 1;
}

static void metro_send(void) { lean_engine_metronome(ui.metro_on, ui.global.metro_beats, ui.global.metro_level); }

static void metro_knob(unsigned knob, int detents)       /* L: tempo, M: beats per bar, R: level */
{
    if (knob == LEAN_LEFT) {
        int b = ((int)ui.patch.bpm10 + 5) / 10 + detents;
        ui.patch.bpm10 = (uint16_t)(10 * (b < 40 ? 40 : b > 240 ? 240 : b));
        lean_engine_tempo(ui.patch.bpm10);
    } else {
        int beats = knob == LEAN_MIDDLE, hi = beats ? 8 : 100;
        uint8_t *v = beats ? &ui.global.metro_beats : &ui.global.metro_level;
        int x = *v + (beats ? detents : 5 * detents);
        *v = (uint8_t)(x < beats ? beats : x > hi ? hi : x);
        metro_send();
    }
    ui.dirty = 1;
}

void lean_ui_knob(unsigned knob, int detents)
{
    ui.msg_until = 0;
    if (ui.screen == S_METRO) { metro_knob(knob, detents); return; }
    if (ui.screen == S_GLOBAL) {
        unsigned k = ui.page * 3u + knob;
        uint8_t *v = global_cell(k);
        if (!v) return;
        int x = *v + detents;
        *v = (uint8_t)(x < 0 ? 0 : x > global_max[k] ? global_max[k] : x);
        lean_engine_global(&ui.global);
        ui.dirty = 1;
        return;
    }
    if (ui.screen == S_LOOPER) {
        uint8_t *l = knob == LEAN_LEFT ? &ui.rec_level : knob == LEAN_RIGHT ? &ui.play_level : 0;
        if (!l) return;
        int v = *l + detents * 5;
        *l = (uint8_t)(v < 0 ? 0 : v > 100 ? 100 : v);
        lean_engine_looper_levels(ui.rec_level, ui.play_level);
        ui.dirty = 1;
        return;
    }
    if (ui.screen == S_PLAY && knob == LEAN_RIGHT) {     /* 0.5 dB a detent, at least one step of the byte */
        int v = ui.patch.level, n = (int)floorf((float)v * powf(10.0f, (float)detents * 0.025f) + 0.5f);
        n = n != v ? n : v + (detents > 0 ? 1 : -1);
        ui.patch.level = (uint8_t)(n < 0 ? 0 : n > 255 ? 255 : n);
        lean_engine_level(ui.patch.level);
        ui.dirty = 1;
    } else if (ui.screen == S_PLAY || ui.screen == S_DETAIL) turn_knob(ui.focus, ui.page * 3u + knob, detents);
}

static unsigned recommended_cab(const lean_patch *p)       /* the amp's recommended cab, else the power amp's */
{
    unsigned a = p->slot[LEAN_AMP].model, w = p->slot[LEAN_POWER].model;
    unsigned c = a < lean_model_count ? lean_model_table[a].cab : LEAN_NO_MODEL;
    return c != LEAN_NO_MODEL || w >= lean_model_count ? c : lean_model_table[w].cab;
}

/* the cab picker's row 1 is the amp's recommended cab, Empty one step above it */
static unsigned recommended_row(void) { return ui.row == LEAN_CAB && recommended_cab(&ui.patch) != LEAN_NO_MODEL; }

static unsigned pick_count(void)
{
    unsigned n = 1 + recommended_row();
    if (ui.pick_for) return ui.pick_for == PICK_JACK ? JACK_CALIBRATE + 1u : lean_playback_count + 1u;
    for (unsigned m = 0; m < lean_model_count; m++) n += lean_model_table[m].kind == ui.row && lean_throw_of(m) == 0xFFu;
    return n;
}

static unsigned pick_model(unsigned row)                  /* row 0: empty; a switch's member rows stay hidden */
{
    if (recommended_row() && row && !--row) return recommended_cab(&ui.patch);
    for (unsigned m = 0; m < lean_model_count && row; m++)
        if (lean_model_table[m].kind == ui.row && lean_throw_of(m) == 0xFFu && !--row) return m;
    return LEAN_NO_MODEL;
}

static int wrap(int v, int n) { return ((v % n) + n) % n; }

static unsigned slot_at(unsigned pos) { return pos < LEAN_SLOTS ? ui.patch.order[pos] : LEAN_SLOTS + 1u; }   /* past them: the looper's icon */

static unsigned pos_of(unsigned row)
{
    unsigned p = 0;
    while (p < LEAN_SLOTS && slot_at(p) != row) p++;
    return p;
}

static int wet(unsigned slot)              /* the control CPU's delay or hall (rig/lean_wet.c) */
{
    unsigned m = slot < LEAN_SLOTS ? ui.patch.slot[slot].model : LEAN_NO_MODEL;
    return m < lean_model_count && (lean_model_table[m].engine == LEAN_ENGINE_DELAY || lean_model_table[m].engine == LEAN_ENGINE_HALL);
}

/* the delay and the hall share the DSP's one feed to the control CPU (lean_rig.c rig_wet_at): the hall follows the delay */
static int paired(void) { return wet(LEAN_DELAY) && wet(LEAN_REVERB); }

static void pair(void)
{
    uint8_t *o = ui.patch.order;
    if (!paired()) return;
    unsigned r = pos_of(LEAN_REVERB);
    memmove(o + r, o + r + 1, LEAN_SLOTS - 1u - r);
    unsigned d = pos_of(LEAN_DELAY);
    memmove(o + d + 2, o + d + 1, LEAN_SLOTS - 2u - d);
    o[d + 1] = LEAN_REVERB;
}

void lean_ui_para_move(int detents)
{
    if (ui.screen != S_PLAY) return;
    unsigned row = paired() && ui.row == LEAN_REVERB ? LEAN_DELAY : ui.row, k = 1u + (paired() && row == LEAN_DELAY);
    uint8_t *o = ui.patch.order;
    for (int step = detents > 0 ? 1 : -1; detents; detents -= step) {
        int p = (int)pos_of(row), q = step > 0 ? p + (int)k : p - 1;
        if (q < 0 || q >= (int)LEAN_SLOTS) break;
        int m = paired() && o[q] == (step > 0 ? LEAN_DELAY : LEAN_REVERB) ? 2 : 1;   /* the pair passes whole */
        int lo = step > 0 ? p : q - m + 1, n = (int)k + m;
        uint8_t seg[4];
        for (int i = 0; i < n; i++) seg[i] = o[lo + (i + (step > 0 ? (int)k : m)) % n];
        memcpy(o + lo, seg, (size_t)n);
    }
    lean_engine_order(ui.patch.order);
    ui.dirty = 1;
}

void lean_ui_para_turn(int detents)
{
    ui.msg_until = 0;
    switch (ui.screen) {
    case S_PLAY:
        ui.focus = ui.row = (uint8_t)slot_at((unsigned)wrap((int)pos_of(ui.row) + detents, LEAN_SLOTS));
        ui.page = 0;
        break;
    case S_GLOBAL: ui.page = (uint8_t)wrap(ui.page + detents, 5); break;      /* two knob rows, three sections */
    case S_PRESETS:
        for (int step = detents > 0 ? 1 : -1; detents; detents -= step)
            do ui.preset = (uint8_t)wrap(ui.preset + step, ui.nrigs); while (ui.rigs[ui.preset] >= RIG_MINE_HEAD);
        break;
    case S_DETAIL: {
        const lean_model *m = model_of(ui.focus);
        if (ui.assigning && m && m->knobs) {
            ui.knob_sel = (uint8_t)wrap(ui.knob_sel + detents, m->knobs);
            ui.page = ui.knob_sel / 3u;
            break;
        }
        unsigned pages = m && (m->knobs || m->kind == LEAN_CAB) ? (m->knobs + 2u) / 3u + (m->kind == LEAN_CAB) : 1u;
        ui.page = (uint8_t)wrap(ui.page + detents, (int)pages);
        break;
    }
    case S_PICK: ui.pick = (uint8_t)wrap(ui.pick + detents, (int)pick_count()); break;
    case S_LOOPER: step_patch(detents > 0 ? 1 : -1); break;
    }
    ui.dirty = 1;
}

static void pick_device(void)
{
    if (ui.pick_for == PICK_JACK) {
        enter(S_GLOBAL);
        if (ui.pick == JACK_CALIBRATE) { ui.calibrating = 1, ui.cal_lo = ~0u, ui.cal_hi = 0; return; }
        ui.global.jack = ui.pick;
        lean_engine_global(&ui.global);
        lean_engine_pedal_wah(ui.exp_value, ui.pick == LEAN_JACK_WAH && pedal_wah() ? LEAN_PEDAL_WAH
                                   : ui.pick == LEAN_JACK_VOLUME ? LEAN_PEDAL_VOLUME : LEAN_PEDAL_OFF);
        return;
    }
    if (ui.pick_for) {
        ui.global.cab_for = ui.pick;
        lean_engine_global(&ui.global);
        enter(S_GLOBAL);
        return;
    }
    unsigned m = pick_model(ui.pick);
    int fits;
    uint32_t c = lean_budget_try(&ui.patch, ui.row, m, &fits);
    if (!fits) {
        char a[64], b[28], *e;
        e = put(a, lean_model_table[m].name); put(e, " won't fit");
        e = put(b, "patch would need "); e = put_u(e, lean_cycles_pct(c)); put(e, "%");
        message(1, a, b, 0);
        return;
    }
    unsigned was = recommended_cab(&ui.patch), rec;
    if (m == LEAN_NO_MODEL) ui.patch.slot[ui.row].model = LEAN_NO_MODEL;
    else lean_slot_set(&ui.patch.slot[ui.row], m);
    pair();
    lean_slot *cab = &ui.patch.slot[LEAN_CAB];
    if (ui.row != LEAN_CAB && cab->model == was && (rec = recommended_cab(&ui.patch)) != LEAN_NO_MODEL && rec != was &&
        (lean_budget_try(&ui.patch, LEAN_CAB, rec, &fits), fits)) {   /* a cab not chosen over the amp's follows it */
        if (cab->model == LEAN_NO_MODEL) lean_slot_set(cab, rec);
        else cab->model = (uint8_t)rec;
    }
    lean_engine_load(&ui.patch);
    ui.page = 0;
    enter(m == LEAN_NO_MODEL ? S_PLAY : S_DETAIL);
}

static void calibrate(void)                              /* stock's factory calibration: endpoints 6 above heel, 16 below toe */
{
    ui.calibrating = 0;
    if (ui.cal_hi < ui.cal_lo || ui.cal_hi - ui.cal_lo < 6u + 16u + 51u) { message(1, "too little movement", "rock it heel to toe", 0); return; }
    ui.global.exp_heel = (uint16_t)(ui.cal_lo + 6u), ui.global.exp_toe = (uint16_t)(ui.cal_hi - 16u);
    lean_engine_global(&ui.global);
    message(0, "pedal calibrated", 0, 0);
}

void lean_ui_para_click(void)
{
    if (ui.msg_until) { ui.msg_until = 0; ui.dirty = 1; return; }
    switch (ui.screen) {
    case S_PLAY:
        if (ui.patch.slot[ui.row].model != LEAN_NO_MODEL) { enter(S_DETAIL); break; }
        /* fall through: an empty slot goes straight to the picker */
    case S_DETAIL:
        ui.pick = ui.pick_for = PICK_DEVICE;
        {                                                   /* a member sits in the slot under its lead's picker row */
            unsigned m = ui.patch.slot[ui.row].model;
            const lean_switch *sw = lean_switch_of(m);
            if (sw) m = sw->model;
            for (unsigned r = 1; r < pick_count(); r++) if (pick_model(r) == m) ui.pick = (uint8_t)r;
            if (recommended_row()) ui.pick = 1;
        }
        enter(S_PICK);
        break;
    case S_PICK: pick_device(); break;
    case S_GLOBAL:
        if (ui.page == 2u) { ui.pick_for = PICK_CAB_FOR; ui.pick = ui.global.cab_for; enter(S_PICK); }
        else if (ui.page == 3u && ui.calibrating) calibrate();
        else if (ui.page == 3u) { ui.pick_for = PICK_JACK; ui.pick = ui.global.jack; enter(S_PICK); }
        else if (ui.page == 4u) { ui.global.reverse ^= 1u; ui.dirty = 1; }
        break;
    case S_PRESETS:                                      /* into the patch being played, saved only by Save */
        rig_of(ui.rigs[ui.preset], &ui.patch);
        focus_first();
        lean_engine_load(&ui.patch);
        enter(S_PLAY);
        break;
    case S_TUNER: ui.tuner_mute ^= 1u; lean_engine_tuner(1, !ui.tuner_mute); ui.dirty = 1; break;
    case S_METRO: ui.metro_on ^= 1u; metro_send(); ui.dirty = 1; break;
    }
}

void lean_ui_para_hold(void)
{
    if (ui.screen != S_PLAY || ui.patch.slot[ui.row].model == LEAN_NO_MODEL) return;
    ui.patch.slot[ui.row].on ^= 1u;
    lean_engine_slot_on(ui.row, ui.patch.slot[ui.row].on);
    ui.dirty = 1;
}

void lean_ui_global(int down, uint32_t ms)
{
    ui.now = ms;
    if (down) { ui.global_down = down > 0; ui.global_t0 = ms; return; }
    if (!ui.global_down) return;                         /* the hold has opened the factory rigs */
    ui.global_down = 0;
    ui.page = 0;
    enter(ui.screen == S_GLOBAL ? S_PLAY : S_GLOBAL);
}

static int assign_here(void)
{
    return (ui.screen == S_PLAY || ui.screen == S_DETAIL) && model_of(ui.focus) && (ui.screen == S_PLAY || model_of(ui.focus)->knobs);
}

void lean_ui_drum(int down, uint32_t ms)
{
    ui.now = ms;
    if (down) {
        ui.drum_down = 1, ui.drum_t0 = ms;
        if (!assign_here()) tap_tempo();                 /* a tap counts when it lands, not when it lets go */
        return;
    }
    int click = ui.drum_down && assign_here();          /* not after a hold, which has opened the metronome */
    ui.drum_down = 0;
    if (!click) return;
    ui.assigning ^= 1u;
    ui.knob_sel = (uint8_t)(ui.page * 3u);
    ui.dirty = 1;
}

void lean_ui_button(unsigned button, uint32_t ms)
{
    char a[28], *e;
    ui.now = ms;
    switch (button) {
    case LEAN_BUTTON_EXIT:
        if (ui.screen == S_PICK) enter(ui.pick_for ? S_GLOBAL : ui.patch.slot[ui.row].model == LEAN_NO_MODEL ? S_PLAY : S_DETAIL);
        else enter(ui.screen == S_TUNER ? ui.back : S_PLAY);
        break;
    case LEAN_BUTTON_SAVE:
        if (ui.screen == S_PRESETS) lean_ui_para_click();    /* the highlighted rig into this slot, then saved */
        e = put(a, lean_store_save(ui.patch_no, &ui.patch) ? "not saved P" : "saved P");
        put_u(e, ui.patch_no + 1u);
        message(0, a, ui.patch.name, 0);
        break;
    }
}

static void switch_press(unsigned sw)
{
    lean_assign *a = &ui.patch.assign[sw];
    char t[28], *e;
    /* the jack's switch only in its 1-switch mode, A and B only while the jack's own switch is there to free them */
    if (ui.global.jack != (sw == 2u ? LEAN_JACK_SWITCH : LEAN_JACK_SWITCHES)) {
        message(1, sw == 2u ? "the jack is no switch" : "A and B change patches", "Global: Exp jack", 0);
        return;
    }
    if (ui.assigning) {
        lean_assign n = { (uint8_t)(ui.focus + 1u), ui.screen == S_DETAIL ? ui.knob_sel : LEAN_ASSIGN_BLOCK, 0, 0 };
        if (n.knob != LEAN_ASSIGN_BLOCK) n.other = ui.patch.slot[ui.focus].knob[n.knob];
        e = put(put(t, switch_name[sw]), ": ");
        if (a->slot == n.slot && a->knob == n.knob) n.slot = 0, put(e, "nothing");      /* the same again clears it */
        else put(e, n.knob == LEAN_ASSIGN_BLOCK ? lean_kind_name[ui.focus] : model_of(ui.focus)->knob_name[n.knob]);
        *a = n;
        ui.assigning = 0;
        message(0, t, 0, 0);
        return;
    }
    if (!a->slot) return;
    lean_slot *s = &ui.patch.slot[a->slot - 1u];
    if (a->knob == LEAN_ASSIGN_BLOCK) { s->on ^= 1u; lean_engine_slot_on(a->slot - 1u, s->on); }
    else {
        uint8_t v = s->knob[a->knob];
        s->knob[a->knob] = a->other, a->other = v, a->on ^= 1u;
        lean_engine_knob(a->slot - 1u, a->knob, s->knob[a->knob]);
    }
    ui.dirty = 1;
}

static int switch_on(unsigned sw)                        /* -1: nothing assigned */
{
    const lean_assign *a = &ui.patch.assign[sw];
    if (!a->slot) return -1;
    return a->knob == LEAN_ASSIGN_BLOCK ? ui.patch.slot[a->slot - 1u].on : a->on;
}

void lean_ui_jack(unsigned line, int down)
{
    if (down == (int)(ui.jack_down >> line & 1u)) return;
    ui.jack_down ^= (uint8_t)(1u << line);
    if (!down) return;
    if (ui.global.jack == LEAN_JACK_SWITCHES) step_patch(line ^ ui.global.reverse ? 1 : -1);
    else switch_press(2);
}

/* the Wah slot's index in the kinds; LEAN_SLOTS when the pack has none */
static unsigned wah_slot(void)
{
    unsigned s = 0;
    while (s < LEAN_SLOTS && strcmp(lean_kind_name[s], "Wah")) s++;
    return s;
}

/* 1 when the Wah slot plays a model with a treadle knob (Cry Baby's "WAH WAH") */
static int jack_switch(void) { return ui.global.jack == LEAN_JACK_SWITCH || ui.global.jack == LEAN_JACK_SWITCHES; }

static int pedal_wah(void)
{
    unsigned wah = wah_slot();
    return wah < LEAN_SLOTS && model_of(wah) && model_of(wah)->knobs;
}

void lean_ui_expression(uint8_t value)
{
    unsigned wah = wah_slot();
    if (jack_switch()) { lean_ui_jack(0, value < 128u); return; }
    ui.exp_value = value;
    int treadle = ui.global.jack == LEAN_JACK_WAH && pedal_wah();
    lean_engine_pedal_wah(value, treadle ? LEAN_PEDAL_WAH
                                         : ui.global.jack == LEAN_JACK_VOLUME ? LEAN_PEDAL_VOLUME : LEAN_PEDAL_OFF);
    if (!treadle) return;
    ui.patch.slot[wah].knob[0] = value;                  /* the treadle */
    lean_engine_knob(wah, 0, value);
    ui.dirty = 1;
}

/* ---- drawing ---- */
static uint16_t *fb;

static void fill(int x, int y, int w, int h, uint32_t rgb)
{
    uint16_t c = gp5_color(rgb);
    for (int j = y < 0 ? 0 : y; j < y + h && j < LEAN_H; j++)
        for (int i = x < 0 ? 0 : x; i < x + w && i < LEAN_W; i++) fb[j * LEAN_W + i] = c;
}

static int text(int x, int y, const gp5_font_t *f, const char *s, uint32_t rgb)
{
    return gp5_draw_text(fb, LEAN_W, LEAN_H, x, y, f, s, rgb);
}

static void text_right(int right, int y, const gp5_font_t *f, const char *s, uint32_t rgb)
{
    text(right - gp5_text_width(f, s), y, f, s, rgb);
}

static void text_center(int cx, int y, const gp5_font_t *f, const char *s, uint32_t rgb)
{
    text(cx - gp5_text_width(f, s) / 2, y, f, s, rgb);
}

/* the largest font, from largest down, that fits s into w pixels */
static const gp5_font_t *fit(const char *s, int w, const gp5_font_t *largest)
{
    static const gp5_font_t *const fonts[] = { &gp5_font_sans_32, &gp5_font_sans_24, &gp5_font_sans_20,
                                               &gp5_font_sans_16, &gp5_font_sans_12 };
    unsigned i = 0;
    while (fonts[i] != largest) i++;
    while (i < 4u && gp5_text_width(fonts[i], s) > w) i++;
    return fonts[i];
}

/* s clipped with ".." to w pixels */
static void text_clip(int x, int y, const gp5_font_t *f, const char *s, int w, uint32_t rgb)
{
    char t[32];
    size_t n = strlen(s);
    strncpy(t, s, sizeof t - 1u);
    t[sizeof t - 1u] = 0;
    while (n > 1u && gp5_text_width(f, t) > w) { n--; t[n] = 0; if (n > 2u) { t[n - 1u] = '.'; t[n - 2u] = '.'; } }
    text(x, y, f, t, rgb);
}

static int bar_px(int w, uint32_t c)
{
    uint32_t limit = lean_budget_limit();
    return (int)((uint64_t)w * (c < limit ? c : limit) / limit);
}

/* the one budget bar of both processors: p's (with the picked model in the picker), its growth over base amber,
 * the slot's own share white */
static void footer_budget(const lean_patch *p, unsigned slot, uint32_t base, int fits)
{
    enum { X = 34, W = 88 };
    char s[16];
    uint32_t cycles = lean_patch_cycles(p), before, share = lean_slot_bar(p, slot, &before);
    int want = bar_px(W, cycles), now = bar_px(W, base);
    put(put_u(s, lean_cycles_pct(cycles)), "%");
    text(2, 112, &gp5_font_sans_12, "Load", DIM);
    fill(X, 117, W, 6, FAINT);
    fill(X, 117, want, 6, !fits ? RED : cycles > base ? AMBER : MINT);
    if (cycles > base) fill(X, 117, now, 6, MINT);
    if (share) fill(X + bar_px(W, before), 116, (bar_px(W, before + share) - bar_px(W, before)) | 1, 8, FG);
    text_right(158, 112, &gp5_font_sans_12, s, fits ? FG : RED);
}

static void patch_label(char *s)
{
    char *e = put(s, "P");
    if (ui.patch_no + 1u < 10u) *e++ = '0';
    put_u(e, ui.patch_no + 1u);
}

static const uint32_t loop_colour[] = { FAINT, RED, GREEN, AMBER, DIM };

static void loop_strip(int y)
{
    const lean_engine_status *s = &ui.st;
    if (s->loop_state == LEAN_LOOP_EMPTY) return;
    uint32_t num = s->loop_state == LEAN_LOOP_RECORDING ? s->loop_rec : s->loop_pos;
    uint32_t den = s->loop_state == LEAN_LOOP_RECORDING ? s->loop_cap : s->loop_len;
    fill(0, y, LEAN_W, 3, FAINT);
    fill(0, y, den ? (int)((uint64_t)LEAN_W * num / den) : 0, 3, loop_colour[s->loop_state]);
}

static void knob_value(unsigned slot, unsigned k, char *s)   /* a stepped knob reads its throw's name */
{
    const lean_switch *sw = slot < LEAN_SLOTS ? lean_switch_of(ui.patch.slot[slot].model) : 0;
    if (sw && sw->knob == k)
        put(s, sw->name[(ui.patch.slot[slot].knob[k] * (sw->throws - 1u) + 127u) / 255u]);
    else
        put_tenths(s, (ui.patch.slot[slot].knob[k] * 100u + 127u) / 255u);
}

#define RIG_Y 20
static int icon_left(unsigned n, int *w)               /* an icon's first inked column, and *w columns from it */
{
    unsigned all = 0;
    int a = 0, b = 15;
    for (int j = 0; j < LEAN_ICON_H; j++) all |= lean_icon[n][j];
    while (!(all >> (15 - a) & 1u)) a++;
    while (!(all >> (15 - b) & 1u)) b--;
    *w = b - a + 1;
    return a;
}

static void icon(int x, int y, unsigned n, uint32_t ink, uint32_t bg)
{
    for (int j = 0; j < LEAN_ICON_H; j++) {
        unsigned r = lean_icon[n][j];
        if (!r) continue;
        int a = 0, b = 15;
        while (!(r >> (15 - a) & 1u)) a++;
        while (!(r >> (15 - b) & 1u)) b--;
        fill(x + a, y + j, b - a + 1, 1, bg);                /* solid, so the signal line stops at the device */
        for (int i = a; i <= b; i++)
            if (r >> (15 - i) & 1u) fill(x + i, y + j, 1, 1, ink);
    }
}

/* every slot in signal order (an empty one as a dot) and the looper while it holds a loop */
static void draw_rig(void)
{
    int w[LEAN_SLOTS + 1], left[LEAN_SLOTS + 1] = { 0 }, n = (int)LEAN_SLOTS + (ui.st.loop_state != LEAN_LOOP_EMPTY), total = 0;
    for (int i = 0; i < n; i++) {                        /* inked columns only, so twelve slots fit the width */
        if (i < (int)LEAN_SLOTS && ui.patch.slot[slot_at(i)].model == LEAN_NO_MODEL) w[i] = 5;
        else left[i] = icon_left(slot_at(i), &w[i]);
        total += w[i];
    }
    int gap = (LEAN_W - total) / (n + 1);
    if (gap > 6) gap = 6;
    int x = (LEAN_W - total - gap * (n - 1)) / 2;
    fill(0, RIG_Y + 10, LEAN_W, 1, FAINT);
    for (int i = 0; i < n; x += w[i++] + gap) {
        unsigned s = slot_at((unsigned)i);
        int on = s >= LEAN_SLOTS || ui.patch.slot[s].on;
        uint32_t ink = s >= LEAN_SLOTS ? loop_colour[ui.st.loop_state] : on ? FG : FAINT, bg = BG;
        if (s == ui.row) { bg = on ? MINT : DIM; ink = BG; fill(x - 2, RIG_Y - 2, w[i] + 4, LEAN_ICON_H + 4, bg); }
        if (w[i] == 5) fill(x + 1, RIG_Y + 9, 3, 3, s == ui.row ? BG : DIM);
        else icon(x - left[i], RIG_Y, s, ink, bg);
    }
}

static uint32_t knob_ink(unsigned k)                     /* a knob's name: in its switch's LED colour */
{
    for (unsigned sw = 0; sw < LEAN_SWITCHES; sw++)
        if (ui.patch.assign[sw].slot == ui.focus + 1u && ui.patch.assign[sw].knob == k) return switch_on(sw) ? RED : GREEN;
    return DIM;
}

static void battery(int x, int y)
{
    int bars = ui.st.battery;
    uint32_t ink = bars < 0 ? DIM : bars <= 1 ? RED : FG;
    fill(x, y, 19, 1, ink), fill(x, y + 8, 19, 1, ink), fill(x, y, 1, 9, ink), fill(x + 18, y, 1, 9, ink);
    fill(x + 19, y + 2, 2, 5, ink);
    for (int i = 0; i < bars; i++) fill(x + 2 + 4 * i, y + 2, 3, 5, ink);
    if (ui.st.charging > 0) {                            /* a dark edge keeps the bars readable around the bolt */
        static const int8_t bolt[7][2] = { { 1, 2 }, { 0, 2 }, { -1, 2 }, { -3, 7 }, { 0, 2 }, { -1, 2 }, { -2, 2 } };
        for (int r = 0; r < 7; r++) fill(x + 8 + bolt[r][0], y + 1 + r, bolt[r][1] + 2, 1, BG);
        for (int r = 0; r < 7; r++) fill(x + 9 + bolt[r][0], y + 1 + r, bolt[r][1], 1, AMBER);
    }
}

static void draw_play(void)
{
    char s[28], *e;
    const lean_model *m = model_of(ui.focus);
    patch_label(s);
    int x = text(3, 0, &gp5_font_sans_12, s, MINT), right = 133;           /* the battery from 137 */
    const char *word = ui.st.loading ? "loading" : ui.assigning ? "assign" : 0;
    if (word) text_right(right, 0, &gp5_font_sans_12, word, AMBER), right -= gp5_text_width(&gp5_font_sans_12, word) + 4;
    text_clip(x + 5, 0, &gp5_font_sans_12, ui.patch.name, right - x - 5, FG);
    battery(137, 3);
    loop_strip(15);
    draw_rig();
    fill(0, 45, LEAN_W, 1, FAINT);
    x = text(3, 49, &gp5_font_sans_12, lean_kind_name[ui.focus], DIM) + 6;
    if (x < 44) x = 44;
    if (m) {
        const lean_switch *sw = lean_switch_of(ui.patch.slot[ui.focus].model);
        const char *dev = sw ? lean_model_table[sw->model].name : m->name;   /* a member plays under its device's name */
        text_clip(x, 46, &gp5_font_sans_16, dev, 134 - x, ui.patch.slot[ui.focus].on ? FG : DIM);
        if (m->knobs > 3u) {
            e = put_u(s, ui.page + 1u); e = put(e, "/"); put_u(e, (m->knobs + 2u) / 3u);
            text_right(157, 49, &gp5_font_sans_12, s, DIM);
        } else if (!ui.patch.slot[ui.focus].on) text_right(157, 49, &gp5_font_sans_12, "off", AMBER);
        for (unsigned i = 0; i < 2u; i++) {
            unsigned k = ui.page * 3u + i;
            int cx = 27 + 53 * (int)i;
            if (k >= m->knobs) continue;
            if (gp5_text_width(&gp5_font_sans_12, m->knob_name[k]) <= 50) text_center(cx, 66, &gp5_font_sans_12, m->knob_name[k], knob_ink(k));
            else text_clip(cx - 25, 66, &gp5_font_sans_12, m->knob_name[k], 50, knob_ink(k));
            knob_value(ui.focus, k, s);
            text_center(cx, 79, &gp5_font_sans_20, s, FG);
            fill(cx - 22, 104, 44, 3, FAINT);
            fill(cx - 22, 104, (44 * ui.patch.slot[ui.focus].knob[k] + 127) / 255, 3, MINT);
        }
    } else text(x, 46, &gp5_font_sans_16, "empty", DIM);
    text_center(133, 66, &gp5_font_sans_12, PATCH_LEVEL_NAME, MINT);       /* the patch's own, in its header's colour */
    int db10 = ui.patch.level ? (int)floorf(200.0f * log10f((float)ui.patch.level / 128.0f) + 0.5f) : 0;
    e = put(s, !ui.patch.level ? "off" : db10 < 0 ? "-" : db10 ? "+" : "");
    if (ui.patch.level) put_tenths(e, (unsigned)(db10 < 0 ? -db10 : db10));
    text_center(133, 79, &gp5_font_sans_20, s, MINT);
    fill(111, 104, 44, 3, FAINT);
    fill(111, 104, (44 * ui.patch.level + 127) / 255, 3, MINT);
    footer_budget(&ui.patch, ui.focus, lean_patch_cycles(&ui.patch), 1);
}

static void draw_list_header(const char *title, const char *right)
{
    text(3, 0, &gp5_font_sans_16, title, MINT);
    if (right) text_right(157, 2, &gp5_font_sans_12, right, DIM);
    fill(0, 18, LEAN_W, 1, FAINT);
}

static void knob(int cx, int cy, uint8_t v, uint32_t ink)
{
    float a = (v * 270.0f / 255.0f - 135.0f) * 0.01745329f, dx = sinf(a), dy = -cosf(a);
    for (int j = -9; j <= 9; j++)
        for (int i = -9; i <= 9; i++)
            if (i * i + j * j <= 90) fill(cx + i, cy + j, 1, 1, i * i + j * j > 64 ? ink : 0x1A1A1A);
    for (int r = 2; r <= 8; r++) fill(cx + (int)floorf(r * dx + 0.5f), cy + (int)floorf(r * dy + 0.5f), 1, 1, FG);
}

#define DETAIL_ROW_H 44
#define SECTION_H 20
static void box(int x, int y, int w, int h)
{
    fill(x, y, w, 1, MINT);
    fill(x, y + h - 2, w, 1, MINT);
    fill(x, y, 1, h - 1, MINT);
    fill(x + w - 1, y, 1, h - 1, MINT);
}
static void outline(int y, int h) { box(0, y, LEAN_W, h); }

/* a row under the knobs that names a choice, its list on PARA push */
static void section(int y, const char *label, const char *value, int active)
{
    int x = text(4, y + 3, &gp5_font_sans_12, label, DIM) + 4;
    const gp5_font_t *f = fit(value, 158 - x, &gp5_font_sans_16);
    text_clip(x, f == &gp5_font_sans_16 ? y - 1 : y + 3, f, value, 158 - x, active ? FG : DIM);     /* on the label's baseline */
    if (active) outline(y, SECTION_H);
}

static void draw_detail(void)
{
    char s[16];
    const lean_model *m = model_of(ui.focus);
    if (!m) { draw_play(); return; }
    unsigned n = m->knobs, rows = (n + 2u) / 3u, first = ui.page / 2u * 2u, cab = m->kind == LEAN_CAB;  /* two rows a page */
    char head[16], *e = put(head, lean_kind_name[ui.focus]);
    if (rows > 2u) { e = put_u(put(e, " "), ui.page / 2u + 1u); put_u(put(e, "/"), (rows + 1u) / 2u); }
    const lean_switch *sw = lean_switch_of(ui.patch.slot[ui.focus].model);
    draw_list_header(sw ? lean_model_table[sw->model].name : m->name, ui.assigning ? "assign" : head);
    if (!n && !cab) text_center(80, 50, &gp5_font_sans_12, "no knobs", DIM);
    for (unsigned k = first * 3u; k < n && k < first * 3u + 6u; k++) {
        int y = 20 + (int)(k / 3u - first) * DETAIL_ROW_H, cx = 27 + 53 * (int)(k % 3u), active = k / 3u == ui.page;
        uint8_t v = ui.patch.slot[ui.focus].knob[k];
        knob(cx - 12, y + 14, v, active ? MINT : FAINT);
        knob_value(ui.focus, k, s);
        text(cx + 1, y + 6, &gp5_font_sans_12, s, active ? FG : DIM);
        if (gp5_text_width(&gp5_font_sans_12, m->knob_name[k]) <= 50) text_center(cx, y + 25, &gp5_font_sans_12, m->knob_name[k], knob_ink(k));
        else text_clip(cx - 25, y + 25, &gp5_font_sans_12, m->knob_name[k], 50, knob_ink(k));
    }
    if (cab) section(20 + (int)rows * DETAIL_ROW_H, "Cab", m->name, ui.page == rows);
    if (ui.assigning) box(1 + 53 * (ui.knob_sel % 3u), 20 + (int)(ui.knob_sel / 3u - first) * DETAIL_ROW_H, 52, DETAIL_ROW_H);
    else if (ui.page < rows) outline(20 + (int)(ui.page - first) * DETAIL_ROW_H, DETAIL_ROW_H);
    footer_budget(&ui.patch, ui.focus, lean_patch_cycles(&ui.patch), 1);
}

static void draw_global(void)
{
    char s[28], *e = s;
    int top = ui.page >= 2u ? 20 - DETAIL_ROW_H : 20;                 /* from "Adjusted for" the first knob row scrolls away, so the highlighted row only ever moves down */
    draw_list_header("Global", 0);
    for (unsigned k = 0; k < 6u; k++) {
        const uint8_t *v = global_cell(k);
        int y = top + (int)(k / 3u) * DETAIL_ROW_H;
        if (!v || y < 20) continue;
        e = s;
        int cx = 27 + 53 * (int)(k % 3u), active = k / 3u == ui.page;
        if (k == 4u) put_u(s, 420u + *v);
        else {
            int db2 = (int)*v - (int)LEAN_GAIN_0DB;
            if (db2 < 0) *e++ = '-', db2 = -db2;
            put_tenths(e, (unsigned)db2 * 5u);
        }
        knob(cx - 12, y + 14, (uint8_t)(*v * 255 / global_max[k]), active ? MINT : FAINT);
        text(cx + 1, y + 6, &gp5_font_sans_12, s, active ? FG : DIM);
        text_center(cx, y + 25, &gp5_font_sans_12, global_name[k], DIM);
    }
    if (ui.page < 2u) outline(20 + ui.page * DETAIL_ROW_H, DETAIL_ROW_H);
    section(top + 2 * DETAIL_ROW_H, "Adjusted for", ui.global.cab_for ? lean_playback_table[ui.global.cab_for - 1u].name : "None", ui.page == 2u);
    if (ui.calibrating && ui.cal_lo <= ui.cal_hi) put(put_u(put(put_u(s, ui.cal_lo), "-"), ui.cal_hi), ", push");
    else put(s, ui.calibrating ? "rock it, push" : jack_name[ui.global.jack]);
    section(top + 2 * DETAIL_ROW_H + SECTION_H, "Exp jack", s, ui.page == 3u);
    section(top + 2 * DETAIL_ROW_H + 2 * SECTION_H, "Reverse", ui.global.reverse ? "On" : "Off", ui.page == 4u);
    if (top < 20) return;
    int peak = ui.st.in_peak > 0.0f ? (int)(50.0f + 20.0f * log10f(ui.st.in_peak)) : 0;
    fill(2, DETAIL_ROW_H + 14, 50, 3, FAINT);                    /* the guitar into the rig, -50..0 dBFS */
    if (peak > 0) fill(2, DETAIL_ROW_H + 14, peak > 50 ? 50 : peak, 3, peak >= 50 ? RED : MINT);
}

#define ROWS 5
#define ROW_H 18
static void icon_small(int x, int y, unsigned n, uint32_t ink)   /* half size: a pixel where two of four were */
{
    for (int j = 0; j < LEAN_ICON_H / 2; j++)
        for (int i = 0; i < LEAN_ICON_W / 2; i++) {
            unsigned a = lean_icon[n][2 * j] >> (14 - 2 * i) & 3u, b = lean_icon[n][2 * j + 1] >> (14 - 2 * i) & 3u;
            if ((a & 1u) + (a >> 1) + (b & 1u) + (b >> 1) >= 2u) fill(x + i, y + j, 1, 1, ink);
        }
}

static void draw_presets(void)
{
    int top = ui.preset < 2u ? 0 : ui.preset - 2;
    if (top > (int)ui.nrigs - ROWS) top = (int)ui.nrigs - ROWS;
    if (top < 0) top = 0;
    draw_list_header("Rigs", 0);
    for (int r = 0; r < ROWS && top + r < (int)ui.nrigs; r++) {
        uint8_t item = ui.rigs[top + r];
        int y = 20 + r * ROW_H, x = LEAN_W - 3;
        if (item >= RIG_MINE_HEAD) { text(4, y + 1, &gp5_font_sans_12, item == RIG_MINE_HEAD ? "My rigs" : "Factory", MINT); continue; }
        lean_patch p;
        char s[28];
        rig_of(item, &p);
        if (top + r == ui.preset) fill(0, y, LEAN_W, ROW_H, SEL);
        for (int i = LEAN_SLOTS - 1; i >= 0; i--)
            if (p.slot[p.order[i]].model != LEAN_NO_MODEL) icon_small(x -= 9, y + 4, p.order[i], FG);
        if (item & RIG_FACTORY) put(s, p.name);
        else put(put(put_u(put(s, item < 9u ? "P0" : "P"), item + 1u), " "), p.name);
        text_clip(4, y + 1, &gp5_font_sans_12, s, x - 8, FG);
    }
}

static void draw_pick(void)
{
    char s[28];
    unsigned n = pick_count();
    int top = ui.pick < 2u ? 0 : ui.pick - 2, fits;
    if (top > (int)n - ROWS) top = (int)n - ROWS;
    if (top < 0) top = 0;
    if (!ui.pick_for) put(put(s, lean_kind_name[ui.row]), ": device");
    draw_list_header(ui.pick_for == PICK_JACK ? "Exp jack" : ui.pick_for ? "Adjusted for" : s, 0);
    uint32_t without = lean_budget_try(&ui.patch, ui.row, LEAN_NO_MODEL, &fits);
    for (int r = 0; r < ROWS && (unsigned)(top + r) < n; r++) {
        unsigned row = (unsigned)(top + r), m = pick_model(row);
        int y = 20 + r * ROW_H;
        if (row == ui.pick) fill(0, y, LEAN_W, ROW_H, SEL);
        if (ui.pick_for == PICK_JACK) {
            if (row == ui.global.jack) fill(3, y + 6, 5, 5, MINT);
            text_clip(12, y + 1, &gp5_font_sans_12, jack_name[row], 144, FG);
            continue;
        }
        if (ui.pick_for) {
            if (row == ui.global.cab_for) fill(3, y + 6, 5, 5, MINT);
            text_clip(12, y + 1, &gp5_font_sans_12, row ? lean_playback_table[row - 1u].name : "None", 144, FG);
            continue;
        }
        uint32_t c = lean_budget_try(&ui.patch, ui.row, m, &fits);
        const lean_switch *here = lean_switch_of(ui.patch.slot[ui.row].model);
        if (m == ui.patch.slot[ui.row].model || (m != LEAN_NO_MODEL && here && here->model == m))
            fill(3, y + 6, 5, 5, MINT);
        if (row == 1u && recommended_row()) put(put(s, "Rec: "), lean_model_table[m].name);
        text_clip(12, y + 1, &gp5_font_sans_12, m == LEAN_NO_MODEL ? "Empty" : row == 1u && recommended_row() ? s : lean_model_table[m].name,
                  row == 1u && recommended_row() ? 116 : 100, fits ? FG : DIM);
        if (m == LEAN_NO_MODEL) continue;
        put(put_u(put(s, "+"), lean_cycles_pct(c > without ? c - without : 0u)), "%");   /* what it adds to the bar */
        text_right(156, y + 1, &gp5_font_sans_12, s, fits ? DIM : RED);
    }
    fill(0, 110, LEAN_W, 1, FAINT);
    if (!ui.pick_for) {
        lean_patch t = ui.patch;
        unsigned m = pick_model(ui.pick);
        lean_budget_try(&t, ui.row, m, &fits);
        if (m == LEAN_NO_MODEL) t.slot[ui.row].model = LEAN_NO_MODEL;
        else lean_slot_set(&t.slot[ui.row], m);
        footer_budget(&t, ui.row, lean_patch_cycles(&ui.patch), fits);
    }
}

static void seconds(char *s, uint32_t blocks)
{
    unsigned tenths = (unsigned)(lean_looper_seconds(blocks) * 10.0f + 0.5f);
    put(put_tenths(s, tenths), " s");
}

static void draw_looper(void)
{
    static const uint32_t colour[] = { FG, RED, GREEN, AMBER, DIM };
    const lean_engine_status *st = &ui.st;
    char s[28], t[12], *e;
    text(3, 0, &gp5_font_sans_16, "Looper", MINT);
    patch_label(s);
    text_right(157, 2, &gp5_font_sans_12, s, DIM);
    fill(0, 18, LEAN_W, 1, FAINT);
    int empty = st->loop_state == LEAN_LOOP_EMPTY, stopped = st->loop_state == LEAN_LOOP_STOPPED;
    text_center(80, 22, &gp5_font_sans_32, loop_word[st->loop_state], colour[st->loop_state]);
    int rec = st->loop_state == LEAN_LOOP_RECORDING;
    uint32_t num = rec ? st->loop_rec : st->loop_pos, den = rec ? st->loop_cap : st->loop_len;
    fill(6, 62, 148, 8, FAINT);
    if (den) fill(6, 62, (int)((uint64_t)148 * num / den), 8, colour[st->loop_state]);
    seconds(s, rec || empty ? st->loop_rec : stopped ? st->loop_len : st->loop_pos);
    seconds(t, rec || empty ? st->loop_cap : st->loop_len);
    if (stopped) put(s + strlen(s), " loop");
    else put(put(s + strlen(s), " / "), t);
    text_center(80, 72, &gp5_font_sans_16, s, FG);
    e = put(s, "Rec ");
    e = put_u(e, ui.rec_level);
    text(3, 92, &gp5_font_sans_12, s, DIM);
    e = put(s, "Play ");
    put_u(e, ui.play_level);
    text_right(157, 92, &gp5_font_sans_12, s, DIM);
    fill(0, 109, LEAN_W, 1, FAINT);
    text_center(80, 111, &gp5_font_sans_12, empty ? "A: record   hold A+B: exit" : rec ? "A: play   hold A: stop"
                : stopped ? "A: play   hold B: clear" : !st->loop_can_undo ? "hold A: stop  hold B: clear" : st->loop_undone ? "B: redo   hold A: stop"
                : "B: undo   hold A: stop", st->loop_undone && !empty && !rec && !stopped ? AMBER : DIM);
}

static void draw_tuner(void)
{
    char s[28], *e;
    float cents = 0.0f;
    int note = lean_tuner_note(ui.st.tuner_hz, 420.0f + (float)ui.global.a4, &cents);
    text(3, 0, &gp5_font_sans_16, "Tuner", MINT);
    text_right(157, 2, &gp5_font_sans_12, ui.tuner_mute ? "bypass" : "mute", ui.tuner_mute ? AMBER : DIM);
    fill(0, 18, LEAN_W, 1, FAINT);
    if (!note) {
        text_center(80, 28, &gp5_font_sans_40, "--", DIM);
    } else {
        int c = cents < 0.0f ? (int)(cents - 0.5f) : (int)(cents + 0.5f), ac = c < 0 ? -c : c;
        uint32_t col = ac <= 2 ? GREEN : ac <= 15 ? AMBER : RED;
        int w = gp5_text_width(&gp5_font_sans_40, note_name[note % 12]);
        text(80 - w / 2 - 6, 24, &gp5_font_sans_40, note_name[note % 12], col);
        put_u(s, (unsigned)(note / 12 - 1));
        text(80 + w / 2 - 4, 46, &gp5_font_sans_16, s, DIM);
        fill(80 + c * 70 / 50 - 2, 72, 5, 16, col);
        e = s;
        if (c > 0) *e++ = '+';
        if (c < 0) { *e++ = '-'; }
        e = put_u(e, (unsigned)ac);
        put(e, " cents");
        text_center(80, 92, &gp5_font_sans_12, s, FG);
    }
    fill(10, 79, 141, 2, FAINT);
    for (int i = -2; i <= 2; i++) fill(80 + i * 35, i ? 75 : 72, i ? 1 : 2, i ? 10 : 16, i ? DIM : FG);
    if (note) {
        unsigned hz10 = (unsigned)(ui.st.tuner_hz * 10.0f + 0.5f);
        put(put_tenths(s, hz10), " Hz");
        text_center(80, 111, &gp5_font_sans_12, s, DIM);
    } else {
        put(put_u(put(s, "A="), 420u + ui.global.a4), "   any switch: exit");
        text_center(80, 111, &gp5_font_sans_12, s, DIM);
    }
}

static void draw_metro(void)
{
    static const char *const name[3] = { "Tempo", "Beats", "Level" };
    char s[16];
    unsigned v[3] = { (ui.patch.bpm10 + 5u) / 10u, ui.global.metro_beats, ui.global.metro_level }, lo[3] = { 40, 1, 0 }, hi[3] = { 240, 8, 100 };
    draw_list_header("Metronome", 0);
    text_right(157, 2, &gp5_font_sans_12, ui.metro_on ? "on" : "off", ui.metro_on ? MINT : DIM);
    for (unsigned k = 0; k < 3u; k++) {
        int cx = 27 + 53 * (int)k;
        unsigned x = v[k] < lo[k] ? lo[k] : v[k] > hi[k] ? hi[k] : v[k];
        knob(cx - 12, 34, (uint8_t)((x - lo[k]) * 255u / (hi[k] - lo[k])), MINT);
        put_u(s, v[k]);
        text(cx + 1, 26, &gp5_font_sans_12, s, FG);
        text_center(cx, 45, &gp5_font_sans_12, name[k], DIM);
    }
    put(put_u(s, v[0]), " BPM");
    text_center(80, 68, &gp5_font_sans_32, s, ui.metro_on ? MINT : FG);
    fill(0, 109, LEAN_W, 1, FAINT);
    text_center(80, 111, &gp5_font_sans_12, ui.metro_on ? "PARA: stop   DRUM: tap" : "PARA: start   DRUM: tap", DIM);
}

/* A popup dims everything under it to a sixteenth, so the screen behind stays a shape and never reads as text. */
static void popup(int y, int h, uint32_t edge)
{
    for (unsigned i = 0; i < LEAN_W * LEAN_H; i++) {
        uint16_t p = fb[i];
#ifdef UI_PANEL                                          /* the panel's pixels are byte-swapped 5-6-5 */
        p = (uint16_t)((p >> 8) | (p << 8));
        p = (uint16_t)((p >> 4) & 0x0861u);
        fb[i] = (uint16_t)((p >> 8) | (p << 8));
#else
        fb[i] = (uint16_t)((p >> 4) & 0x0861u);
#endif
    }
    fill(0, y, LEAN_W, h, edge);
    fill(2, y + 2, LEAN_W - 4, h - 4, 0x101010);
}

static void draw_message(void)
{
    popup(32, 66, ui.msg_bad ? RED : MINT);
    text_center(80, 38, fit(ui.msg[0], 150, &gp5_font_sans_16), ui.msg[0], ui.msg_bad ? RED : FG);
    text_center(80, 58, fit(ui.msg[1], 150, &gp5_font_sans_12), ui.msg[1], FG);
    text_center(80, 75, fit(ui.msg[2], 150, &gp5_font_sans_12), ui.msg[2], DIM);
}

int lean_ui_render(uint16_t *frame)
{
    if (!ui.dirty) return 0;
    ui.dirty = 0;
    fb = frame;
    fill(0, 0, LEAN_W, LEAN_H, BG);
    switch (ui.screen) {
    case S_PLAY: draw_play(); break;
    case S_DETAIL: draw_detail(); break;
    case S_PICK: draw_pick(); break;
    case S_LOOPER: draw_looper(); break;
    case S_TUNER: draw_tuner(); break;
    case S_GLOBAL: draw_global(); break;
    case S_PRESETS: draw_presets(); break;
    case S_METRO: draw_metro(); break;
    }
    if (ui.hint) {
        popup(48, 32, AMBER);
        text_center(80, 56, &gp5_font_sans_12, ui.screen == S_LOOPER ? "hold: leave looper" : "hold: looper", AMBER);
    }
    if (ui.msg_until) draw_message();
    return 1;
}
