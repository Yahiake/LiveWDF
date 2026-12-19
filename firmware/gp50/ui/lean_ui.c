#include "lean_ui.h"
#include "lean_engine.h"
#include "pedal_map.h"
#ifndef PEDAL_HINTS
#define PEDAL_HINTS "hints/gp50.h"                       /* the simulator shows another pedal's (GP5_SIM_PEDAL) */
#endif
#include PEDAL_HINTS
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
#include "lean_layout.h"
#include <math.h>
#include <string.h>

enum { S_PLAY, S_DETAIL, S_PICK, S_LOOPER, S_TUNER, S_GLOBAL, S_PRESETS, S_METRO };
enum { BG = 0x000000, FG = 0xFFFFFF, DIM = 0x8C8C8C, FAINT = 0x3A3A3A, MINT = 0x3FE0B0, RED = 0xFF4A4A,
       AMBER = 0xFFB020, GREEN = 0x45E05A, SEL = 0x1C3A4A };
#define MESSAGE_MS 1800u
#define PATCH_LEVEL_NAME "Patch Lvl"                     /* the patch view's right knob: the patch's level byte */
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
    lean_engine_status st;
    uint32_t now, taps[8], ntaps, msg_until;
    uint8_t screen, back, patch_no, focus, page, row, tuner_mute, rec_level, play_level, dirty;
    uint16_t pick;
    uint8_t msg_bad, hint, preset, nrigs, rigs[RIGS_MAX], pick_for, exp_value, calibrating, assigning, knob_sel, jack_down;
    uint8_t metro_on;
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

void lean_ui_footswitch(unsigned action, unsigned sw, unsigned press, uint32_t ms)
{
    static const uint8_t to_looper[][2] = {
        [PEDAL_ON_PRESS] = { LEAN_LOOP_A_PRESS, LEAN_LOOP_B_PRESS }, [PEDAL_ON_SHORT] = { LEAN_LOOP_COMMIT, LEAN_LOOP_COMMIT },
        [PEDAL_ON_LONG] = { LEAN_LOOP_A_HOLD, LEAN_LOOP_B_HOLD }, [PEDAL_ON_RELEASE] = { LEAN_LOOP_A_RELEASE, 0 },
        [PEDAL_ON_CANCEL] = { LEAN_LOOP_CANCEL, LEAN_LOOP_CANCEL },
    };
    ui.now = ms;
    if (action == PEDAL_TUNER) enter(S_TUNER);
    else if (action == PEDAL_LOOPER && press == PEDAL_ON_HINT) { ui.hint = 1; ui.msg_until = 0; ui.dirty = 1; }
    else if (action == PEDAL_LOOPER && press == PEDAL_ON_HINT_END) { if (ui.hint) ui.hint = 0, ui.dirty = 1; }
    else if (action == PEDAL_LOOPER) { ui.hint = 0; enter(ui.screen == S_LOOPER ? S_PLAY : S_LOOPER); }
    else if (action == PEDAL_LOOP) { if (press < sizeof to_looper / sizeof *to_looper && to_looper[press][sw]) lean_engine_looper(to_looper[press][sw]); }
    /* A and B are mappable only while the jack holds one or two switches; otherwise they change patches */
    else if (jack_switch() || ui.assigning) switch_press(sw);
    else step_patch(sw ? 1 : -1);
}

unsigned lean_ui_context(void)
{
    return ui.screen == S_LOOPER ? PEDAL_CTX_LOOPER : ui.screen == S_TUNER ? PEDAL_CTX_TUNER : PEDAL_CTX_STD;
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
    if (ui.msg_until && (int32_t)(ms - ui.msg_until) >= 0) { ui.msg_until = 0; ui.dirty = 1; }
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
    if (lean_turn_switch(&ui.patch.slot[slot], k, detents)) {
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

void lean_ui_para_move(int detents)
{
    if (ui.screen != S_PLAY) return;
    uint8_t *o = ui.patch.order;
    for (int step = detents > 0 ? 1 : -1; detents; detents -= step) {
        int p = (int)pos_of(ui.row), q = p + step;
        if (q < 0 || q >= (int)LEAN_SLOTS) break;
        o[p] = o[q], o[q] = ui.row;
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
    case S_PICK: ui.pick = (uint16_t)wrap(ui.pick + detents, (int)pick_count()); break;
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
    lean_slot *cab = &ui.patch.slot[LEAN_CAB];
    if (ui.row != LEAN_CAB && cab->model == was && (rec = recommended_cab(&ui.patch)) != LEAN_NO_MODEL && rec != was &&
        (lean_budget_try(&ui.patch, LEAN_CAB, rec, &fits), fits)) {   /* a cab not chosen over the amp's follows it */
        if (cab->model == LEAN_NO_MODEL) lean_slot_set(cab, rec);
        else cab->model = (lean_model_id)rec;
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
            for (unsigned r = 1; r < pick_count(); r++) if (pick_model(r) == m) ui.pick = (uint16_t)r;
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

void lean_ui_global(int hold, uint32_t ms)
{
    ui.now = ms;
    if (hold) { open_rigs(); return; }
    ui.page = 0;
    enter(ui.screen == S_GLOBAL ? S_PLAY : S_GLOBAL);
}

static int assign_here(void)
{
    return (ui.screen == S_PLAY || ui.screen == S_DETAIL) && model_of(ui.focus) && (ui.screen == S_PLAY || model_of(ui.focus)->knobs);
}

void lean_ui_drum(unsigned action, uint32_t ms)
{
    ui.now = ms;
    if (action == PEDAL_TAP) {
        if (!assign_here()) tap_tempo();                 /* a tap counts when it lands, not when it lets go */
        return;
    }
    if (action == PEDAL_METRONOME) { ui.ntaps = 0; if (ui.screen != S_METRO) enter(S_METRO); return; }
    if (!assign_here()) return;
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
        message(1, sw == 2u ? "the jack is no switch" : PEDAL_HINT_STD_SWITCHES, "Global: Exp jack", 0);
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

/* the largest font, from largest down, in which each of the n strings (null ones skipped) fits w pixels */
static const gp5_font_t *fit_all(const char *const *s, unsigned n, int w, const gp5_font_t *largest)
{
    for (unsigned i = 0; i < n; i++)
        if (s[i]) largest = fit(s[i], w, largest);
    return largest;
}

/* s clipped with ".." to w pixels */
static void text_clip(int x, int y, const gp5_font_t *f, const char *s, int w, uint32_t rgb)
{
    char t[32];
    strncpy(t, s, sizeof t - 1u);
    t[sizeof t - 1u] = 0;
    size_t n = strlen(t);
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
    const int X = MARGIN - 1 + gp5_text_width(F_SMALL, "Load") + 4, W = RIGHT + 1 - gp5_text_width(F_SMALL, "100%") - 4 - X,
              H = F_SMALL->base / 2, Y = FOOT_Y + F_SMALL->base - 1 - H;
    char s[16];
    uint32_t cycles = lean_patch_cycles(p), before, share = lean_slot_bar(p, slot, &before);
    int want = bar_px(W, cycles), now = bar_px(W, base);
    put(put_u(s, lean_cycles_pct(cycles)), "%");
    text(MARGIN - 1, FOOT_Y, F_SMALL, "Load", DIM);
    fill(X, Y, W, H, FAINT);
    fill(X, Y, want, H, !fits ? RED : cycles > base ? AMBER : MINT);
    if (cycles > base) fill(X, Y, now, H, MINT);
    if (share) fill(X + bar_px(W, before), Y - 1, (bar_px(W, before + share) - bar_px(W, before)) | 1, H + 2, FG);
    text_right(RIGHT + 1, FOOT_Y, F_SMALL, s, fits ? FG : RED);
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
    if (sw && lean_switch_knob_of(sw, ui.patch.slot[slot].model) == k) {
        unsigned t = lean_throw_of(ui.patch.slot[slot].model);
        if (t >= sw->throws) t = (ui.patch.slot[slot].knob[k] * (sw->throws - 1u) + 127u) / 255u;
        put(s, sw->name[t]);
    } else
        put_tenths(s, (ui.patch.slot[slot].knob[k] * 100u + 127u) / 255u);
}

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

static void icon(int x, int y, unsigned n, int k, uint32_t ink, uint32_t bg)   /* k times the size */
{
    for (int j = 0; j < LEAN_ICON_H; j++) {
        unsigned r = lean_icon[n][j];
        if (!r) continue;
        int a = 0, b = 15;
        while (!(r >> (15 - a) & 1u)) a++;
        while (!(r >> (15 - b) & 1u)) b--;
        fill(x + k * a, y + k * j, k * (b - a + 1), k, bg);  /* solid, so the signal line stops at the device */
        for (int i = a; i <= b; i++)
            if (r >> (15 - i) & 1u) fill(x + k * i, y + k * j, k, k, ink);
    }
}

/* every slot in signal order (an empty one as a dot) and the looper while it holds a loop, k times the icons' size
 * for the largest k that fits the width; returns k */
static int draw_rig(void)
{
    int w[LEAN_SLOTS + 1], left[LEAN_SLOTS + 1] = { 0 }, n = (int)LEAN_SLOTS + (ui.st.loop_state != LEAN_LOOP_EMPTY), total = 0;
    for (int i = 0; i < n; i++) {                        /* inked columns only, so twelve slots fit the width */
        if (i < (int)LEAN_SLOTS && ui.patch.slot[slot_at(i)].model == LEAN_NO_MODEL) w[i] = 5;
        else left[i] = icon_left(slot_at(i), &w[i]);
        total += w[i];
    }
    int k = ICON_SCALE;
    while (k > 1 && k * total + 4 * (n + 1) > LEAN_W) k--;
    int gap = (LEAN_W - k * total) / (n + 1), y = RIG_Y;
    if (gap > 6 * k) gap = 6 * k;
    int x = (LEAN_W - k * total - gap * (n - 1)) / 2;
    fill(0, y + k * LEAN_ICON_H / 2, LEAN_W, 1, FAINT);
    for (int i = 0; i < n; x += k * w[i++] + gap) {
        unsigned s = slot_at((unsigned)i);
        int on = s >= LEAN_SLOTS || ui.patch.slot[s].on;
        uint32_t ink = s >= LEAN_SLOTS ? loop_colour[ui.st.loop_state] : on ? FG : FAINT, bg = BG;
        if (s == ui.row) { bg = on ? MINT : DIM; ink = BG; fill(x - 2, y - 2, k * w[i] + 4, k * LEAN_ICON_H + 4, bg); }
        if (w[i] == 5) fill(x + k, y + 9 * k, 3 * k, 3 * k, s == ui.row ? BG : DIM);
        else icon(x - k * left[i], y, s, k, ink, bg);
    }
    return k;
}

static uint32_t knob_ink(unsigned k)                     /* a knob's name: in its switch's LED colour */
{
    for (unsigned sw = 0; sw < LEAN_SWITCHES; sw++)
        if (ui.patch.assign[sw].slot == ui.focus + 1u && ui.patch.assign[sw].knob == k) return switch_on(sw) ? RED : GREEN;
    return DIM;
}

enum { BATTERY_W = 21, BATTERY_H = 9 };
static void battery(int x, int y, int k)                /* k times the size */
{
    int bars = ui.st.battery;
    uint32_t ink = bars < 0 ? DIM : bars <= 1 ? RED : FG;
    fill(x, y, 19 * k, k, ink), fill(x, y + 8 * k, 19 * k, k, ink), fill(x, y, k, 9 * k, ink), fill(x + 18 * k, y, k, 9 * k, ink);
    fill(x + 19 * k, y + 2 * k, 2 * k, 5 * k, ink);
    for (int i = 0; i < bars; i++) fill(x + (2 + 4 * i) * k, y + 2 * k, 3 * k, 5 * k, ink);
    if (ui.st.charging > 0) {                            /* a dark edge keeps the bars readable around the bolt */
        static const int8_t bolt[7][2] = { { 1, 2 }, { 0, 2 }, { -1, 2 }, { -3, 7 }, { 0, 2 }, { -1, 2 }, { -2, 2 } };
        for (int r = 0; r < 7; r++) fill(x + (8 + bolt[r][0]) * k, y + (1 + r) * k, (bolt[r][1] + 2) * k, k, BG);
        for (int r = 0; r < 7; r++) fill(x + (9 + bolt[r][0]) * k, y + (1 + r) * k, bolt[r][1] * k, k, AMBER);
    }
}

/* a knob's name centred under it, clipped if even the page's name font is too wide */
static void knob_name(int cx, int y, const char *name, uint32_t ink, const gp5_font_t *f)
{
    if (gp5_text_width(f, name) <= NAME_W) text_center(cx, y, f, name, ink);
    else text_clip(cx - NAME_W / 2, y, f, name, NAME_W, ink);
}

static void hint(const char *s, uint32_t ink)          /* the bottom line, a size smaller where it is too wide */
{
    const gp5_font_t *f = fit(s, LEAN_W - 2 * MARGIN, F_SMALL);
    text_center(LEAN_W / 2, HINT_Y + F_SMALL->base - f->base, f, s, ink);
}

static void play_value(int cx, int y, const char *s, uint8_t v, uint32_t ink)   /* a knob's value over its bar */
{
    const int w = COL_W * 5 / 6, bar = y + F_VALUE->base + 5;
    text_center(cx, y, F_VALUE, s, ink);
    fill(cx - w / 2, bar, w, BAR_H, FAINT);
    fill(cx - w / 2, bar, (w * v + 127) / 255, BAR_H, MINT);
}

static void draw_play(void)
{
    char s[28], *e;
    const lean_model *m = model_of(ui.focus);
    const int bx = RIGHT + 1 - BATTERY_W * ICON_SCALE;
    patch_label(s);
    int x = text(MARGIN, 0, F_MAIN, s, MINT), right = bx - 4;
    const char *word = ui.st.loading ? "loading" : ui.assigning ? "assign" : 0;
    if (word) text_right(right, 0, F_MAIN, word, AMBER), right -= gp5_text_width(F_MAIN, word) + 4;
    text_clip(x + 5, 0, F_MAIN, ui.patch.name, right - x - 5, FG);
    battery(bx, F_MAIN->base - BATTERY_H * ICON_SCALE, ICON_SCALE);
    loop_strip(F_MAIN->h - 1);
    int k = draw_rig(), gap = (LEAN_H - PLAY_H(F_MAIN, F_TITLE, F_SMALL, F_VALUE, k)) / 3;   /* the room left, shared */
    int rule = RIG_Y + k * LEAN_ICON_H + 5 + gap / 2, device = rule + 1 + gap - gap / 2, base = device + F_TITLE->base;
    int label = base - F_SMALL->base - 1;
    int names = base + 4 + gap, values = names + F_SMALL->base + 1;
    const char *name[3] = { 0, 0, PATCH_LEVEL_NAME };
    fill(0, rule, LEAN_W, 1, FAINT);
    x = text(MARGIN, label, F_SMALL, lean_kind_name[ui.focus], DIM) + 6;
    if (x < DEVICE_X) x = DEVICE_X;
    if (m) {
        const lean_switch *sw = lean_switch_of(ui.patch.slot[ui.focus].model);
        const char *dev = sw ? lean_model_table[sw->model].name : m->name;   /* a member plays under its device's name */
        text_clip(x, device, F_TITLE, dev, RIGHT - gp5_text_width(F_SMALL, "9/9") - 4 - x, ui.patch.slot[ui.focus].on ? FG : DIM);
        if (m->knobs > 3u) {
            e = put_u(s, ui.page + 1u); e = put(e, "/"); put_u(e, (m->knobs + 2u) / 3u);
            text_right(RIGHT, label, F_SMALL, s, DIM);
        } else if (!ui.patch.slot[ui.focus].on) text_right(RIGHT, label, F_SMALL, "off", AMBER);
        for (unsigned i = 0; i < 2u; i++)
            if (ui.page * 3u + i < m->knobs) name[i] = m->knob_name[ui.page * 3u + i];
    }
    const gp5_font_t *f = fit_all(name, 3u, NAME_W, F_SMALL);
    if (m)
        for (unsigned i = 0; i < 2u; i++) {
            unsigned k = ui.page * 3u + i;
            if (k >= m->knobs) continue;
            knob_name(COL(i), names + F_SMALL->base - f->base, name[i], knob_ink(k), f);
            knob_value(ui.focus, k, s);
            play_value(COL(i), values, s, ui.patch.slot[ui.focus].knob[k], FG);
        }
    else text(x, device, F_TITLE, "empty", DIM);
    text_center(COL(2), names + F_SMALL->base - f->base, f, PATCH_LEVEL_NAME, MINT);   /* the patch's own, in its header's colour */
    int db10 = ui.patch.level ? (int)floorf(200.0f * log10f((float)ui.patch.level / 128.0f) + 0.5f) : 0;
    e = put(s, !ui.patch.level ? "off" : db10 < 0 ? "-" : db10 ? "+" : "");
    if (ui.patch.level) put_tenths(e, (unsigned)(db10 < 0 ? -db10 : db10));
    play_value(COL(2), values, s, ui.patch.level, MINT);
    footer_budget(&ui.patch, ui.focus, lean_patch_cycles(&ui.patch), 1);
}

static void draw_list_header(const char *title, const char *right)
{
    text_clip(MARGIN, 0, F_TITLE, title, RIGHT - MARGIN - (right ? gp5_text_width(F_SMALL, right) + 6 : 0), MINT);
    if (right) text_right(RIGHT, TITLE_RIGHT_Y, F_SMALL, right, DIM);
    fill(0, TITLE_RULE, LEAN_W, 1, FAINT);
}

static void knob(int cx, int cy, int r, uint8_t v, uint32_t ink)
{
    float a = (v * 270.0f / 255.0f - 135.0f) * 0.01745329f, dx = sinf(a), dy = -cosf(a);
    int ring = r - r / 9;
    for (int j = -r; j <= r; j++)
        for (int i = -r; i <= r; i++)
            if (i * i + j * j <= r * r + 9) fill(cx + i, cy + j, 1, 1, i * i + j * j > ring * ring ? ink : 0x1A1A1A);
    for (int d = 2; d < r; d++) fill(cx + (int)floorf(d * dx + 0.5f), cy + (int)floorf(d * dy + 0.5f), 1, 1, FG);
}

/* a knob's radius, its row's height, its value under it (tall) or right of it, its value's and its name's fonts */
struct cell { int r, h, tall; const gp5_font_t *value, *name; };
static int cell_h(const struct cell *c) { return 2 * c->r + c->name->h + 10; }

/* A page's cells. Rows that use at most half the rows that fit grow tall and fill h: the knob as large as the column
 * and the height allow, its value and name under it. Else the larger knobs (as large as fits left of the column's
 * centre) where their rows fit h and every value and name of the page fits its column at that size, else the usual.
 * One value and one name font for the page, the largest its every value and name fits. */
static struct cell cell_for(int rows, int h, const char *const *values, const char *const *names, unsigned n)
{
    struct cell big = { (COL_W / 2 - 3 - MARGIN) / 2, 0, 0, F_BIG_KNOB, F_TITLE }, c = { KNOB_R, 0, 0, F_MAIN, F_SMALL };
    if (KNOB_SIZES > 1 && 2 * rows <= h / cell_h(&c)) {
        c = (struct cell){ 0, h / rows, 1, fit_all(values, n, NAME_W, F_VALUE), fit_all(names, n, NAME_W, F_TITLE) };
        c.r = (c.h - c.value->h - c.name->h - 16) / 2;
        if (c.r > COL_W / 2 - MARGIN) c.r = COL_W / 2 - MARGIN;
        return c;
    }
    if (KNOB_SIZES > 1 && rows * cell_h(&big) <= h && fit_all(values, n, COL_W / 2 - 1 - MARGIN, F_BIG_KNOB) == F_BIG_KNOB
        && fit_all(names, n, NAME_W, F_TITLE) == F_TITLE)   /* the right column's value ends a margin from the edge */
        c = big;
    c.name = fit_all(names, n, NAME_W, c.name);
    c.h = cell_h(&c);
    return c;
}

/* a knob with its value right of it and its name under it, in a row of three that starts at y */
static void knob_cell(int cx, int y, uint8_t v, const char *value, const char *name, uint32_t name_ink, int active,
                      const struct cell *c)
{
    if (c->tall) {
        int cy = y + (c->h - c->value->h - c->name->h - 4) / 2;
        knob(cx, cy, c->r, v, active ? MINT : FAINT);
        text_center(cx, cy + c->r + 2, c->value, value, active ? FG : DIM);
        knob_name(cx, cy + c->r + 2 + c->value->h, name, name_ink, c->name);
        return;
    }
    int cy = y + c->r + 5;
    const gp5_font_t *f = fit(value, COL_W - 2 * c->r - 4 - MARGIN, c->value);
    knob(cx - c->r - 3, cy, c->r, v, active ? MINT : FAINT);
    text(cx + 1, cy - f->base / 2 - 2, f, value, active ? FG : DIM);
    knob_name(cx, cy + c->r + 2, name, name_ink, c->name);
}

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
    int x = text(MARGIN + 1, y + 3, F_SMALL, label, DIM) + 4;
    const gp5_font_t *f = fit(value, RIGHT + 1 - x, F_TITLE);
    text_clip(x, y + 3 + F_SMALL->base - f->base, f, value, RIGHT + 1 - x, active ? FG : DIM);     /* on the label's baseline */
    if (active) outline(y, SECTION_H);
}

static void draw_detail(void)
{
    const lean_model *m = model_of(ui.focus);
    if (!m) { draw_play(); return; }
    unsigned n = m->knobs, rows = (n + 2u) / 3u, cab = m->kind == LEAN_CAB;
    char v[LEAN_KNOBS + 1u][16];
    const char *value[LEAN_KNOBS + 1u];
    for (unsigned k = 0; k <= n; k++) value[k] = k < n ? (knob_value(ui.focus, k, v[k]), v[k]) : "10.0";   /* and the widest a value gets */
    struct cell c = cell_for(rows < KNOB_ROWS ? (int)rows : KNOB_ROWS, FOOT_Y - TOP - (cab ? SECTION_H : 0), value, m->knob_name, n + 1u);
    int h = c.h;
    unsigned per = c.tall ? rows + cab : (unsigned)((FOOT_Y - TOP) / h), first = ui.page / per * per, pages = (rows + cab + per - 1u) / per;
    char head[16], *e = put(head, lean_kind_name[ui.focus]);
    if (pages > 1u) { e = put_u(put(e, " "), ui.page / per + 1u); put_u(put(e, "/"), pages); }
    const lean_switch *sw = lean_switch_of(ui.patch.slot[ui.focus].model);
    draw_list_header(sw ? lean_model_table[sw->model].name : m->name, ui.assigning ? "assign" : head);
    if (!n && !cab) text_center(LEAN_W / 2, LEAN_H / 2 - 14, F_SMALL, "no knobs", DIM);
    for (unsigned k = first * 3u; k < n && k < (first + per) * 3u; k++)
        knob_cell(COL(k % 3u), TOP + (int)(k / 3u - first) * h, ui.patch.slot[ui.focus].knob[k], value[k], m->knob_name[k],
                  knob_ink(k), k / 3u == ui.page, &c);
    int below = TOP + (int)(rows - first) * h;                   /* the cab's own row, on the next page if it is full */
    if (cab && below + SECTION_H <= FOOT_Y) section(below, "Cab", m->name, ui.page == rows);
    if (ui.assigning) box(1 + COL_W * (ui.knob_sel % 3u), TOP + (int)(ui.knob_sel / 3u - first) * h, COL_W - 1, h);
    else if (ui.page < rows) outline(TOP + (int)(ui.page - first) * h, h);
    footer_budget(&ui.patch, ui.focus, lean_patch_cycles(&ui.patch), 1);
}

static void draw_global(void)
{
    char s[28], *e, v[6][8];
    const char *value[6] = { 0 };
    for (unsigned k = 0; k < 6u; k++) {
        const uint8_t *g = global_cell(k);
        if (!g) continue;
        value[k] = e = v[k];
        if (k == 4u) put_u(e, 420u + *g);
        else {
            int db2 = (int)*g - (int)LEAN_GAIN_0DB;
            if (db2 < 0) *e++ = '-', db2 = -db2;
            put_tenths(e, (unsigned)db2 * 5u);
        }
    }
    const struct cell c = cell_for(2, LEAN_H - TOP - 3 * SECTION_H, value, global_name, 6u);
    const int h = c.h, scrolls = TOP + 2 * h + 3 * SECTION_H > LEAN_H;
    int top = scrolls && ui.page >= 2u ? TOP - h : TOP;    /* from "Adjusted for" the first knob row scrolls away, so the highlighted row only ever moves down */
    draw_list_header("Global", 0);
    for (unsigned k = 0; k < 6u; k++) {
        int y = top + (int)(k / 3u) * h;
        if (value[k] && y >= TOP)
            knob_cell(COL(k % 3u), y, (uint8_t)(*global_cell(k) * 255 / global_max[k]), value[k], global_name[k], DIM, k / 3u == ui.page, &c);
    }
    if (ui.page < 2u) outline(TOP + ui.page * h, h);
    section(top + 2 * h, "Adjusted for", ui.global.cab_for ? lean_playback_table[ui.global.cab_for - 1u].name : "None", ui.page == 2u);
    if (ui.calibrating && ui.cal_lo <= ui.cal_hi) put(put_u(put(put_u(s, ui.cal_lo), "-"), ui.cal_hi), ", push");
    else put(s, ui.calibrating ? "rock it, push" : jack_name[ui.global.jack]);
    section(top + 2 * h + SECTION_H, "Exp jack", s, ui.page == 3u);
    section(top + 2 * h + 2 * SECTION_H, "Reverse", ui.global.reverse ? "On" : "Off", ui.page == 4u);
    if (top < TOP) return;
    int peak = ui.st.in_peak > 0.0f ? (int)(50.0f + 20.0f * log10f(ui.st.in_peak)) : 0;
    fill(MARGIN - 1, TOP + h - 6, METER_W, BAR_H, FAINT);       /* the guitar into the rig, -50..0 dBFS */
    if (peak > 0) fill(MARGIN - 1, TOP + h - 6, METER_W * (peak > 50 ? 50 : peak) / 50, BAR_H, peak >= 50 ? RED : MINT);
}

static void icon_small(int x, int y, unsigned n, uint32_t ink)   /* half size: a pixel where two of four were */
{
    for (int j = 0; j < LEAN_ICON_H / 2; j++)
        for (int i = 0; i < LEAN_ICON_W / 2; i++) {
            unsigned a = lean_icon[n][2 * j] >> (14 - 2 * i) & 3u, b = lean_icon[n][2 * j + 1] >> (14 - 2 * i) & 3u;
            if ((a & 1u) + (a >> 1) + (b & 1u) + (b >> 1) >= 2u) fill(x + i, y + j, 1, 1, ink);
        }
}

/* a rig's devices right-aligned to RIGHT in row y, full or half size, drawn on bg or only measured; returns their
 * left edge */
static int rig_icons(const lean_patch *p, int y, int full, int draw, uint32_t bg)
{
    int x = RIGHT, w;
    for (int i = LEAN_SLOTS - 1; i >= 0; i--) {
        unsigned n = p->order[i];
        if (p->slot[n].model == LEAN_NO_MODEL) continue;
        if (!full) { x -= 9; if (draw) icon_small(x, y + (LIST_ROW_H - LEAN_ICON_H / 2) / 2, n, FG); continue; }
        int left = icon_left(n, &w);
        x -= w + 2;
        if (draw) icon(x - left, y + (LIST_ROW_H - LEAN_ICON_H) / 2, n, 1, FG, bg);
    }
    return x;
}

static void rig_row(uint8_t item, lean_patch *p, char *s)   /* a rig and the name its row shows */
{
    rig_of(item, p);
    if (item & RIG_FACTORY) put(s, p->name);
    else put(put(put_u(put(s, item < 9u ? "P0" : "P"), item + 1u), " "), p->name);
}

/* one icon size for the visible rows: full where every row's name and devices fit beside each other, else half */
static void draw_presets(void)
{
    int top = ui.preset < LIST_ROWS / 2u ? 0 : ui.preset - LIST_ROWS / 2, full = LEAN_ICON_H <= LIST_ROW_H, r;
    if (top > (int)ui.nrigs - LIST_ROWS) top = (int)ui.nrigs - LIST_ROWS;
    if (top < 0) top = 0;
    lean_patch p;
    char s[28];
    for (r = 0; full && r < LIST_ROWS && top + r < (int)ui.nrigs; r++)
        if (ui.rigs[top + r] < RIG_MINE_HEAD)
            rig_row(ui.rigs[top + r], &p, s), full = MARGIN + 1 + gp5_text_width(F_SMALL, s) + 8 <= rig_icons(&p, 0, 1, 0, 0);
    draw_list_header("Rigs", 0);
    for (r = 0; r < LIST_ROWS && top + r < (int)ui.nrigs; r++) {
        uint8_t item = ui.rigs[top + r];
        int y = TOP + r * LIST_ROW_H, sel = top + r == ui.preset;
        if (item >= RIG_MINE_HEAD) { text(MARGIN + 1, y + 1, F_SMALL, item == RIG_MINE_HEAD ? "My rigs" : "Factory", MINT); continue; }
        rig_row(item, &p, s);
        if (sel) fill(0, y, LEAN_W, LIST_ROW_H, SEL);
        text_clip(MARGIN + 1, y + 1, F_SMALL, s, rig_icons(&p, y, full, 1, sel ? SEL : BG) - 8, FG);
    }
}

static void draw_pick(void)
{
    char s[28];
    const int tx = MARGIN + MARK + 4, price = RIGHT - 1;
    unsigned n = pick_count();
    int top = ui.pick < LIST_ROWS / 2u ? 0 : ui.pick - LIST_ROWS / 2, fits;
    if (top > (int)n - LIST_ROWS) top = (int)n - LIST_ROWS;
    if (top < 0) top = 0;
    if (!ui.pick_for) put(put(s, lean_kind_name[ui.row]), ": device");
    draw_list_header(ui.pick_for == PICK_JACK ? "Exp jack" : ui.pick_for ? "Adjusted for" : s, 0);
    uint32_t without = lean_budget_try(&ui.patch, ui.row, LEAN_NO_MODEL, &fits);
    for (int r = 0; r < LIST_ROWS && (unsigned)(top + r) < n; r++) {
        unsigned row = (unsigned)(top + r), m = pick_model(row);
        int y = TOP + r * LIST_ROW_H;
        if (row == ui.pick) fill(0, y, LEAN_W, LIST_ROW_H, SEL);
        if (ui.pick_for == PICK_JACK) {
            if (row == ui.global.jack) fill(MARGIN, y + (LIST_ROW_H - MARK) / 2, MARK, MARK, MINT);
            text_clip(tx, y + 1, F_SMALL, jack_name[row], price - tx, FG);
            continue;
        }
        if (ui.pick_for) {
            if (row == ui.global.cab_for) fill(MARGIN, y + (LIST_ROW_H - MARK) / 2, MARK, MARK, MINT);
            text_clip(tx, y + 1, F_SMALL, row ? lean_playback_table[row - 1u].name : "None", price - tx, FG);
            continue;
        }
        uint32_t c = lean_budget_try(&ui.patch, ui.row, m, &fits);
        const lean_switch *here = lean_switch_of(ui.patch.slot[ui.row].model);
        if (m == ui.patch.slot[ui.row].model || (m != LEAN_NO_MODEL && here && here->model == m))
            fill(MARGIN, y + (LIST_ROW_H - MARK) / 2, MARK, MARK, MINT);
        if (row == 1u && recommended_row()) put(put(s, "Rec: "), lean_model_table[m].name);
        text_clip(tx, y + 1, F_SMALL, m == LEAN_NO_MODEL ? "Empty" : row == 1u && recommended_row() ? s : lean_model_table[m].name,
                  price - (row == 1u && recommended_row() ? gp5_text_width(F_SMALL, "+9%") + 3 : gp5_text_width(F_SMALL, "+100%") + 5) - tx,
                  fits ? FG : DIM);
        if (m == LEAN_NO_MODEL) continue;
        put(put_u(put(s, "+"), lean_cycles_pct(c > without ? c - without : 0u)), "%");   /* what it adds to the bar */
        text_right(price, y + 1, F_SMALL, s, fits ? DIM : RED);
    }
    fill(0, FOOT_Y - 2, LEAN_W, 1, FAINT);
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
    patch_label(s);
    draw_list_header("Looper", s);
    int empty = st->loop_state == LEAN_LOOP_EMPTY, stopped = st->loop_state == LEAN_LOOP_STOPPED;
    const int levels = HINT_RULE - 1 - F_SMALL->h, X = 2 * MARGIN, W = LEAN_W - 2 * X, H = F_SMALL->h / 2;
    int gap = (levels - (TOP + 2 + F_HUGE->h - 3 + H + 2 + F_TITLE->h)) / 4;   /* the room left, between the lines */
    if (gap < 0) gap = 0;
    int y = TOP + 2 + gap;
    text_center(LEAN_W / 2, y, F_HUGE, loop_word[st->loop_state], colour[st->loop_state]);
    int rec = st->loop_state == LEAN_LOOP_RECORDING;
    uint32_t num = rec ? st->loop_rec : st->loop_pos, den = rec ? st->loop_cap : st->loop_len;
    const int Y = y + F_HUGE->h - 3 + gap;
    fill(X, Y, W, H, FAINT);
    if (den) fill(X, Y, (int)((uint64_t)W * num / den), H, colour[st->loop_state]);
    seconds(s, rec || empty ? st->loop_rec : stopped ? st->loop_len : st->loop_pos);
    seconds(t, rec || empty ? st->loop_cap : st->loop_len);
    if (stopped) put(s + strlen(s), " loop");
    else put(put(s + strlen(s), " / "), t);
    text_center(LEAN_W / 2, Y + H + 2 + gap, F_TITLE, s, FG);
    e = put(s, "Rec ");
    e = put_u(e, ui.rec_level);
    text(MARGIN, levels, F_SMALL, s, DIM);
    e = put(s, "Play ");
    put_u(e, ui.play_level);
    text_right(RIGHT, levels, F_SMALL, s, DIM);
    fill(0, HINT_RULE, LEAN_W, 1, FAINT);
    hint(empty ? PEDAL_HINT_LOOPER_EMPTY : rec ? PEDAL_HINT_LOOPER_REC : stopped ? PEDAL_HINT_LOOPER_STOPPED
         : !st->loop_can_undo ? PEDAL_HINT_LOOPER_NO_UNDO : st->loop_undone ? PEDAL_HINT_LOOPER_REDO : PEDAL_HINT_LOOPER_UNDO,
         st->loop_undone && !empty && !rec && !stopped ? AMBER : DIM);
}

static void draw_tuner(void)
{
    char s[48], *e;
    float cents = 0.0f;
    int note = lean_tuner_note(ui.st.tuner_hz, 420.0f + (float)ui.global.a4, &cents);
    const gp5_font_t *big = &gp5_font_sans_40;
    const gp5_glyph_t *dash = &big->g['-' - 0x20];
    const int CX = LEAN_W / 2, HALF = CX - 2 * MARGIN - 4, Y = HINT_Y - 2 * F_SMALL->h, K = NOTE_SCALE, NEEDLE = F_SMALL->h,
              needle_top = Y - NEEDLE / 2 + 1, room = needle_top - (TOP + 4 + K * big->h), y = TOP + 4 + (room > 0 ? room / 2 : 0);
    text(MARGIN, 0, F_TITLE, "Tuner", MINT);
    text_right(RIGHT, TITLE_RIGHT_Y, F_SMALL, ui.tuner_mute ? "bypass" : "mute", ui.tuner_mute ? AMBER : DIM);
    fill(0, TITLE_RULE, LEAN_W, 1, FAINT);
    if (!note) {
        gp5_draw_text_scaled(fb, LEAN_W, LEAN_H, CX - K * gp5_text_width(big, "--") / 2,
                             TUNER_IDLE_Y((TITLE_RULE + needle_top) / 2 - K * (dash->top + dash->rows / 2)), big, "--", DIM, K);
    } else {
        int c = cents < 0.0f ? (int)(cents - 0.5f) : (int)(cents + 0.5f), ac = c < 0 ? -c : c;
        uint32_t col = ac <= 2 ? GREEN : ac <= 15 ? AMBER : RED;
        int w = K * gp5_text_width(big, note_name[note % 12]);
        gp5_draw_text_scaled(fb, LEAN_W, LEAN_H, CX - w / 2 - 6 * K, y, big, note_name[note % 12], col, K);
        put_u(s, (unsigned)(note / 12 - 1));
        text(CX + w / 2 - 4 * K, y + K * big->base - F_TITLE->base - 2, F_TITLE, s, DIM);   /* on the note's baseline */
        fill(CX + c * HALF / 50 - MARK / 2, needle_top, MARK, NEEDLE, col);
        e = s;
        if (c > 0) *e++ = '+';
        if (c < 0) { *e++ = '-'; }
        e = put_u(e, (unsigned)ac);
        put(e, " cents");
        text_center(CX, Y + F_SMALL->base + 1, F_SMALL, s, FG);
    }
    fill(CX - HALF, Y, 2 * HALF + 1, 2, FAINT);
    for (int i = -2; i <= 2; i++) {
        int h = i ? NEEDLE - 6 : NEEDLE;
        fill(CX + i * HALF / 2, Y - h / 2 + 1, i ? 1 : 2, h, i ? DIM : FG);
    }
    if (note) {
        unsigned hz10 = (unsigned)(ui.st.tuner_hz * 10.0f + 0.5f);
        put(put_tenths(s, hz10), " Hz");
        text_center(CX, HINT_Y, F_SMALL, s, DIM);
    } else {
        put(put_u(put(s, "A="), 420u + ui.global.a4), *PEDAL_HINT_TUNER_EXIT ? "   " PEDAL_HINT_TUNER_EXIT : "");
        hint(s, DIM);
    }
}

static void draw_metro(void)
{
    static const char *const name[3] = { "Tempo", "Beats", "Level" };
    char s[16], t[3][8];
    unsigned v[3] = { (ui.patch.bpm10 + 5u) / 10u, ui.global.metro_beats, ui.global.metro_level }, lo[3] = { 40, 1, 0 }, hi[3] = { 240, 8, 100 };
    const char *value[3] = { t[0], t[1], t[2] };
    for (unsigned k = 0; k < 3u; k++) put_u(t[k], v[k]);
    draw_list_header("Metronome", 0);
    text_right(RIGHT, TITLE_RIGHT_Y, F_SMALL, ui.metro_on ? "on" : "off", ui.metro_on ? MINT : DIM);
    const struct cell c = cell_for(1, LEAN_H / 2 - TOP, value, name, 3u);
    for (unsigned k = 0; k < 3u; k++) {
        unsigned x = v[k] < lo[k] ? lo[k] : v[k] > hi[k] ? hi[k] : v[k];
        knob_cell(COL(k), TOP, (uint8_t)((x - lo[k]) * 255u / (hi[k] - lo[k])), value[k], name[k], DIM, 1, &c);
    }
    put(put_u(s, v[0]), " BPM");
    text_center(LEAN_W / 2, LEAN_H / 2 + 4, F_HUGE, s, ui.metro_on ? MINT : FG);
    fill(0, HINT_RULE, LEAN_W, 1, FAINT);
    hint(ui.metro_on ? PEDAL_HINT_METRO_STOP : PEDAL_HINT_METRO_START, DIM);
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
    const int H = 12 + F_TITLE->h + 2 * F_SMALL->h, Y = LEAN_H / 2 - H / 2 + 1, W = LEAN_W - 10,
              second = Y + 4 + F_TITLE->h, third = second + F_SMALL->h + 1;
    popup(Y, H, ui.msg_bad ? RED : MINT);
    text_center(LEAN_W / 2, Y + 6, fit(ui.msg[0], W, F_TITLE), ui.msg[0], ui.msg_bad ? RED : FG);
    text_center(LEAN_W / 2, second, fit(ui.msg[1], W, F_SMALL), ui.msg[1], FG);
    text_center(LEAN_W / 2, third, fit(ui.msg[2], W, F_SMALL), ui.msg[2], DIM);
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
        popup(LEAN_H / 2 - F_SMALL->h, 2 * F_SMALL->h, AMBER);
        text_center(LEAN_W / 2, LEAN_H / 2 - F_SMALL->h / 2, F_SMALL, ui.screen == S_LOOPER ? "hold: leave looper" : "hold: looper", AMBER);
    }
    if (ui.msg_until) draw_message();
    return 1;
}
