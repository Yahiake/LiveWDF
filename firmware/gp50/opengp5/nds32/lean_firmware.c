/* Control half of the lean firmware on the OpenGP5 platform API: panel events into lean_ui, its frame out in strips,
 * the engine interface to the DSP. The rig goes as frames (lean_link.h): a slot whose model has data (a Lite, a cab)
 * is uploaded from the pack in flash (lean_pack.c) under a hold that mutes the output, then every changed slot's state;
 * between them the status is polled. Looper, tuner, tempo and EXP go as settings. */
#include "gp5_firmware.h"
#include "gp5_math.c"                 /* this processor has no C library: the platform's maths */
#include "../../ui/lean_ui.c"
#include "../../ui/lean_footswitch.c"
#include "../../ui/lean_models.c"
#include "../../audio/lean_looper.c"
#include "../../audio/lean_tuner.c"
#include "../lean_link.h"

#define STRIP_ROWS 24u                    /* rows sent per main-loop pass: 7.7 KB, the platform's guidance */
#define STATUS_MS 50u
#define DSP_UNKNOWN 0xFEu

static uint16_t frame[LEAN_W * LEAN_H];
static uint32_t row_hash[LEAN_H];
static uint8_t row_dirty[LEAN_H];
static struct { uint32_t id, value; } queue[64];
static unsigned q_head, q_tail;
static lean_patch rig_want;                /* what the DSP should play */
static uint8_t dsp_model[LEAN_SLOTS];      /* whose data the DSP holds per slot */
static uint8_t slot_dirty, hold_sent, status_reset;
static int32_t blob_at = -1;               /* the upload of the first slot whose data the DSP lacks: -1 = not begun */
static uint32_t status_next;
static uint32_t status[LEAN_STATUS_WORDS];

static void send(uint32_t id, uint32_t value)
{
    if (q_head - q_tail >= 64u) return;
    queue[q_head % 64u].id = id;
    queue[q_head % 64u].value = value;
    q_head++;
}

int fw_take(uint32_t *id, uint32_t *value)
{
    if (q_tail == q_head) return 0;
    *id = queue[q_tail % 64u].id;
    *value = queue[q_tail % 64u].value;
    q_tail++;
    return 1;
}

static void put32(uint8_t *p, uint32_t v) { for (unsigned i = 0; i < 4u; i++) p[i] = (uint8_t)(v >> (8u * i)); }

static unsigned head(uint8_t *p, unsigned cmd, unsigned len)
{
    p[0] = (uint8_t)cmd; p[1] = (uint8_t)(cmd >> 8); p[2] = (uint8_t)len; p[3] = (uint8_t)(len >> 8);
    return len;
}

static int needs_data(unsigned s)
{
    unsigned m = rig_want.slot[s].model;
    return m < lean_model_count && lean_model_table[m].data && dsp_model[s] != m;
}

static float slot_gain(unsigned s)
{
    const lean_slot *sl = &rig_want.slot[s];
    if (sl->model >= lean_model_count) return 1.0f;
    if (lean_model_table[sl->model].engine == LEAN_ENGINE_CAB) return powf(10.0f, ((float)sl->knob[0] - 128.0f) * (12.0f / 128.0f / 20.0f));
    return lean_model_table[sl->model].gain;
}

unsigned fw_take_frame(uint8_t *p, unsigned max)
{
    unsigned s = 0;
    (void)max;
    while (s < LEAN_SLOTS && !needs_data(s)) s++;
    if (s < LEAN_SLOTS) {
        const lean_model *m = &lean_model_table[rig_want.slot[s].model];
        if (!hold_sent) { hold_sent = 1; p[4] = 1; return head(p, LEAN_CMD_HOLD, 5); }
        if (blob_at < 0) {
            p[4] = (uint8_t)s; p[5] = m->engine; p[6] = rig_want.slot[s].model; p[7] = 0; put32(p + 8, m->bytes);
            blob_at = 0;
            return head(p, LEAN_CMD_BLOB_BEGIN, 12);
        }
        if ((uint32_t)blob_at < m->bytes) {
            uint32_t n = m->bytes - (uint32_t)blob_at < LEAN_BLOB_CHUNK ? m->bytes - (uint32_t)blob_at : LEAN_BLOB_CHUNK;
            p[4] = (uint8_t)s; p[5] = p[6] = p[7] = 0; put32(p + 8, (uint32_t)blob_at);
            memcpy(p + 12, m->data + blob_at, n);
            blob_at += (int32_t)n;
            return head(p, LEAN_CMD_BLOB_DATA, 12 + n);
        }
        p[4] = (uint8_t)s;
        dsp_model[s] = rig_want.slot[s].model;
        slot_dirty |= (uint8_t)(1u << s);
        blob_at = -1;
        return head(p, LEAN_CMD_BLOB_END, 5);
    }
    if (slot_dirty) {
        while (!(slot_dirty >> s & 1u)) s++;
        slot_dirty &= (uint8_t)~(1u << s);
        const lean_slot *sl = &rig_want.slot[s];
        float g = slot_gain(s);
        uint32_t gw;
        p[4] = (uint8_t)s; p[5] = sl->model; p[6] = sl->on;
        p[7] = sl->model < lean_model_count ? lean_model_table[sl->model].engine : 0u;
        memcpy(p + 8, sl->knob, LEAN_KNOBS);
        memcpy(&gw, &g, 4);
        put32(p + 8 + LEAN_KNOBS, gw);
        if (sl->model >= lean_model_count || !lean_model_table[sl->model].data) dsp_model[s] = sl->model;
        return head(p, LEAN_CMD_SLOT, 12 + LEAN_KNOBS);
    }
    if (hold_sent) { hold_sent = 0; p[4] = 0; return head(p, LEAN_CMD_HOLD, 5); }
    if ((int32_t)(gp5_ms() - status_next) >= 0) {
        status_next = gp5_ms() + STATUS_MS;
        p[4] = status_reset;
        status_reset = 0;
        return head(p, LEAN_CMD_STATUS, 5);
    }
    return 0;
}

void fw_frame_reply(const uint8_t *r, unsigned n)
{
    if (n < 4u + 4u * LEAN_STATUS_WORDS || (r[0] | r[1] << 8) != LEAN_CMD_STATUS) return;
    for (unsigned i = 0; i < LEAN_STATUS_WORDS; i++)
        status[i] = r[4 + 4 * i] | r[5 + 4 * i] << 8 | r[6 + 4 * i] << 16 | (uint32_t)r[7 + 4 * i] << 24;
}

void fw_dsp_ready(void)                    /* a (re)started DSP holds nothing */
{
    memset(dsp_model, DSP_UNKNOWN, sizeof dsp_model);
    slot_dirty = (uint8_t)((1u << LEAN_SLOTS) - 1u);
    hold_sent = 0;
    blob_at = -1;
}

void lean_engine_load(const lean_patch *p)
{
    for (unsigned s = 0; s < LEAN_SLOTS; s++)
        if (memcmp(&p->slot[s], &rig_want.slot[s], sizeof p->slot[s])) {
            if (blob_at >= 0 && p->slot[s].model != rig_want.slot[s].model && needs_data(s)) blob_at = -1;
            slot_dirty |= (uint8_t)(1u << s);
        }
    rig_want = *p;
    status_reset = 1;
    send(LEAN_ID_TEMPO, p->bpm10);
}

void lean_engine_knob(unsigned slot, unsigned knob, uint8_t value)
{
    rig_want.slot[slot].knob[knob] = value;
    slot_dirty |= (uint8_t)(1u << slot);
}

void lean_engine_slot_on(unsigned slot, int on)
{
    rig_want.slot[slot].on = (uint8_t)on;
    slot_dirty |= (uint8_t)(1u << slot);
}

void lean_engine_tempo(uint16_t bpm10) { send(LEAN_ID_TEMPO, bpm10); }
void lean_engine_expression(unsigned mode, uint8_t value) { send(LEAN_ID_EXP, mode << 8 | value); }
void lean_engine_looper(int cmd) { send(LEAN_ID_LOOPER, (uint32_t)cmd); }
void lean_engine_looper_levels(uint8_t rec, uint8_t play) { send(LEAN_ID_LOOP_LEVELS, (uint32_t)play << 8 | rec); }
void lean_engine_tuner(int on, int mute) { send(LEAN_ID_TUNER, (uint32_t)(on | mute << 1)); }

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

static uint32_t store_id(unsigned n) { return 0x4C575031u + n; }   /* "LWP1".. (LWP0.. held the stub layout) */
int lean_store_load(unsigned n, lean_patch *p) { return gp5_store_load(store_id(n), p, sizeof *p) == sizeof *p; }
int lean_store_save(unsigned n, const lean_patch *p) { return gp5_store_save(store_id(n), p, sizeof *p); }

void fw_init(void)
{
    for (unsigned s = 0; s < LEAN_SLOTS; s++) rig_want.slot[s].model = LEAN_NO_MODEL;
    fw_dsp_ready();
    lean_ui_init();
}

void fw_tick(void) { lean_ui_tick(gp5_ms()); }
void fw_foot_down(void) { lean_ui_footswitch(0, 1, gp5_ms()); }
void fw_foot_up(void) { lean_ui_footswitch(0, 0, gp5_ms()); }
void fw_para_click(void) { lean_ui_para_click(); }
void fw_para_hold(void) { lean_ui_para_hold(); }
void fw_para_turn(int detents) { lean_ui_para_turn(BOARD_PARA_LIST_DIR * detents); }   /* every PARA turn here picks from a list */
void fw_gp50_encoder_turn(unsigned encoder, int detents) { lean_ui_knob(encoder, detents); }
void fw_gp50_expression(unsigned value) { lean_ui_expression((uint8_t)value); }

void fw_gp50_button(unsigned button, int down)
{
    if (button == GP50_BUTTON_FS2) lean_ui_footswitch(1, down, gp5_ms());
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
