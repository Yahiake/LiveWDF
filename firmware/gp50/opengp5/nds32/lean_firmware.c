/* Control half of the lean firmware on the OpenGP5 platform API (the simulator's, and the board seam until the
 * fork's GP-50 board layer is pushed): panel events into lean_ui, its frame out in strips, the engine interface
 * as 0x7F10 settings to the DSP, the DSP's status from the audio link. */
#include "gp5_firmware.h"
#include "../../ui/lean_ui.c"
#include "../../ui/lean_footswitch.c"
#include "../../ui/lean_models.c"
#include "../../audio/lean_looper.c"
#include "../../audio/lean_tuner.c"
#include "../lean_link.h"

#define STRIP_ROWS 24u                    /* rows sent per main-loop pass: 7.7 KB, the platform's guidance */

static uint16_t frame[LEAN_W * LEAN_H];
static uint32_t row_hash[LEAN_H];
static uint8_t row_dirty[LEAN_H];
static struct { uint32_t id, value; } queue[128];
static unsigned q_head, q_tail;
static volatile int32_t link_status[8];

static void send(uint32_t id, uint32_t value)
{
    if (q_head - q_tail >= 128u) return;
    queue[q_head % 128u].id = id;
    queue[q_head % 128u].value = value;
    q_head++;
}

int fw_take(uint32_t *id, uint32_t *value)
{
    if (q_tail == q_head) return 0;
    *id = queue[q_tail % 128u].id;
    *value = queue[q_tail % 128u].value;
    q_tail++;
    return 1;
}

static void send_slot(unsigned s, const lean_slot *sl)
{
    uint32_t id = LEAN_ID_SLOT + s * 16u;
    send(id + LEAN_FIELD_MODEL, sl->model);
    send(id + LEAN_FIELD_ON, sl->on);
    for (unsigned k = 0; k < LEAN_KNOBS; k++) send(id + LEAN_FIELD_KNOB + k, sl->knob[k]);
}

void lean_engine_load(const lean_patch *p)
{
    for (unsigned s = 0; s < LEAN_SLOTS; s++) send_slot(s, &p->slot[s]);
    send(LEAN_ID_TEMPO, p->bpm10);
}

void lean_engine_knob(unsigned slot, unsigned knob, uint8_t value) { send(LEAN_ID_SLOT + slot * 16u + LEAN_FIELD_KNOB + knob, value); }
void lean_engine_slot_on(unsigned slot, int on) { send(LEAN_ID_SLOT + slot * 16u + LEAN_FIELD_ON, (uint32_t)on); }
void lean_engine_tempo(uint16_t bpm10) { send(LEAN_ID_TEMPO, bpm10); }
void lean_engine_expression(unsigned mode, uint8_t value) { send(LEAN_ID_EXP, mode << 8 | value); }
void lean_engine_looper(int cmd) { send(LEAN_ID_LOOPER, (uint32_t)cmd); }
void lean_engine_looper_levels(uint8_t rec, uint8_t play) { send(LEAN_ID_LOOP_LEVELS, (uint32_t)play << 8 | rec); }
void lean_engine_tuner(int on, int mute) { send(LEAN_ID_TUNER, (uint32_t)(on | mute << 1)); }

void lean_engine_status_get(lean_engine_status *s)
{
    int32_t w = link_status[LEAN_LINK_LOOP];
    memset(s, 0, sizeof *s);
    s->loop_state = (uint8_t)(w & 255);
    s->loop_can_undo = (uint8_t)((w >> 8) & 1);
    s->loop_undone = (uint8_t)((w >> 9) & 1);
    s->loop_pos = (uint32_t)link_status[LEAN_LINK_POS];
    s->loop_len = (uint32_t)link_status[LEAN_LINK_LEN];
    s->loop_rec = (uint32_t)link_status[LEAN_LINK_REC];
    s->loop_cap = (uint32_t)link_status[LEAN_LINK_CAP];
    s->tuner_hz = (float)link_status[LEAN_LINK_TUNER] / 1000.0f;
    s->in_peak = (float)link_status[LEAN_LINK_IN_PEAK] / 1e6f;
    s->out_peak = (float)link_status[LEAN_LINK_OUT_PEAK] / 1e6f;
}

static uint32_t store_id(unsigned n) { return 0x4C575030u + n; }   /* "LWP0".. */
int lean_store_load(unsigned n, lean_patch *p) { return gp5_store_load(store_id(n), p, sizeof *p) == sizeof *p; }
int lean_store_save(unsigned n, const lean_patch *p) { return gp5_store_save(store_id(n), p, sizeof *p); }

static void on_block(const int32_t *in, int32_t *out)
{
    (void)out;
    for (unsigned i = 0; i < 8u; i++) link_status[i] = in[i];
}

void fw_init(void)
{
    lean_ui_init();
    gp5_link_start(on_block);
}

void fw_tick(void) { lean_ui_tick(gp5_ms()); }
void fw_foot_down(void) { lean_ui_footswitch(0, 1, gp5_ms()); }
void fw_foot_up(void) { lean_ui_footswitch(0, 0, gp5_ms()); }
void fw_para_click(void) { lean_ui_para_click(); }
void fw_para_hold(void) { lean_ui_para_hold(); }
void fw_para_turn(int detents) { lean_ui_para_turn(detents); }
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
