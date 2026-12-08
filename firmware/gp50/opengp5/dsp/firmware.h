/* DSP half of the lean firmware in the OpenGP5 simulator: a stub rig (a soft clip per drive/amp slot) until the
 * Lite player lands, then the looper after the rig and the tuner on the dry input. Settings arrive as 0x7F10
 * (id, value) pairs (ids in lean_link.h); the status goes back in the audio link's words. */
#include "../../audio/lean_looper.c"
#include "../../audio/lean_tuner.c"
#include "../../ui/lean_models.c"
#include "../lean_link.h"

#ifdef GP5_HOST
static uint32_t loop_words[LEAN_LOOP_BYTES / 4u];
#define LOOP_MEM ((uint8_t *)loop_words)
#else
#define LOOP_MEM ((uint8_t *)0x29000000u)    /* stock's looper RAM, gp50-looper-tuner.md §1 */
#endif

static lean_looper looper;
static lean_tuner tuner GP5_LARGE;
static lean_slot rig[LEAN_SLOTS];
static uint8_t tuner_on, tuner_mute;
static float in_peak, out_peak;

static void fw_init(void)
{
    lean_looper_init(&looper, LOOP_MEM, LEAN_LOOP_BYTES);
    lean_tuner_init(&tuner);
    for (unsigned s = 0; s < LEAN_SLOTS; s++) rig[s].model = LEAN_NO_MODEL;
}

static void rig_process(float *x)
{
    for (unsigned s = 0; s < LEAN_SLOTS; s++) {
        if (rig[s].model >= lean_model_count || !rig[s].on) continue;
        unsigned kind = lean_model_table[rig[s].model].kind;
        if (kind != LEAN_DRIVE && kind != LEAN_DIST && kind != LEAN_AMP) continue;
        float g = 1.0f + (float)rig[s].knob[0] / 16.0f;
        for (unsigned n = 0; n < GP5_BLOCK; n++) {
            float y = g * x[n];
            x[n] = 0.8f * y / (1.0f + (y < 0.0f ? -y : y));
        }
    }
}

static void fw_process(const int32_t *in, int32_t *out_left, int32_t *out_right)
{
    float dry[GP5_BLOCK], x[GP5_BLOCK];
    for (unsigned n = 0; n < GP5_BLOCK; n++) {
        dry[n] = x[n] = (float)in[n] / GP5_FULL_SCALE;
        float a = dry[n] < 0.0f ? -dry[n] : dry[n];
        if (a > in_peak) in_peak = a;
    }
    if (tuner_on) {
        lean_tuner_process(&tuner, dry);
        for (unsigned n = 0; n < GP5_BLOCK; n++) x[n] = 0.0f;
    } else rig_process(x);
    lean_looper_process(&looper, x);
    for (unsigned n = 0; n < GP5_BLOCK; n++) {
        float y = tuner_on ? (tuner_mute ? 0.0f : dry[n]) : x[n];
        float a = y < 0.0f ? -y : y;
        if (a > out_peak) out_peak = a;
        y = y > 0.999f ? 0.999f : y < -0.999f ? -0.999f : y;
        out_left[n] = out_right[n] = (int32_t)(y * GP5_FULL_SCALE);
    }
    int32_t *o = gp5_link_out();
    o[LEAN_LINK_LOOP] = looper.state | lean_looper_can_undo(&looper) << 8 | looper.undone << 9;
    o[LEAN_LINK_POS] = (int32_t)looper.pos;
    o[LEAN_LINK_LEN] = (int32_t)looper.len;
    o[LEAN_LINK_REC] = (int32_t)looper.rec;
    o[LEAN_LINK_CAP] = (int32_t)looper.cap;
    o[LEAN_LINK_TUNER] = tuner_on ? (int32_t)(tuner.hz * 1000.0f) : 0;
    o[LEAN_LINK_IN_PEAK] = (int32_t)(in_peak * 1e6f);
    o[LEAN_LINK_OUT_PEAK] = (int32_t)(out_peak * 1e6f);
    in_peak = out_peak = 0.0f;
}

static int fw_command(uint32_t cmd, const uint8_t *payload, uint32_t n)
{
    if (cmd != 0x7F10 || n < 12u) return 0;
    uint32_t id = gp5_get32(payload + 4), v = gp5_get32(payload + 8);
    if (id >= LEAN_ID_SLOT && id < LEAN_ID_SLOT + LEAN_SLOTS * 16u) {
        lean_slot *s = &rig[(id - LEAN_ID_SLOT) / 16u];
        unsigned field = (id - LEAN_ID_SLOT) % 16u;
        if (field == LEAN_FIELD_MODEL) s->model = (uint8_t)v;
        else if (field == LEAN_FIELD_ON) s->on = (uint8_t)v;
        else if (field - LEAN_FIELD_KNOB < LEAN_KNOBS) s->knob[field - LEAN_FIELD_KNOB] = (uint8_t)v;
    }
    else if (id == LEAN_ID_LOOPER) lean_looper_command(&looper, (int)v);
    else if (id == LEAN_ID_LOOP_LEVELS) { looper.rec_level = (float)(v & 255u) / 100.0f; looper.play_level = (float)(v >> 8) / 100.0f; }
    else if (id == LEAN_ID_TUNER) {
        if ((v & 1u) && !tuner_on) lean_tuner_init(&tuner);
        tuner_on = (uint8_t)(v & 1u);
        tuner_mute = (uint8_t)((v >> 1) & 1u);
    }
    gp5_ack();
    return 1;
}
