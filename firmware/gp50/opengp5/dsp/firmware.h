/* DSP half of the lean firmware: the rig (rig/lean_rig.c), then the looper after it and the tuner on the dry input.
 * Looper and tuner arrive as 0x7F10 settings (lean_link.h), the rig as frames; the control side polls the status
 * with LEAN_CMD_STATUS. */
#include "gp5_math.h"
#include "../../audio/lean_looper.c"
#include "../../audio/lean_tuner.c"
#include "../../rig/lean_rig.c"

#ifdef GP5_HOST
static uint32_t loop_words[LEAN_LOOP_BYTES / 4u];
#define LOOP_MEM ((uint8_t *)loop_words)
#else
#define LOOP_MEM ((uint8_t *)0x29000000u)    /* stock's looper RAM, gp50-looper-tuner.md §1 */
#endif

static lean_looper looper;
static lean_tuner tuner GP5_LARGE;
static uint8_t tuner_on, tuner_mute;
static float in_peak, out_peak;

static void fw_init(void)
{
    lean_looper_init(&looper, LOOP_MEM, LEAN_LOOP_BYTES);
    lean_tuner_init(&tuner);
    rig_reset();
}

static void fw_process(const int32_t *in, int32_t *out_left, int32_t *out_right)
{
    static float dry[GP5_BLOCK], x[GP5_BLOCK], left[GP5_BLOCK], right[GP5_BLOCK];   /* off the 4 KB stack */
    for (unsigned n = 0; n < GP5_BLOCK; n++) {
        dry[n] = (float)in[n] / GP5_FULL_SCALE;
        x[n] = RIG_VOLTS * dry[n];
        float a = dry[n] < 0.0f ? -dry[n] : dry[n];
        if (a > in_peak) in_peak = a;
    }
    if (tuner_on) {
        lean_tuner_process(&tuner, dry);
        for (unsigned n = 0; n < GP5_BLOCK; n++) left[n] = right[n] = tuner_mute ? 0.0f : dry[n];
    } else {
        rig_process(x, left, right);
        for (unsigned n = 0; n < GP5_BLOCK; n++) dry[n] = x[n] = 0.5f * (left[n] + right[n]);
        lean_looper_process(&looper, x);          /* adds the loop to what was played */
        for (unsigned n = 0; n < GP5_BLOCK; n++) left[n] += x[n] - dry[n], right[n] += x[n] - dry[n];
    }
    for (unsigned n = 0; n < GP5_BLOCK; n++) {
        float l = left[n] > 0.999f ? 0.999f : left[n] < -0.999f ? -0.999f : left[n];
        float r = right[n] > 0.999f ? 0.999f : right[n] < -0.999f ? -0.999f : right[n];
        float a = l < 0.0f ? -l : l;
        if (a > out_peak) out_peak = a;
        out_left[n] = (int32_t)(l * GP5_FULL_SCALE);
        out_right[n] = (int32_t)(r * GP5_FULL_SCALE);
    }
}

static void put_status(uint8_t *p, int reset)
{
    uint32_t w[LEAN_STATUS_WORDS];
    w[LEAN_ST_LOOP] = (uint32_t)(looper.state | lean_looper_can_undo(&looper) << 8 | looper.undone << 9);
    w[LEAN_ST_POS] = looper.pos;
    w[LEAN_ST_LEN] = looper.len;
    w[LEAN_ST_REC] = looper.rec;
    w[LEAN_ST_CAP] = looper.cap;
    w[LEAN_ST_TUNER] = tuner_on ? (uint32_t)(tuner.hz * 1000.0f) : 0u;
    w[LEAN_ST_IN_PEAK] = (uint32_t)(in_peak * 1e6f);
    w[LEAN_ST_OUT_PEAK] = (uint32_t)(out_peak * 1e6f);
    rig_status(w);
    in_peak = out_peak = 0.0f;
    if (reset) {
        rig_total_worst = 0;
        for (unsigned s = 0; s < LEAN_SLOTS; s++) rig[s].worst = 0;
    }
    for (unsigned i = 0; i < LEAN_STATUS_WORDS; i++)
        for (unsigned b = 0; b < 4u; b++) p[4u + 4u * i + b] = (uint8_t)(w[i] >> (8u * b));
}

static int fw_command(uint32_t cmd, const uint8_t *payload, uint32_t n)
{
    if (cmd == LEAN_CMD_STATUS) {
        uint8_t r[4u + 4u * LEAN_STATUS_WORDS] = { (uint8_t)cmd, (uint8_t)(cmd >> 8), sizeof r, 0 };
        put_status(r, n >= 5u && payload[4] == 1u);
        gp5_reply(r, sizeof r);
        return 1;
    }
    if (rig_command(cmd, payload, n)) { gp5_ack(); return 1; }
    if (cmd != 0x7F10 || n < 12u) return 0;
    uint32_t id = gp5_get32(payload + 4), v = gp5_get32(payload + 8);
    if (id == LEAN_ID_LOOPER) lean_looper_command(&looper, (int)v);
    else if (id == LEAN_ID_LOOP_LEVELS) { looper.rec_level = (float)(v & 255u) / 100.0f; looper.play_level = (float)(v >> 8) / 100.0f; }
    else if (id == LEAN_ID_TUNER) {
        if ((v & 1u) && !tuner_on) lean_tuner_init(&tuner);
        tuner_on = (uint8_t)(v & 1u);
        tuner_mute = (uint8_t)((v >> 1) & 1u);
    }
    gp5_ack();
    return 1;
}
