/* The lean firmware's rig on the GP-50 DSP: the fixed chain gate, drive, amp, power, EQ, cab, delay, reverb. A Lite
 * slot plays an exported Lite (embedded/lite_player.h) from its own arena; the cab is a parallel second-order filter
 * (Bank 2008) fitted from a factory IR; delay and hall are the rig's own. Model data arrives in frames (lean_link.h)
 * between blocks; every arena, line and table is static, sized for the largest model the pack holds, so a block's
 * work is bounded by the slots alone. Each slot's cycles are counted per block for the budget bars. */
#include "../opengp5/lean_link.h"
#include "../ui/lean_models.h"
#include "../../../embedded/lite_player.h"

#define RIG_LITE_ARENA 8192u
#define RIG_VOLTS 1.2f                    /* guitar volts at digital full scale, as the pack firmware */
#define RIG_DELAY_SAMPLES 22050u          /* 0.5 s */
#define HALL_RATE 4u                      /* the network at 11.025 kHz (E23: 6 lines, Householder, quarter rate) */

typedef struct {
    uint8_t model, on, engine, ready, knob[LEAN_KNOBS], knob_new;
    float gain;
    uint32_t bytes, received, last, worst;
    lite_player *lite;
    uint8_t header[LEAN_BLOB_HEADER];
} rig_slot;

typedef struct { float g1, g2, g3, n1, n2; } cab_section;

static rig_slot rig[LEAN_SLOTS];
static uint8_t rig_lite_arena[4][RIG_LITE_ARENA] __attribute__((aligned(8))) GP5_LARGE;
static const uint8_t rig_lite_index[LEAN_SLOTS] = { 0xFF, 0, 1, 2, 3, 0xFF, 0xFF, 0xFF };
static struct { float direct; cab_section s[LEAN_CAB_SECTIONS]; } cab_data;
static float cab_state[LEAN_CAB_SECTIONS][2];
static uint32_t cab_sections;
static float gate_env, gate_gain;
static uint32_t gate_open;
static int16_t delay_line[RIG_DELAY_SAMPLES] GP5_LARGE;
static uint32_t delay_pos;
static uint8_t rig_hold;
static float rig_level = 1.0f, hold_gain = 1.0f;
static uint32_t rig_total_worst;

/* The hall (adapted from Dreamcatcher dsp/hall.h via the pack firmware's effects.h, MIT, Copyright (c) 2026 the
 * Dreamcatcher contributors): four Schroeder allpasses into six feedback lines with a Householder matrix, at a quarter
 * of the rate behind a [1 2 2 2 1]/8 decimator, linearly interpolated back up. */
#define HT(x) ((x) * 2u / HALL_RATE)
static const uint32_t hall_delay[6] = { HT(751), HT(1069), HT(1277), HT(1487), HT(1709), HT(2113) };
static const uint32_t hall_diffuser[4] = { HT(71), HT(53), HT(191), HT(139) };
static const float hall_pole[6] = { 0.087998f, 0.124929f, 0.148905f, 0.172935f, 0.198116f, 0.243257f };
static float hall_lines[HT(751 + 1069 + 1277 + 1487 + 1709 + 2113)] GP5_LARGE;
static float hall_diffusers[HT(71 + 53 + 191 + 139)] GP5_LARGE;
static float hall_gain[6], hall_absorption[6], hall_down, hall_last[2];
static uint32_t hall_line_next[6], hall_diffuser_next[4], hall_age;

static void hall_decay(float seconds)
{
    for (unsigned i = 0; i < 6u; i++)
        hall_gain[i] = powf(10.0f, -3.0f * (float)(hall_delay[i] * HALL_RATE) / (44100.0f * seconds))
                       * (1.0f - hall_pole[i]) * 0.40824829f;
}

static void hall_reset(void)
{
    hall_age = 0;
    hall_down = hall_last[0] = hall_last[1] = 0.0f;
    for (unsigned i = 0; i < 6u; i++) hall_absorption[i] = 0.0f, hall_line_next[i] = 0;
    for (unsigned i = 0; i < 4u; i++) hall_diffuser_next[i] = 0;
}

GP5_CODE_RAM static void hall_step(float input, float *left, float *right)
{
    float *line = hall_diffusers, mix[6], total = 0.0f;
    for (unsigned i = 0; i < 4u; i++) {
        uint32_t pos = hall_diffuser_next[i];
        float stored = hall_age >= hall_diffuser[i] ? line[pos] : 0.0f, sum = input + 0.6f * stored;
        line[pos++] = sum;
        hall_diffuser_next[i] = pos == hall_diffuser[i] ? 0 : pos;
        line += hall_diffuser[i];
        input = stored - 0.6f * sum;
    }
    line = hall_lines;
    for (unsigned i = 0; i < 6u; i++) {
        mix[i] = hall_age >= hall_delay[i] ? line[hall_line_next[i]] : 0.0f;
        total += mix[i];
        line += hall_delay[i];
    }
    *left = 0.404f * (mix[0] + mix[2] + mix[4]);
    *right = 0.404f * (mix[1] + mix[3] + mix[5]);
    total *= 2.0f / 6.0f;
    line = hall_lines;
    for (unsigned i = 0; i < 6u; i++) {
        uint32_t pos = hall_line_next[i];
        float filtered = hall_gain[i] * 2.44948974f * (mix[i] - total) + hall_pole[i] * hall_absorption[i];
        hall_absorption[i] = filtered;
        line[pos++] = filtered + ((i & 1u) ? -0.5f : 0.5f) * input;
        hall_line_next[i] = pos == hall_delay[i] ? 0 : pos;
        line += hall_delay[i];
    }
    if (hall_age < hall_delay[5]) hall_age++;
}

GP5_CODE_RAM static void hall_block(const rig_slot *s, const float *x, float *left, float *right)
{
    float mix = (float)s->knob[0] / 255.0f;
    for (unsigned n = 0; n < GP5_BLOCK; n += HALL_RATE) {
        float d = 0.125f * hall_down + 0.25f * (x[n] + x[n + 1] + x[n + 2]) + 0.125f * x[n + 3], l, r;
        hall_down = x[n + 3];
        hall_step(d, &l, &r);
        for (unsigned k = 0; k < HALL_RATE; k++) {
            float t = (float)(k + 1u) / HALL_RATE;
            left[n + k] = x[n + k] + mix * (hall_last[0] + t * (l - hall_last[0]));
            right[n + k] = x[n + k] + mix * (hall_last[1] + t * (r - hall_last[1]));
        }
        hall_last[0] = l, hall_last[1] = r;
    }
}

GP5_CODE_RAM static void cab_block(float *x, float level)
{
    static float y[GP5_BLOCK];
    for (unsigned n = 0; n < GP5_BLOCK; n++) y[n] = cab_data.direct * x[n];
    for (unsigned i = 0; i < cab_sections; i += 2u) {        /* two sections a pass, as the Lite player pairs them */
        cab_section c = cab_data.s[i], d = cab_data.s[i + 1u];
        float s1 = cab_state[i][0], s2 = cab_state[i][1], t1 = cab_state[i + 1u][0], t2 = cab_state[i + 1u][1];
        for (unsigned n = 0; n < GP5_BLOCK; n++) {
            float v3 = x[n] - s2, v1 = c.g1 * s1 + c.g2 * v3, v2 = s2 + c.g2 * s1 + c.g3 * v3;
            float w3 = x[n] - t2, w1 = d.g1 * t1 + d.g2 * w3, w2 = t2 + d.g2 * t1 + d.g3 * w3;
            s1 = 2.0f * v1 - s1, s2 = 2.0f * v2 - s2, t1 = 2.0f * w1 - t1, t2 = 2.0f * w2 - t2;
            y[n] += c.n1 * v1 + c.n2 * v2 + d.n1 * w1 + d.n2 * w2;
        }
        cab_state[i][0] = s1, cab_state[i][1] = s2, cab_state[i + 1u][0] = t1, cab_state[i + 1u][1] = t2;
    }
    for (unsigned n = 0; n < GP5_BLOCK; n++) x[n] = level * y[n];
}

GP5_CODE_RAM static void gate_block(const rig_slot *s, float *x)
{
    float open_at = 1e-5f * powf(10.0f, 3.0f * (float)s->knob[0] / 255.0f);   /* -100..-40 dB of a volt */
    for (unsigned n = 0; n < GP5_BLOCK; n++) {
        float a = x[n] < 0.0f ? -x[n] : x[n];
        gate_env += (a > gate_env ? 0.2f : 0.0005f) * (a - gate_env);
        gate_open = gate_open ? gate_env > 0.7f * open_at : gate_env > open_at;
        gate_gain += (gate_open ? 0.01f : 0.0002f) * ((float)gate_open - gate_gain);
        x[n] *= gate_gain;
    }
}

GP5_CODE_RAM static void delay_block(const rig_slot *s, float *x)
{
    float mix = (float)s->knob[0] / 255.0f, feedback = 0.85f * (float)s->knob[1] / 255.0f;
    uint32_t back = (uint32_t)(44.1f * (20.0f + 480.0f * (float)s->knob[2] / 255.0f));
    for (unsigned n = 0; n < GP5_BLOCK; n++) {
        uint32_t read = delay_pos >= back ? delay_pos - back : delay_pos + RIG_DELAY_SAMPLES - back;
        float repeat = (float)delay_line[read] * (1.0f / 8192.0f), w = (x[n] + feedback * repeat) * 8192.0f;
        delay_line[delay_pos] = (int16_t)(w > 32767.0f ? 32767.0f : w < -32768.0f ? -32768.0f : w);
        delay_pos = delay_pos + 1u == RIG_DELAY_SAMPLES ? 0 : delay_pos + 1u;
        x[n] += mix * repeat;
    }
}

static void rig_reset(void)
{
    for (unsigned s = 0; s < LEAN_SLOTS; s++) rig[s].model = LEAN_NO_MODEL, rig[s].gain = 1.0f;
    hall_decay(2.0f);
    hall_reset();
}

static void slot_knobs(rig_slot *s)
{
    if (s->engine == LEAN_ENGINE_LITE && s->lite)
        for (unsigned k = 0; k < LEAN_KNOBS; k++) lite_player_set_knob(s->lite, (int)k, (float)s->knob[k] / 255.0f);
    if (s->engine == LEAN_ENGINE_HALL) hall_decay(1.0f + 4.0f * (float)s->knob[1] / 255.0f);
    if (s->engine == LEAN_ENGINE_CAB) s->gain = powf(10.0f, ((float)s->knob[0] - 128.0f) * (12.0f / 128.0f / 20.0f));
}

/* the rig on the guitar (digital level in and out): left, and right when the hall made it stereo (returns 1 then) */
GP5_CODE_RAM static int rig_process(const float *in, float *left, float *right)
{
    static float x[GP5_BLOCK];
    uint32_t total = 0;
    float out_gain = 1.0f / RIG_VOLTS;
    int stereo = 0;
    for (unsigned n = 0; n < GP5_BLOCK; n++) x[n] = RIG_VOLTS * in[n];
    for (unsigned i = 0; i < LEAN_SLOTS; i++) {
        rig_slot *s = &rig[i];
        uint32_t t0 = GP5_CYCLE_COUNT();
        if (s->knob_new) { s->knob_new = 0; slot_knobs(s); }
        if (s->model == LEAN_NO_MODEL || !s->on || !s->ready || rig_hold) { s->last = 0; continue; }
        switch (s->engine) {
        case LEAN_ENGINE_LITE: lite_player_process(s->lite, x, (int)GP5_BLOCK); out_gain = s->gain; break;
        case LEAN_ENGINE_CAB:
            cab_block(x, s->gain * out_gain);
            out_gain = 1.0f;
            break;
        case LEAN_ENGINE_GATE: gate_block(s, x); break;
        case LEAN_ENGINE_DELAY: delay_block(s, x); break;
        case LEAN_ENGINE_HALL:
            for (unsigned n = 0; n < GP5_BLOCK; n++) x[n] *= out_gain;
            out_gain = 1.0f;
            hall_block(s, x, left, right);
            stereo = 1;
            break;
        }
        s->last = GP5_CYCLE_COUNT() - t0;
        if (s->last > s->worst) s->worst = s->last;
        total += s->last;
    }
    if (total > rig_total_worst) rig_total_worst = total;
    float target = rig_hold ? 0.0f : rig_level, step = (target - hold_gain) / GP5_BLOCK, g = hold_gain;
    if (stereo)
        for (unsigned n = 0; n < GP5_BLOCK; n++) g += step, left[n] *= g, right[n] *= g;
    else
        for (unsigned n = 0; n < GP5_BLOCK; n++) g += step, left[n] = g * out_gain * x[n];
    hold_gain = target;
    return stereo;
}

static uint32_t rig_get32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

static int blob_check(rig_slot *s, unsigned arena)
{
    uint32_t magic = rig_get32(s->header), count = rig_get32(s->header + 8);
    if (s->engine == LEAN_ENGINE_LITE) {
        if (arena == 0xFFu || s->bytes - LEAN_BLOB_HEADER > RIG_LITE_ARENA || !lite_player_size(s->header, s->bytes)) return 0;
        s->lite = (lite_player *)(void *)rig_lite_arena[arena];
        lite_player_reset(s->lite);
        return 1;
    }
    if (s->engine == LEAN_ENGINE_CAB && magic == LEAN_CAB_MAGIC && count <= LEAN_CAB_SECTIONS
        && !(count & 1u) && s->bytes == LEAN_BLOB_HEADER + 4u + count * sizeof(cab_section)) {
        cab_sections = count;
        for (unsigned i = 0; i < count; i++) cab_state[i][0] = cab_state[i][1] = 0.0f;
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
    if (cmd == LEAN_CMD_KNOB && n >= 7u && slot < LEAN_SLOTS) {
        if (p[5] == LEAN_KNOB_ON) rig[slot].on = p[6];
        else if (p[5] < LEAN_KNOBS) rig[slot].knob[p[5]] = p[6], rig[slot].knob_new = 1;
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
        uint8_t *dst = s->engine == LEAN_ENGINE_LITE && arena != 0xFFu ? rig_lite_arena[arena]
                     : s->engine == LEAN_ENGINE_CAB ? (uint8_t *)&cab_data : 0;
        uint32_t room = s->engine == LEAN_ENGINE_LITE ? RIG_LITE_ARENA : sizeof cab_data;
        if (!dst || at != s->received || at + len > s->bytes) return 1;
        for (uint32_t i = 0; i < len; i++, at++) {
            if (at < LEAN_BLOB_HEADER) s->header[at] = p[12 + i];
            else if (at - LEAN_BLOB_HEADER < room) dst[at - LEAN_BLOB_HEADER] = p[12 + i];
        }
        s->received = at;
    } else if (cmd == LEAN_CMD_BLOB_END) {
        s->ready = s->received == s->bytes && blob_check(s, arena);
        s->knob_new = s->ready;
        if (!s->ready) gp5_log("rig: slot %u model %u refused (%u of %u bytes)", slot, s->model, (unsigned)s->received, (unsigned)s->bytes);
    } else if (cmd == LEAN_CMD_SLOT && n >= 12u + LEAN_KNOBS) {
        uint8_t engine = p[7];
        s->on = p[6];
        if (p[5] != s->model || engine != s->engine) {    /* a model without data: gate, delay, hall, or none */
            s->model = p[5];
            s->engine = engine;
            s->ready = s->model != LEAN_NO_MODEL && engine != LEAN_ENGINE_LITE && engine != LEAN_ENGINE_CAB;
            if (engine == LEAN_ENGINE_HALL) hall_reset();
        }
        for (unsigned k = 0; k < LEAN_KNOBS; k++) s->knob[k] = p[8 + k];
        uint32_t g = rig_get32(p + 8 + LEAN_KNOBS);
        memcpy(&s->gain, &g, 4);
        s->worst = 0;
        s->knob_new = 1;

    }
    return 1;
}

static void rig_status(uint32_t *w)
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
