/* DSP half of the lean firmware: the rig (rig/lean_rig.c), then the looper and the metronome after it and the tuner on
 * the dry input. Looper, metronome, tuner and the test signal arrive as LEAN_CMD_SET frames, the rig as its own frames
 * (lean_link.h); the control side polls the status with LEAN_CMD_STATUS. */
#include "gp5_math.h"
#if GP5_BLOCK <= 32
#define LEAN_LOOP_HOT GP5_CODE_RAM          /* from flash the looper misses its fetch cache every block */
#define LEAN_LOOP_CMD GP5_FAST              /* once a footswitch: off the full code RAM, still off the flash */
#else   /* at 64 the code RAM is full: the looper stays in flash */
#define LEAN_LOOP_HOT __attribute__((noinline, optimize("Os")))
#endif
#include "../../audio/lean_looper.c"
#define LEAN_TUNER_HOT LEAN_LOOP_HOT
#include "../../audio/lean_tuner.c"
#define LEAN_METRO_HOT LEAN_LOOP_HOT
#include "../../audio/lean_metronome.c"
#include "../../rig/lean_rig.c"
#include <string.h>

#ifdef GP5_HOST
static uint32_t loop_words[LEAN_LOOP_BYTES / 4u];
#define LOOP_MEM ((uint8_t *)loop_words)
#else
#define LOOP_MEM ((uint8_t *)0x29000000u)    /* stock's looper RAM, gp50-looper-tuner.md §1 */
#endif

static lean_looper looper;
static lean_tuner tuner GP5_LARGE;
static lean_metro metro = { .bpm10 = 1200u, .beats = 4u };
static uint8_t tuner_on, tuner_mute, test_on;
static uint32_t test_n;

#ifndef GP5_LATE_LATCH            /* the latch takes this flash */
/* A plucked note every second, low E, A, D, G in turn: three harmonics of 0.3 V decaying, the same on the pedal and in
 * test/rig_emu.py, so a patch's output can be checked against the computer's without a guitar. */
static float test_input(void)
{
    static const float hz[4] = { 82.41f, 110.0f, 146.83f, 196.0f };
    uint32_t t = test_n % 44100u;
    float ph = 6.2831853f * hz[(test_n / 44100u) % 4u] * (float)t / 44100.0f;
    test_n++;
    return 0.25f * expf(-3.0f * (float)t / 44100.0f) * (sinf(ph) + 0.5f * sinf(2.0f * ph) + 0.25f * sinf(3.0f * ph));
}
#else                             /* white noise, the looper coder's worst case (every band gets bits), outputs silent */
#define test_input() ((float)(int32_t)(test_n = test_n * 1664525u + 1013904223u) * (0.25f / 2147483648.0f))
#define TEST_QUIET test_on
#endif
#ifndef TEST_QUIET
#define TEST_QUIET 0
#endif
static float in_peak, out_peak, input = 1.0f, input_to = 1.0f, volume = 1.0f, volume_to = 1.0f;

/* The end of the chain, after the global output level: a block gain that holds peaks at LIMIT_AT (down at once, up about
 * 6 dB/s once the block peak is a dB under it), then a cubic knee from -6 dBFS that meets the ceiling with zero slope,
 * so nothing hard-clips and a steady tone never sits in the knee. */
#define LIMIT_KNEE 0.5f
#define LIMIT_AT 0.75f
#define LIMIT_UP 1.001f
#define LIMIT_W (1.5f * (0.99f - LIMIT_KNEE))
static float limit_g = 1.0f, mix_peak;   /* mix_peak: before the limiter, at the global output level */
static uint32_t clips;                    /* samples past the old +-0.999 clamp, before the limiter */
static inline float soft_knee(float x)
{
    float a = __builtin_fabsf(x);
    if (a <= LIMIT_KNEE) return x;
    float u = (a - LIMIT_KNEE) * (1.0f / LIMIT_W);
    float y = u >= 1.0f ? 0.99f : LIMIT_KNEE + LIMIT_W * u * (1.0f - u * u * (1.0f / 3.0f));
    return x < 0.0f ? -y : y;
}

static __attribute__((cold)) void fw_init(void)
{
    lean_looper_init(&looper, LOOP_MEM, LEAN_LOOP_BYTES);
    lean_tuner_init(&tuner);
    rig_reset();
}

static uint32_t looper_last, looper_worst, fw_worst, link_seq, link_lag, link_wait, busy_worst, ovf_wait_worst, gap_worst;
static float dry[GP5_BLOCK];
static int ovf_on;
static uint32_t ovf_n, ovf_miss;
static float ovf_sent[LEAN_OVF_LAG + 1u][GP5_BLOCK], ovf_in_ms, ovf_out_ms;
static uint8_t ovf_late[LEAN_OVF_LAG + 1u];

/* At the start of the block, before its exchange: the guitar, and with slots on the control CPU the rig up to them,
 * whose block goes out in this exchange. */
static void fw_link_early(const int32_t *in, int32_t *out)
{
    float peak = in_peak, gi = input, istep = (input_to - input) * (1.0f / GP5_BLOCK);
    input = input_to;
    for (unsigned n = 0; n < GP5_BLOCK; n++) {
        gi += istep;
        dry[n] = gi * (test_on && !rig_hold ? test_input() : (float)in[n] * (1.0f / GP5_FULL_SCALE));
        float a = __builtin_fabsf(dry[n]);
        peak = a > peak ? a : peak;
    }
    in_peak = peak;
    /* out is the frame itself (link_overlap): it goes on the wire now when the placer's bound on the rig before the run
     * ends LEAN_TX_MARGIN bytes before the wire reaches the run's words and no slot there moves a knob, else after it;
     * a quiet block's always now: a setup there held its go so late that the next block's came before the control
     * CPU had re-armed, and that exchange was lost (Greenwood, SLO, Yngwie, 2026-12-17) */
    ovf_on = rig_ctl && !tuner_on;
    if (!ovf_on) return;
    int busy = rig_in(dry);
    if (run.quiet || (!busy && rig_early)) gp5_link_go();
    rig_slots(rig_ctl);
    memcpy(ovf_sent[++ovf_n % (LEAN_OVF_LAG + 1u)], run.x, sizeof run.x);
    /* past its worst and too late for the tail: the block goes untagged and plays the miss */
    ovf_late[ovf_n % (LEAN_OVF_LAG + 1u)] = !gp5_link_tx_open(LEAN_OVF_OUT, LEAN_TX_MARGIN);
    if (ovf_late[ovf_n % (LEAN_OVF_LAG + 1u)]) return;
    memcpy(out + LEAN_OVF_OUT + 1u, run.x, sizeof run.x);
    out[LEAN_OVF_OUT] = (int32_t)LEAN_OVF_TAG(ovf_n);
}

/* the run's answer to the block sent LEAN_OVF_LAG exchanges ago, or that block at the run's level (late or lost) */
static const float *ovf_answer(void)
{
    static float y[GP5_BLOCK];
    if (ovf_n <= LEAN_OVF_LAG) return memset(y, 0, sizeof y);      /* nothing sent yet */
    const float *u = ovf_sent[(ovf_n - LEAN_OVF_LAG) % (LEAN_OVF_LAG + 1u)];
    uint32_t t0 = GP5_CYCLE_COUNT();
    const int32_t *back = ovf_late[(ovf_n - LEAN_OVF_LAG) % (LEAN_OVF_LAG + 1u)] ? 0 : gp5_link_head(GP5_BLOCK, LEAN_OVF_TAG(ovf_n - LEAN_OVF_LAG));
    uint32_t t = GP5_CYCLE_COUNT() - t0;
    link_wait += t;
    ovf_wait_worst = t > ovf_wait_worst ? t : ovf_wait_worst;
    float in = 0.0f, out = 0.0f;
    if (back) memcpy(y, back, sizeof y);
    for (unsigned n = 0; n < GP5_BLOCK; n++) in += u[n] * u[n], out += y[n] * y[n];
    if (back) {
        ovf_in_ms += 0.1f * (in - ovf_in_ms), ovf_out_ms += 0.1f * (out - ovf_out_ms);
        if (rig_stale && ++rig_on_time >= 8u) rig_stale = 0;
        return y;
    }
    float g = ovf_in_ms > 1e-12f ? sqrtf(ovf_out_ms / ovf_in_ms) : 1.0f;
    for (unsigned n = 0; n < GP5_BLOCK; n++) y[n] = g * u[n];
    ovf_miss += !(run.quiet && hold_gain == 0.0f);       /* a muted block (a patch change's hold) plays none of it */
    rig_on_time = 0;
    return y;
}

/* the feed of the control CPU's hall (rig/lean_wet.c: the rig's output, or the signal at its place in it,
 * lean_rig.c rig_wet_at) goes out with the next exchange, its wet comes back in the one after and is added in the
 * block after that, LEAN_WET_LEAD samples after its feed: the dry signal untouched, no slot waiting on the wire */
static void fw_process(const int32_t *in, int32_t *out_left, int32_t *out_right)
{
    static float left[GP5_BLOCK], right[GP5_BLOCK];   /* off the 4 KB stack */
    uint32_t t0 = GP5_CYCLE_COUNT(), busy = GP5_CYCLES_LAST - link_wait;    /* the last block without its waits on the wire */
    float peak;
    (void)in;
    static uint32_t t_last;                         /* the time between two blocks' starts: past one block, held back */
    gap_worst = t0 - t_last > gap_worst ? t0 - t_last : gap_worst;
    t_last = t0;
    busy_worst = busy > busy_worst ? busy : busy_worst;
    link_wait = 0;
    if (tuner_on) {
        lean_tuner_process(&tuner, dry, GP5_BLOCK);
        for (unsigned n = 0; n < GP5_BLOCK; n++) left[n] = right[n] = tuner_mute ? 0.0f : dry[n];
    } else {
        if (!ovf_on) rig_front(dry);
        rig_back(ovf_on ? ovf_answer() : 0, left);
        GP5_MARK(GP5_BLK_RIG, GP5_CYCLE_COUNT());
        int32_t *to = gp5_link_out();
        to[0] = (int32_t)++link_seq;
        memcpy(to + 1, rig_wet_at < LEAN_SLOTS ? rig_wet_send : left, sizeof left);
        for (unsigned n = 0; rig_wet_at == LEAN_SLOTS && n < GP5_BLOCK; n++) {
            uint32_t w = (uint32_t)rig_wet_back[n];
            right[n] = left[n] + (float)(int16_t)(w >> 16) * (1.0f / LEAN_WET_Q);
            left[n] += (float)(int16_t)w * (1.0f / LEAN_WET_Q);
        }
        if (rig_wet_at < LEAN_SLOTS) memcpy(right, left, sizeof right);
        for (unsigned n = 0; n < GP5_BLOCK; n++) dry[n] = 0.5f * (left[n] + right[n]);
        uint32_t t1 = GP5_CYCLE_COUNT();
        GP5_MARK(GP5_BLK_LOOP0, t1);
        GP5_MARK(GP5_BLK_LOOPER, (looper.ring_head - looper.ring_tail) << 8);
        LOOP_NOTE(loop_steps = loop_bytes = 0);
        lean_looper_process(&looper, dry);         /* adds the loop to what was played */
        looper_last = GP5_CYCLE_COUNT() - t1;
        GP5_MARK(GP5_BLK_LOOP1, t1 + looper_last);
        GP5_MARK(GP5_BLK_LOOPER, gp5_blk[GP5_BLK_LOOPER] | looper.state | looper.closing << 4 | looper.seam_due << 5
                 | looper.pending << 6 | (looper.ring_head - looper.ring_tail) << 16 | (uint32_t)rig_hold << 24 | (link_lag & 0x7Fu) << 25);
        looper_worst = looper_last > looper_worst ? looper_last : looper_worst;
        for (unsigned n = 0; n < GP5_BLOCK; n++) {
            float loop = dry[n] - 0.5f * (left[n] + right[n]);
            left[n] += loop, right[n] += loop;
        }
        if (metro.on) lean_metro_process(&metro, left, right, GP5_BLOCK);
    }
    peak = out_peak;
    float g = volume, step = (volume_to - volume) * (1.0f / GP5_BLOCK), top = 0.0f;
    volume = volume_to;
    for (unsigned n = 0; n < GP5_BLOCK; n++) {
        g += step;
        left[n] *= g, right[n] *= g;
        float a = __builtin_fabsf(left[n]), b = __builtin_fabsf(right[n]);
        top = a > top ? a : top, top = b > top ? b : top;
        clips += (a > 0.999f) + (b > 0.999f);
    }
    mix_peak = top > mix_peak ? top : mix_peak;
    float lg = limit_g, lg_to = lg;
    if (top * lg > LIMIT_AT) lg_to = LIMIT_AT / top;
    else if (top * lg * LIMIT_UP < LIMIT_AT * 0.89f) lg_to = lg * LIMIT_UP < 1.0f ? lg * LIMIT_UP : 1.0f;
    float lstep = (lg_to - lg) * (1.0f / GP5_BLOCK);
    limit_g = lg_to;
    for (unsigned n = 0; n < GP5_BLOCK; n++) {
        lg += lstep;
        float l = soft_knee(lg * left[n]), r = soft_knee(lg * right[n]);
        float a = __builtin_fabsf(l);
        peak = a > peak ? a : peak;
        out_left[n] = (int32_t)(l * GP5_FULL_SCALE);
        out_right[n] = (int32_t)(r * GP5_FULL_SCALE);
    }
    out_peak = peak;
    uint32_t tw = GP5_CYCLE_COUNT(), t = tw - t0;
    fw_worst = t > fw_worst ? t : fw_worst;
    GP5_MARK(GP5_BLK_FW, tw);
    const int32_t *back = gp5_link_in();            /* the platform's wait for the exchange's end, here to be timed */
    link_wait += GP5_CYCLE_COUNT() - tw;
    int wet = !tuner_on && (uint32_t)back[LEAN_LINK_WORDS - 1u] == link_seq - LEAN_OVF_LAG - 1u;
    link_lag = wet ? LEAN_OVF_LAG + 2u : 0u;
    for (unsigned n = 0; n < GP5_BLOCK; n++) rig_wet_back[n] = wet ? back[LEAN_WET_BACK + n] : 0;
    GP5_MARK(GP5_BLK_LOOPMEM, (loop_bytes & 0xFFFFu) | (loop_steps < 255u ? loop_steps : 255u) << 16
                              | (link_wait >> 8 < 255u ? link_wait >> 8 : 255u) << 24);
}

LEAN_STATUS_RAM static void put_status(uint8_t *p, int reset)
{
    uint32_t w[LEAN_STATUS_WORDS];
    gp5_yield();
    w[LEAN_ST_LOOP] = (uint32_t)(looper.state | lean_looper_can_undo(&looper) << 8 | looper.undone << 9 | looper.rd << 10);
    w[LEAN_ST_POS] = looper.pos;
    w[LEAN_ST_LEN] = looper.len;
    w[LEAN_ST_REC] = looper.rec;
    w[LEAN_ST_CAP] = looper.cap;
    w[LEAN_ST_TUNER] = tuner_on ? (uint32_t)(tuner.hz * 1000.0f) : 0u;
    gp5_yield();
    gp5_hold();                                     /* the peaks and worsts read and reset with no block between */
    rig_status(w);
    w[LEAN_ST_IN_PEAK] = (uint32_t)(in_peak * 1e6f);
    w[LEAN_ST_OUT_PEAK] = (uint32_t)(out_peak * 1e6f);
    w[LEAN_ST_LOOPER_LAST] = looper_last;
    w[LEAN_ST_LOOPER_WORST] = looper_worst;
    w[LEAN_ST_FW_WORST] = fw_worst;
    w[LEAN_ST_LINK_LAG] = link_lag;
    w[LEAN_ST_MIX_PEAK] = (uint32_t)(mix_peak * 1e6f);
    w[LEAN_ST_CLIPS] = clips;
    w[LEAN_ST_OVF_MISS] = ovf_miss;
    w[LEAN_ST_BUSY_WORST] = busy_worst;
    w[LEAN_ST_OVF_WAIT_WORST] = ovf_wait_worst;
    w[LEAN_ST_GAP_WORST] = gap_worst;
    w[LEAN_ST_LATE_ARMED] = GP5_LATE_ARMED;
    in_peak = out_peak = mix_peak = 0.0f;
    clips = 0;
    if (reset) {
        rig_total_worst = looper_worst = fw_worst = busy_worst = ovf_wait_worst = gap_worst = 0;
        for (unsigned s = 0; s < LEAN_SLOTS; s++) rig[s].worst = 0;
    }
    gp5_release();
    gp5_yield();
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
    int held = cmd != LEAN_CMD_BLOB_DATA && cmd != LEAN_CMD_BLOB_END;   /* those two run long, on a slot not ready */
    if (held) gp5_hold();
    int rig = rig_command(cmd, payload, n);
    if (held) gp5_release();
    if (rig) { if (!rig_ack || tuner_on) rig_ack_send(); return 1; }   /* the tuner runs no rig: no block would answer */
    if (cmd != LEAN_CMD_SET || n < 10u) return 0;
    uint32_t id = (uint32_t)payload[4] | (uint32_t)payload[5] << 8, v = gp5_get32(payload + 6);
    if (id == LEAN_ID_LOOPER) { gp5_hold(); lean_looper_command(&looper, (int)v); gp5_release(); }
    else if (id == LEAN_ID_LOOP_LEVELS) { looper.rec_level = (float)(v & 255u) / 100.0f; looper.play_level = (float)(v >> 8) / 100.0f; }
    else if (id == LEAN_ID_TEMPO && v) metro.bpm10 = v;
    else if (id == LEAN_ID_METRO) { gp5_hold(); lean_metro_set(&metro, v); gp5_release(); }
    else if (id == LEAN_ID_TEST) { test_on = (uint8_t)v; test_n = 0; }
    else if (id == LEAN_ID_LEVEL) rig_level = (float)v / 128.0f;
    else if (id == LEAN_ID_PEDAL) pedal_gain = (float)v / (255.0f * 255.0f);   /* squared, about a volume pedal's taper */
    else if (id == LEAN_ID_VOLUME) memcpy(&volume_to, &v, 4);
    else if (id == LEAN_ID_INPUT) memcpy(&input_to, &v, 4);
    else if (id == LEAN_ID_TUNER) {
        if ((v & 1u) && !tuner_on) lean_tuner_init(&tuner);
        gp5_hold();
        tuner_on = (uint8_t)(v & 1u);
        tuner_mute = (uint8_t)((v >> 1) & 1u);
        gp5_release();
    }
    gp5_ack();
    return 1;
}
