/* DSP half of the lean firmware: the rig (rig/lean_rig.c), then the looper after it and the tuner on the dry input.
 * Looper, tuner and the test signal arrive as LEAN_CMD_SET frames, the rig as its own frames (lean_link.h); the
 * control side polls the status with LEAN_CMD_STATUS. */
#include "gp5_math.h"
#define LEAN_LOOP_HOT GP5_CODE_RAM          /* from flash the looper misses its fetch cache every block */
#include "../../audio/lean_looper.c"
#include "../../audio/lean_tuner.c"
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
static uint8_t tuner_on, tuner_mute, test_on;
static uint32_t test_n;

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

static void fw_init(void)
{
    lean_looper_init(&looper, LOOP_MEM, LEAN_LOOP_BYTES);
    lean_tuner_init(&tuner);
    rig_reset();
}

static uint32_t looper_last, looper_worst, fw_worst, link_seq, link_lag;
#ifdef GP5_LINK_PIPELINED
static float bench_dry[GP5_BLOCK];
static uint32_t bench_seq, bench_repeat, bench_skip;
#endif

/* the post-cab signal goes to the control CPU (rig/lean_wet.c); its delay and hall come back LEAN_WET_LEAD samples
 * later and are added here, the dry signal untouched */
static void fw_process(const int32_t *in, int32_t *out_left, int32_t *out_right)
{
    static float dry[GP5_BLOCK], left[GP5_BLOCK], right[GP5_BLOCK];   /* off the 4 KB stack */
    uint32_t t0 = GP5_CYCLE_COUNT();
    float peak = in_peak, gi = input, istep = (input_to - input) * (1.0f / GP5_BLOCK);
    input = input_to;
    for (unsigned n = 0; n < GP5_BLOCK; n++) {
        gi += istep;
#ifdef GP5_LINK_PIPELINED
        dry[n] = bench_dry[n];
#else
        dry[n] = gi * (test_on && !rig_hold ? test_input() : (float)in[n] * (1.0f / GP5_FULL_SCALE));
#endif
        float a = __builtin_fabsf(dry[n]);
        peak = a > peak ? a : peak;
    }
    in_peak = peak;
#ifdef GP5_LINK_PIPELINED
    if (1) {   /* bench: the control CPU's answer on the left (its series stage on an earlier block), this block dry on the right */
        const int32_t *back = gp5_link_in();
        uint32_t seq = (uint32_t)back[0];
        bench_repeat += seq == bench_seq, bench_skip += seq != bench_seq && seq != bench_seq + 1u, bench_seq = seq;
        link_lag = link_seq - seq;
        memcpy(left, back + 1, sizeof left);
        memcpy(right, dry, sizeof right);
        int32_t *to = gp5_link_out();
        to[GP5_BLOCK + 1u] = (int32_t)bench_repeat, to[GP5_BLOCK + 2u] = (int32_t)bench_skip, to[GP5_BLOCK + 3u] = (int32_t)link_lag;
    } else
#endif
    if (tuner_on && GP5_BLOCK == 64u) {
        lean_tuner_process(&tuner, dry);
        for (unsigned n = 0; n < GP5_BLOCK; n++) left[n] = right[n] = tuner_mute ? 0.0f : dry[n];
    } else {
        rig_process(dry, left);
        const int32_t *back = gp5_link_in();
        int32_t *to = gp5_link_out();
        to[0] = (int32_t)++link_seq;
        memcpy(to + 1, left, sizeof left);
        if (back[0]) link_lag = link_seq - (uint32_t)back[0];
        const float *wet = (const float *)(const void *)(back + 1);
        for (unsigned n = 0; n < GP5_BLOCK; n++) right[n] = left[n] + wet[GP5_BLOCK + n], left[n] += wet[n];
        for (unsigned n = 0; n < GP5_BLOCK; n++) dry[n] = 0.5f * (left[n] + right[n]);
        uint32_t t1 = GP5_CYCLE_COUNT();
        if (GP5_BLOCK == 64u) lean_looper_process(&looper, dry);   /* adds the loop to what was played (its codec: 64) */
        looper_last = GP5_CYCLE_COUNT() - t1;
        looper_worst = looper_last > looper_worst ? looper_last : looper_worst;
        for (unsigned n = 0; n < GP5_BLOCK; n++) {
            float loop = dry[n] - 0.5f * (left[n] + right[n]);
            left[n] += loop, right[n] += loop;
        }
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
    uint32_t t = GP5_CYCLE_COUNT() - t0;
    fw_worst = t > fw_worst ? t : fw_worst;
}

#ifdef GP5_LINK_PIPELINED
/* bench (build.py --bench pipe16): the block's input goes to the control CPU in the exchange starting it */
static void fw_link_early(const int32_t *in, int32_t *out)
{
    for (unsigned n = 0; n < GP5_BLOCK; n++)
        bench_dry[n] = input * (test_on ? test_input() : (float)in[n] * (1.0f / GP5_FULL_SCALE));
    out[0] = (int32_t)++link_seq;
    memcpy(out + 1, bench_dry, sizeof bench_dry);
}
#elif defined(GP5_LINK_EARLY)
static void fw_link_early(const int32_t *in, int32_t *out) { (void)in; (void)out; }   /* the words fw_process left */
#endif

static void put_status(uint8_t *p, int reset)
{
    uint32_t w[LEAN_STATUS_WORDS];
    w[LEAN_ST_LOOP] = (uint32_t)(looper.state | lean_looper_can_undo(&looper) << 8 | looper.undone << 9 | looper.rd << 10);
    w[LEAN_ST_POS] = looper.pos;
    w[LEAN_ST_LEN] = looper.len;
    w[LEAN_ST_REC] = looper.rec;
    w[LEAN_ST_CAP] = looper.cap;
    w[LEAN_ST_TUNER] = tuner_on ? (uint32_t)(tuner.hz * 1000.0f) : 0u;
    w[LEAN_ST_IN_PEAK] = (uint32_t)(in_peak * 1e6f);
    w[LEAN_ST_OUT_PEAK] = (uint32_t)(out_peak * 1e6f);
    rig_status(w);
    w[LEAN_ST_LOOPER_LAST] = looper_last;
    w[LEAN_ST_LOOPER_WORST] = looper_worst;
    w[LEAN_ST_FW_WORST] = fw_worst;
    w[LEAN_ST_LINK_LAG] = link_lag;
    w[LEAN_ST_MIX_PEAK] = (uint32_t)(mix_peak * 1e6f);
    w[LEAN_ST_CLIPS] = clips;
    in_peak = out_peak = mix_peak = 0.0f;
    clips = 0;
    if (reset) {
        rig_total_worst = looper_worst = fw_worst = 0;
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
    if (cmd != LEAN_CMD_SET || n < 10u) return 0;
    uint32_t id = (uint32_t)payload[4] | (uint32_t)payload[5] << 8, v = gp5_get32(payload + 6);
    if (id == LEAN_ID_LOOPER) lean_looper_command(&looper, (int)v);
    else if (id == LEAN_ID_LOOP_LEVELS) { looper.rec_level = (float)(v & 255u) / 100.0f; looper.play_level = (float)(v >> 8) / 100.0f; }
    else if (id == LEAN_ID_TEST) { test_on = (uint8_t)v; test_n = 0; }
    else if (id == LEAN_ID_LEVEL) rig_level = (float)v / 128.0f;
    else if (id == LEAN_ID_PEDAL) pedal_gain = (float)v / (255.0f * 255.0f);   /* squared, about a volume pedal's taper */
    else if (id == LEAN_ID_VOLUME) memcpy(&volume_to, &v, 4);
    else if (id == LEAN_ID_INPUT) memcpy(&input_to, &v, 4);
    else if (id == LEAN_ID_TUNER) {
        if ((v & 1u) && !tuner_on) lean_tuner_init(&tuner);
        tuner_on = (uint8_t)(v & 1u);
        tuner_mute = (uint8_t)((v >> 1) & 1u);
    }
    gp5_ack();
    return 1;
}
