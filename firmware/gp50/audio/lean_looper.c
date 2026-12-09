#include "lean_looper.h"
#include <math.h>
#include <string.h>

/* Blackman-windowed halfband, 31 taps: the odd offsets from the centre (the even ones are zero). */
static const float halfband[8] = { 0.313293731f, -0.0919167711f, 0.0424707263f, -0.0201720697f,
                                   0.00878991148f, -0.00322920203f, 0.000853993138f, -7.46437071e-05f };

/* the PQMF prototype's first half (Kaiser window, Lin & Vaidyanathan's method); the second half mirrors it */
static const float proto[24] = { -6.09124e-06f, -2.33675e-05f, -3.99602e-05f, -1.99161e-05f, 9.83503e-05f, 0.000378874f,
    0.000836572f, 0.00136947f, 0.00170731f, 0.00142188f, 3.7453e-05f, -0.0027526f, -0.0068086f, -0.0113045f, -0.0146485f,
    -0.0146668f, -0.00907712f, 0.00382948f, 0.0244844f, 0.0515565f, 0.0818982f, 0.111018f, 0.134009f, 0.146702f };
static float win[LEAN_LOOP_QMF], cos_a[4][8], cos_s[4][8], scales[64];

static uint8_t *base_block(const lean_looper *l, uint32_t i) { return l->mem + i * LEAN_LOOP_BLOCK_BYTES; }
static uint8_t *layer_block(const lean_looper *l, uint32_t i) { return base_block(l, l->half + i); }
/* A block of the loop memory into RAM. GP-50 0x29 reads return the byte one address lower (l->rd = 1), and a read at a
 * word's first byte returns the last byte of the word read before it: so in order, after a read of the byte before. */
static const uint8_t *fetch(const lean_looper *l, const uint8_t *p, uint8_t *to)
{
    const volatile uint8_t *v = p + l->rd;
    if (l->rd) (void)v[-1];
    for (unsigned k = 0; k < LEAN_LOOP_BLOCK_BYTES; k++) to[k] = v[k];
    return to;
}
static void store(uint8_t *p, const uint8_t *from)
{
    volatile uint8_t *v = p;
    for (unsigned k = 0; k < LEAN_LOOP_BLOCK_BYTES; k++) v[k] = from[k];
}
static int bit(const uint32_t *m, uint32_t i) { return (int)(m[i >> 5] >> (i & 31u)) & 1; }
static void set_bit(uint32_t *m, uint32_t i) { m[i >> 5] |= 1u << (i & 31u); }

#define BAND_N (LEAN_LOOP_N / 4u)
/* bits per band for the block, from the scales alone so the decoder gets the same: one bit a sample at a time to the
 * band with the most level left over its noise (6 dB a bit), the last partial step to its first samples */
LEAN_LOOP_HOT static void allocate(const uint8_t *sc, unsigned *bits)
{
    unsigned left = LEAN_LOOP_BLOCK_BYTES * 8u - 24u;
    bits[0] = bits[1] = bits[2] = bits[3] = 0;
    while (left) {
        int best = -1, top = -0x7FFFFFFF;
        for (int k = 0; k < 4; k++) {
            int v = (int)(sc[k] * BAND_N) - 4 * (int)bits[k];
            if (sc[k] && bits[k] < 12u * BAND_N && v > top) top = v, best = k;
        }
        if (best < 0) return;
        unsigned step = left < BAND_N ? left : BAND_N;
        bits[best] += step;
        left -= step;
    }
}

/* w bits a sample: w = 1 keeps the sign (+-scale / 2), more is midtread over +-scale */
static float step_of(unsigned w, float scale) { return w > 1u ? scale / (float)((1 << (w - 1u)) - 1) : scale; }
static float zero_of(unsigned w) { return w > 1u ? (float)((1 << (w - 1u)) - 1) : 0.5f; }

LEAN_LOOP_HOT static void encode(const float *x, uint8_t *to)
{
    uint8_t sc[4], b[LEAN_LOOP_BLOCK_BYTES] = { 0 }, *o = b;
    unsigned bits[4], have = 0;
    uint32_t acc = 0;
    for (unsigned k = 0; k < 4u; k++) {
        float peak = 0.0f;
        for (unsigned j = 0; j < BAND_N; j++) { float a = __builtin_fabsf(x[k * BAND_N + j]); peak = a > peak ? a : peak; }
        unsigned i = peak > 1e-6f;
        while (i && i < 63u && scales[i] < peak) i++;
        sc[k] = (uint8_t)i;
        acc |= i << have;
        for (have += 6u; have >= 8u; have -= 8u, acc >>= 8) *o++ = (uint8_t)acc;
    }
    allocate(sc, bits);
    for (unsigned k = 0; k < 4u; k++) {
        float inv = 0.0f, zero = 0.0f;
        for (unsigned j = 0, w = 0, top = 0; j < BAND_N; j++) {
            if (j == 0 || j == bits[k] % BAND_N) {
                w = bits[k] / BAND_N + (j < bits[k] % BAND_N);
                if (!w) break;
                inv = 1.0f / step_of(w, scales[sc[k]]), zero = zero_of(w), top = (1u << w) - 1u - (w > 1u);
            }
            float v = x[k * BAND_N + j] * inv + zero + 0.5f;
            unsigned q = v <= 0.0f ? 0u : (unsigned)v > top ? top : (unsigned)v;
            acc |= q << have;
            for (have += w; have >= 8u; have -= 8u, acc >>= 8) *o++ = (uint8_t)acc;
        }
    }
    if (have) *o = (uint8_t)acc;
    store(to, b);
}

LEAN_LOOP_HOT static void decode_add(const uint8_t *b, float *x)
{
    uint8_t sc[4];
    unsigned bits[4], have = 0;
    uint32_t acc = 0;
    for (unsigned k = 0; k < 4u; k++) {
        if (have < 6u) acc |= (uint32_t)*b++ << have, have += 8u;
        sc[k] = (uint8_t)(acc & 63u);
        acc >>= 6, have -= 6u;
    }
    allocate(sc, bits);
    for (unsigned k = 0; k < 4u; k++) {
        float step = 0.0f, off = 0.0f;
        for (unsigned j = 0, w = 0; j < BAND_N; j++) {
            if (j == 0 || j == bits[k] % BAND_N) {
                w = bits[k] / BAND_N + (j < bits[k] % BAND_N);
                if (!w) break;
                step = step_of(w, scales[sc[k]]), off = zero_of(w) * step;
            }
            for (; have < w; have += 8u) acc |= (uint32_t)*b++ << have;
            x[k * BAND_N + j] += (float)(acc & ((1u << w) - 1u)) * step - off;
            acc >>= w, have -= w;
        }
    }
}

LEAN_LOOP_HOT static void mix_into(const lean_looper *l, uint8_t *dst, const uint8_t *add)
{
    float x[LEAN_LOOP_N] = { 0 };
    uint8_t b[LEAN_LOOP_BLOCK_BYTES];
    decode_add(fetch(l, dst, b), x);
    decode_add(fetch(l, add, b), x);
    encode(x, dst);
}

/* 32 samples into 8 columns of the 4 bands (to[k * 8 + c]): the PQMF with its 8-periodic modulation folded */
LEAN_LOOP_HOT static void analysis(lean_looper *l, const float *in, float *to)
{
    float *h = l->ana_hist;
    memcpy(h + LEAN_LOOP_QMF - 1u, in, LEAN_LOOP_HOP * sizeof *h);
    for (unsigned c = 0; c < LEAN_LOOP_HOP / 4u; c++) {
        const float *t = h + LEAN_LOOP_QMF - 1u + 4u * c + 3u;
        float y[8];
#pragma GCC unroll 8
        for (unsigned i = 0; i < 8u; i++) {
            float s = 0.0f;
#pragma GCC unroll 6
            for (unsigned m = 0; m < LEAN_LOOP_QMF / 8u; m++) s += win[i + 8u * m] * t[-(int)(i + 8u * m)];
            y[i] = s;
        }
#pragma GCC unroll 4
        for (unsigned k = 0; k < 4u; k++) {
            float s = 0.0f;
#pragma GCC unroll 8
            for (unsigned i = 0; i < 8u; i++) s += cos_a[k][i] * y[i];
            to[k * LEAN_LOOP_COLS + c] = s;
        }
    }
    memmove(h, h + LEAN_LOOP_HOP, (LEAN_LOOP_QMF - 1u) * sizeof *h);
}

LEAN_LOOP_HOT static void synthesis(lean_looper *l, const float *from, float *out)   /* from[k * COLS + c] */
{
    float *a = l->syn_acc;
    for (unsigned c = 0; c < LEAN_LOOP_HOP / 4u; c++) {
        float y[8];
#pragma GCC unroll 8
        for (unsigned i = 0; i < 8u; i++) {
            float s = 0.0f;
#pragma GCC unroll 4
            for (unsigned k = 0; k < 4u; k++) s += cos_s[k][i] * from[k * LEAN_LOOP_COLS + c];
            y[i] = s;
        }
#pragma GCC unroll 48
        for (unsigned n = 0; n < LEAN_LOOP_QMF; n++) a[4u * c + n] += win[n] * y[n & 7u];
    }
    memcpy(out, a, LEAN_LOOP_HOP * sizeof *a);
    memmove(a, a + LEAN_LOOP_HOP, LEAN_LOOP_QMF * sizeof *a);
    memset(a + LEAN_LOOP_QMF, 0, LEAN_LOOP_HOP * sizeof *a);
}

void lean_looper_init(lean_looper *l, uint8_t *mem, uint32_t bytes)
{
    volatile uint8_t *v = mem;
    memset(l, 0, sizeof *l);
    for (unsigned j = 0; j < 16u; j++) v[j] = (uint8_t)(0xA5u ^ j * 37u);
    while (l->rd < 4u) {
        unsigned j = 0;
        while (j < 12u && v[j + l->rd] == (uint8_t)(0xA5u ^ j * 37u)) j++;
        if (j == 12u) break;
        l->rd++;
    }
    for (unsigned n = 0; n < LEAN_LOOP_QMF; n++)          /* the modulation's sign flip every 8 taps goes into the window */
        win[n] = proto[n < 24u ? n : 47u - n] * ((n >> 3) & 1u ? -2.0f : 2.0f);
    for (unsigned k = 0; k < 4u; k++)
        for (unsigned i = 0; i < 8u; i++) {
            float ph = (float)(2u * k + 1u) * 0.392699082f * ((float)i - 23.5f), q = k & 1u ? -0.785398163f : 0.785398163f;
            cos_a[k][i] = cosf(ph + q);
            cos_s[k][i] = 4.0f * cosf(ph - q);
        }
    for (unsigned i = 0; i < 64u; i++) scales[i] = exp2f((float)i * 0.25f - 15.0f);
    if (l->rd < 4u) l->cap = (bytes - LEAN_LOOP_RING * LEAN_LOOP_BLOCK_BYTES) / LEAN_LOOP_BLOCK_BYTES & ~63u;
    l->half = l->cap / 2u < 32u * LEAN_LOOP_WORDS ? l->cap / 2u : 32u * LEAN_LOOP_WORDS;
    l->mem = mem;
    l->ring = mem + l->cap * LEAN_LOOP_BLOCK_BYTES;
    l->rec_level = l->play_level = 1.0f;
}

float lean_looper_seconds(uint32_t blocks)
{
    return (float)blocks * (float)LEAN_LOOP_N / (float)LEAN_LOOP_RATE;
}

int lean_looper_can_undo(const lean_looper *l)
{
    return l->layered && l->has_layer;
}

enum { T_NONE, T_REC, T_CLOSE, T_OVERDUB, T_PUNCH_OUT, T_PLAY, T_STOP };

static void clear(lean_looper *l)
{
    l->state = LEAN_LOOP_EMPTY;
    l->len = l->pos = l->rec = 0;
    l->ring_head = l->ring_tail = l->ring_pending = 0;
    l->tent = T_NONE;
    l->closing = l->seam_due = l->pending = l->layered = l->has_layer = l->undone = l->phase = l->rphase = 0;
    memset(l->valid, 0, sizeof l->valid);
    memset(l->latest, 0, sizeof l->latest);
}

static void close_loop(lean_looper *l)
{
    l->len = l->rec + (l->rphase >= BAND_N / 2u);        /* to the nearest codec block */
    l->len += !l->len;
    l->pos = l->phase = 0;
    l->closing = 1;
}

static void drop_pending(lean_looper *l)
{
    l->ring_head = l->ring_pending;
    l->pending = 0;
}

static void toggle_undo(lean_looper *l)
{
    if (lean_looper_can_undo(l)) l->undone ^= 1u;
}

void lean_looper_command(lean_looper *l, int cmd)
{
    switch (cmd) {
    case LEAN_LOOP_A_PRESS:
        l->tent = T_NONE;
        switch (l->state) {
        case LEAN_LOOP_EMPTY: if (!l->cap) break; l->state = LEAN_LOOP_RECORDING; l->rec = l->rphase = 0; l->tent = T_REC; break;
        case LEAN_LOOP_RECORDING: close_loop(l); l->state = LEAN_LOOP_PLAYING; l->tent = T_CLOSE; break;
        case LEAN_LOOP_PLAYING:
            l->state = LEAN_LOOP_OVERDUB;
            memset(l->dub_b, 0, sizeof l->dub_b);
            l->pending = 1;
            l->ring_pending = l->ring_head;
            l->tent = T_OVERDUB;
            break;
        case LEAN_LOOP_OVERDUB: l->state = LEAN_LOOP_PLAYING; l->tent = T_PUNCH_OUT; break;
        case LEAN_LOOP_STOPPED: l->state = LEAN_LOOP_PLAYING; l->pos = l->phase = 0; l->tent = T_PLAY; break;
        }
        break;
    case LEAN_LOOP_B_PRESS:
        if (l->state == LEAN_LOOP_EMPTY || l->state == LEAN_LOOP_STOPPED) break;
        l->prev = l->state;
        if (l->state == LEAN_LOOP_RECORDING) close_loop(l);
        l->state = LEAN_LOOP_STOPPED;
        l->tent = T_STOP;
        break;
    case LEAN_LOOP_CANCEL:
        switch (l->tent) {
        case T_REC: clear(l); break;
        case T_CLOSE: l->state = LEAN_LOOP_RECORDING; l->len = 0; l->closing = 0; break;
        case T_OVERDUB: drop_pending(l); l->state = LEAN_LOOP_PLAYING; break;
        case T_PUNCH_OUT: l->state = LEAN_LOOP_OVERDUB; break;
        case T_PLAY: l->state = LEAN_LOOP_STOPPED; break;
        case T_STOP:
            l->state = l->prev;
            if (l->prev == LEAN_LOOP_RECORDING) { l->len = 0; l->closing = 0; }
            break;
        }
        l->tent = T_NONE;
        break;
    case LEAN_LOOP_COMMIT:
        if (l->closing) l->seam_due = 1;
        l->tent = T_NONE;
        break;
    case LEAN_LOOP_A_RELEASE:
        l->pending = 0;
        break;
    case LEAN_LOOP_A_HOLD:
        if (l->pending) { drop_pending(l); l->state = LEAN_LOOP_PLAYING; }
        if (l->state == LEAN_LOOP_PLAYING || l->state == LEAN_LOOP_STOPPED) toggle_undo(l);
        break;
    case LEAN_LOOP_B_HOLD:
        clear(l);
        break;
    }
}

/* One ring entry into the loop. The first entry of an overdub starts a new layer: an undone layer is dropped, the
 * kept one stays audible and is merged into the base block by block as the new layer overwrites it. */
LEAN_LOOP_HOT static void commit_entry(lean_looper *l)
{
    uint32_t slot = l->ring_tail % LEAN_LOOP_RING, i = l->ring_idx[slot] & 0x7FFFFFFFu;
    const uint8_t *in = l->ring + slot * LEAN_LOOP_BLOCK_BYTES;
    l->ring_tail++;
    if (i >= l->len) return;
    if (!l->layered) { mix_into(l, base_block(l, i), in); return; }
    if (l->ring_idx[slot] & 0x80000000u) {
        uint32_t words = (l->half + 31u) / 32u;
        for (uint32_t w = 0; w < words; w++) {
            if (l->undone) l->valid[w] &= ~l->latest[w];
            l->latest[w] = 0;
        }
        l->undone = 0;
        l->has_layer = 1;
    }
    if (bit(l->latest, i)) { mix_into(l, layer_block(l, i), in); return; }
    if (bit(l->valid, i)) mix_into(l, base_block(l, i), layer_block(l, i));
    uint8_t b[LEAN_LOOP_BLOCK_BYTES];
    store(layer_block(l, i), fetch(l, in, b));
    set_bit(l->valid, i);
    set_bit(l->latest, i);
}

LEAN_LOOP_HOT static void decimate(lean_looper *l, const float *in, float *out)
{
    float *h = l->dec_hist;
    for (unsigned n = 0; n < LEAN_LOOP_IO; n++) h[LEAN_LOOP_TAPS - 1u + n] = in[n] * l->rec_level;
    for (unsigned m = 0; m < LEAN_LOOP_HOP; m++) {
        const float *c = h + 2u * m + 15u;     /* centre tap of output m */
        float y = 0.5f * c[1];
        for (unsigned k = 0; k < 8u; k++) y += halfband[k] * (c[1 - (int)(2u * k + 1u)] + c[1 + 2u * k + 1u]);
        out[m] = y;
    }
    memmove(h, h + LEAN_LOOP_IO, (LEAN_LOOP_TAPS - 1u) * sizeof *h);
}

LEAN_LOOP_HOT static void interpolate(lean_looper *l, const float *in, float *out)
{
    float *h = l->int_hist;
    memcpy(h + 16u, in, LEAN_LOOP_HOP * sizeof *h);
    for (unsigned m = 0; m < LEAN_LOOP_HOP; m++) {
        const float *c = h + m + 8u;
        float y = 0.0f;
        for (unsigned k = 0; k < 8u; k++) y += halfband[k] * (c[-(int)k] + c[k + 1u]);
        out[2u * m] = 2.0f * y;
        out[2u * m + 1u] = c[1];
    }
    memmove(h, h + LEAN_LOOP_HOP, 16u * sizeof *h);
}

/* The block recorded past the loop end crossfaded into the loop's first block, in the band domain. */
LEAN_LOOP_HOT static void seam_step(lean_looper *l)
{
    float x[LEAN_LOOP_N] = { 0 };                           /* one buffer: the 4 KB stack */
    uint8_t buf[LEAN_LOOP_BLOCK_BYTES];
    decode_add(fetch(l, base_block(l, l->len), buf), x);
    for (unsigned n = 0; n < LEAN_LOOP_N; n++) x[n] *= (float)BAND_N / ((float)(n % BAND_N) + 0.5f) - 1.0f;
    decode_add(fetch(l, base_block(l, 0), buf), x);
    for (unsigned n = 0; n < LEAN_LOOP_N; n++) x[n] *= ((float)(n % BAND_N) + 0.5f) / (float)BAND_N;   /* head w + tail (1 - w) */
    encode(x, base_block(l, 0));
    l->layered = l->len <= l->half;
    l->closing = l->seam_due = 0;
}

LEAN_LOOP_HOT void lean_looper_process(lean_looper *l, float *io)
{
    float rec[LEAN_LOOP_HOP], play[LEAN_LOOP_HOP], up[64], cols[4u * LEAN_LOOP_COLS], from[4u * LEAN_LOOP_COLS];
    float target = l->state == LEAN_LOOP_PLAYING || l->state == LEAN_LOOP_OVERDUB ? 1.0f : 0.0f;
    int recording = (l->state == LEAN_LOOP_RECORDING || l->closing) && l->rec < l->cap;
    int heard = target > 0.0f || l->gain > 0.0f;
    if (heard)                                  /* not = { 0 }: the DSP's memset is a byte loop (an idle block's 645 slots) */
        for (unsigned n = 0; n < LEAN_LOOP_HOP; n += 4u) play[n] = play[n + 1u] = play[n + 2u] = play[n + 3u] = 0.0f;
    if (recording || l->state == LEAN_LOOP_OVERDUB) {
        decimate(l, io, rec);
        analysis(l, rec, cols);
    } else {
        for (unsigned n = 0; n < LEAN_LOOP_IO; n++) l->dec_hist[LEAN_LOOP_TAPS - 1u + n] = io[n] * l->rec_level;
        memmove(l->dec_hist, l->dec_hist + LEAN_LOOP_IO, (LEAN_LOOP_TAPS - 1u) * sizeof *l->dec_hist);
    }
    for (unsigned c = 0; recording && c < LEAN_LOOP_COLS; c++) {      /* rphase, phase: the codec block's column */
        for (unsigned k = 0; k < 4u; k++) l->rec_b[k * BAND_N + l->rphase] = cols[k * LEAN_LOOP_COLS + c];
        if (++l->rphase == BAND_N) {
            l->rphase = 0;
            encode(l->rec_b, base_block(l, l->rec++));
            if (l->state == LEAN_LOOP_RECORDING && l->rec + LEAN_LOOP_SEAM >= l->cap) {
                close_loop(l);
                l->state = LEAN_LOOP_PLAYING;
                l->seam_due = 1;
            }
        }
    }
    for (unsigned c = 0; l->len && l->state != LEAN_LOOP_RECORDING && c < LEAN_LOOP_COLS; c++) {
        if (heard) {
            if (!l->phase) {
                uint8_t b[LEAN_LOOP_BLOCK_BYTES];
                memset(l->play_b, 0, sizeof l->play_b);
                decode_add(fetch(l, base_block(l, l->pos), b), l->play_b);
                if (l->layered && bit(l->valid, l->pos) && !(l->undone && bit(l->latest, l->pos)))
                    decode_add(fetch(l, layer_block(l, l->pos), b), l->play_b);
            }
            for (unsigned k = 0; k < 4u; k++) from[k * LEAN_LOOP_COLS + c] = l->play_b[k * BAND_N + l->phase];
        }
        if (l->state == LEAN_LOOP_OVERDUB)
            for (unsigned k = 0; k < 4u; k++) l->dub_b[k * BAND_N + l->phase] = cols[k * LEAN_LOOP_COLS + c];
        if (++l->phase == BAND_N) {
            l->phase = 0;
            if (l->state == LEAN_LOOP_OVERDUB && l->ring_head - l->ring_tail < LEAN_LOOP_RING) {
                uint32_t slot = l->ring_head % LEAN_LOOP_RING;
                encode(l->dub_b, l->ring + slot * LEAN_LOOP_BLOCK_BYTES);
                l->ring_idx[slot] = l->pos | (l->ring_head == l->ring_pending ? 0x80000000u : 0u);
                l->ring_head++;
            }
            l->pos = l->pos + 1u < l->len ? l->pos + 1u : 0u;
        }
        if (heard && c == LEAN_LOOP_COLS - 1u) synthesis(l, from, play);
    }
    if (l->phase >= BAND_N / 2u && (l->phase - BAND_N / 2u) % 8u < LEAN_LOOP_COLS && l->ring_tail != (l->pending ? l->ring_pending : l->ring_head)) commit_entry(l);   /* off the decode and encode blocks */
    if (l->seam_due && l->rec >= l->len + LEAN_LOOP_SEAM) seam_step(l);
    if (!heard) return;
    interpolate(l, play, up);
    for (unsigned n = 0; n < LEAN_LOOP_IO; n++) {
        if (l->gain != target) {
            l->gain += l->gain < target ? 1.0f / 441.0f : -1.0f / 441.0f;
            if (l->gain < 0.0f || l->gain > 1.0f) l->gain = target;
        }
        io[n] += up[n] * l->gain * l->play_level;
    }
}
