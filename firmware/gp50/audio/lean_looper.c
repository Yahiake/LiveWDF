#include "lean_looper.h"
#include <string.h>

/* Blackman-windowed halfband, 31 taps: the odd offsets from the centre (the even ones are zero). */
static const float halfband[8] = { 0.313293731f, -0.0919167711f, 0.0424707263f, -0.0201720697f,
                                   0.00878991148f, -0.00322920203f, 0.000853993138f, -7.46437071e-05f };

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
static int bit(const uint32_t *m, uint32_t i) { return (int)(m[i >> 5] >> (i & 31u)) & 1; }
static void set_bit(uint32_t *m, uint32_t i) { m[i >> 5] |= 1u << (i & 31u); }

#define QMAX ((1 << (LEAN_LOOP_BITS - 1u)) - 1)
#define MASK ((1u << LEAN_LOOP_BITS) - 1u)

LEAN_LOOP_HOT static void encode(const float *x, uint8_t *b)
{
    float peak = 0.0f, scale;
    unsigned s = 0, have = 0;
    uint32_t acc = 0;
    for (unsigned n = 0; n < LEAN_LOOP_N; n++) {
        float a = x[n] < 0.0f ? -x[n] : x[n];
        if (a > peak) peak = a;
    }
    while (s < 15u && peak * (float)(2u << s) <= 1.0f) s++;
    scale = (float)QMAX * (float)(1u << s);
    *b++ = (uint8_t)s;
    for (unsigned n = 0; n < LEAN_LOOP_N; n++) {
        float v = x[n] * scale;
        int q = (int)(v + (v >= 0.0f ? 0.5f : -0.5f));
        acc |= ((unsigned)(q > QMAX ? QMAX : q < -QMAX ? -QMAX : q) & MASK) << have;
        for (have += LEAN_LOOP_BITS; have >= 8u; have -= 8u, acc >>= 8) *b++ = (uint8_t)acc;
    }
}

LEAN_LOOP_HOT static void decode_add(const uint8_t *b, float *x)
{
    float inv = 1.0f / ((float)QMAX * (float)(1u << (*b++ & 15u)));
    unsigned have = 0;
    uint32_t acc = 0;
    for (unsigned n = 0; n < LEAN_LOOP_N; n++) {
        for (; have < LEAN_LOOP_BITS; have += 8u) acc |= (uint32_t)*b++ << have;
        unsigned u = acc & MASK;
        acc >>= LEAN_LOOP_BITS;
        have -= LEAN_LOOP_BITS;
        x[n] += (float)((int)(u ^ (MASK + 1u) / 2u) - (int)((MASK + 1u) / 2u)) * inv;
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
    l->closing = l->seam_due = l->seam_b = l->pending = l->layered = l->has_layer = l->undone = 0;
    memset(l->valid, 0, sizeof l->valid);
    memset(l->latest, 0, sizeof l->latest);
}

static void close_loop(lean_looper *l)
{
    l->len = l->rec ? l->rec : 1u;
    l->pos = 0;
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
        case LEAN_LOOP_EMPTY: if (!l->cap) break; l->state = LEAN_LOOP_RECORDING; l->rec = 0; l->tent = T_REC; break;
        case LEAN_LOOP_RECORDING: close_loop(l); l->state = LEAN_LOOP_PLAYING; l->tent = T_CLOSE; break;
        case LEAN_LOOP_PLAYING:
            l->state = LEAN_LOOP_OVERDUB;
            l->pending = 1;
            l->ring_pending = l->ring_head;
            l->tent = T_OVERDUB;
            break;
        case LEAN_LOOP_OVERDUB: l->state = LEAN_LOOP_PLAYING; l->tent = T_PUNCH_OUT; break;
        case LEAN_LOOP_STOPPED: l->state = LEAN_LOOP_PLAYING; l->pos = 0; l->tent = T_PLAY; break;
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
    memcpy(layer_block(l, i), fetch(l, in, b), LEAN_LOOP_BLOCK_BYTES);
    set_bit(l->valid, i);
    set_bit(l->latest, i);
}

LEAN_LOOP_HOT static void decimate(lean_looper *l, const float *in, float *out)
{
    float *h = l->dec_hist;
    for (unsigned n = 0; n < 64u; n++) h[LEAN_LOOP_TAPS - 1u + n] = in[n] * l->rec_level;
    for (unsigned m = 0; m < LEAN_LOOP_N; m++) {
        const float *c = h + 2u * m + 15u;     /* centre tap of output m */
        float y = 0.5f * c[1];
        for (unsigned k = 0; k < 8u; k++) y += halfband[k] * (c[1 - (int)(2u * k + 1u)] + c[1 + 2u * k + 1u]);
        out[m] = y;
    }
    memmove(h, h + 64, (LEAN_LOOP_TAPS - 1u) * sizeof *h);
}

LEAN_LOOP_HOT static void interpolate(lean_looper *l, const float *in, float *out)
{
    float *h = l->int_hist;
    memcpy(h + 16u, in, LEAN_LOOP_N * sizeof *h);
    for (unsigned m = 0; m < LEAN_LOOP_N; m++) {
        const float *c = h + m + 8u;
        float y = 0.0f;
        for (unsigned k = 0; k < 8u; k++) y += halfband[k] * (c[-(int)k] + c[k + 1u]);
        out[2u * m] = 2.0f * y;
        out[2u * m + 1u] = c[1];
    }
    memmove(h, h + LEAN_LOOP_N, 16u * sizeof *h);
}

/* One seam block per call: the tail recorded past the loop end crossfaded into the loop's start. */
LEAN_LOOP_HOT static void seam_step(lean_looper *l)
{
    float head[LEAN_LOOP_N] = { 0 }, tail[LEAN_LOOP_N] = { 0 };
    uint8_t buf[LEAN_LOOP_BLOCK_BYTES];
    uint32_t b = l->seam_b++;
    decode_add(fetch(l, base_block(l, b), buf), head);
    decode_add(fetch(l, base_block(l, l->len + b), buf), tail);
    for (unsigned n = 0; n < LEAN_LOOP_N; n++) {
        float w = (float)(b * LEAN_LOOP_N + n) / (float)(LEAN_LOOP_SEAM * LEAN_LOOP_N);
        head[n] = head[n] * w + tail[n] * (1.0f - w);
    }
    encode(head, base_block(l, b));
    if (l->seam_b < LEAN_LOOP_SEAM && l->seam_b < l->len) return;
    l->layered = l->len <= l->half;
    l->closing = l->seam_due = l->seam_b = 0;
}

LEAN_LOOP_HOT void lean_looper_process(lean_looper *l, float *io)
{
    float rec[LEAN_LOOP_N], play[LEAN_LOOP_N], up[64];
    float target = l->state == LEAN_LOOP_PLAYING || l->state == LEAN_LOOP_OVERDUB ? 1.0f : 0.0f;
    int recording = (l->state == LEAN_LOOP_RECORDING || l->closing) && l->rec < l->cap;
    int heard = target > 0.0f || l->gain > 0.0f;
    if (heard)                                  /* not = { 0 }: the DSP's memset is a byte loop (an idle block's 645 slots) */
        for (unsigned n = 0; n < LEAN_LOOP_N; n += 4u) play[n] = play[n + 1u] = play[n + 2u] = play[n + 3u] = 0.0f;
    if (recording || l->state == LEAN_LOOP_OVERDUB) decimate(l, io, rec);
    else for (unsigned n = 0; n < LEAN_LOOP_TAPS - 1u; n++) l->dec_hist[n] = io[64u - (LEAN_LOOP_TAPS - 1u) + n] * l->rec_level;
    if (recording) {
        encode(rec, base_block(l, l->rec++));
        if (l->state == LEAN_LOOP_RECORDING && l->rec + LEAN_LOOP_SEAM >= l->cap) {
            close_loop(l);
            l->state = LEAN_LOOP_PLAYING;
            l->seam_due = 1;
        }
    }
    if (l->len && l->state != LEAN_LOOP_RECORDING) {
        if (heard) {
            uint8_t b[LEAN_LOOP_BLOCK_BYTES];
            decode_add(fetch(l, base_block(l, l->pos), b), play);
            if (l->layered && bit(l->valid, l->pos) && !(l->undone && bit(l->latest, l->pos)))
                decode_add(fetch(l, layer_block(l, l->pos), b), play);
        }
        if (l->state == LEAN_LOOP_OVERDUB && l->ring_head - l->ring_tail < LEAN_LOOP_RING) {
            uint32_t slot = l->ring_head % LEAN_LOOP_RING;
            encode(rec, l->ring + slot * LEAN_LOOP_BLOCK_BYTES);
            l->ring_idx[slot] = l->pos | (l->ring_head == l->ring_pending ? 0x80000000u : 0u);
            l->ring_head++;
        }
        l->pos = l->pos + 1u < l->len ? l->pos + 1u : 0u;
    }
    uint32_t end = l->pending ? l->ring_pending : l->ring_head;
    for (unsigned k = end - l->ring_tail > 1u ? LEAN_LOOP_DRAIN : 1u; k && l->ring_tail != end; k--) commit_entry(l);
    if (l->seam_due && l->rec >= l->len + LEAN_LOOP_SEAM) seam_step(l);
    if (!heard) return;
    interpolate(l, play, up);
    for (unsigned n = 0; n < 64u; n++) {
        if (l->gain != target) {
            l->gain += l->gain < target ? 1.0f / 441.0f : -1.0f / 441.0f;
            if (l->gain < 0.0f || l->gain > 1.0f) l->gain = target;
        }
        io[n] += up[n] * l->gain * l->play_level;
    }
}
