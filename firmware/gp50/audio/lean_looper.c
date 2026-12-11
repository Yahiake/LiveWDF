#include "lean_looper.h"
#include <string.h>

/* 2:1 polyphase allpass halfband, de Soras' hiir (Valenzuela & Constantinides), 4 coefficients for a 0.06 transition:
 * flat to 10.5 kHz, 57 dB down from 13.7 kHz; two first-order allpass sections a path */
static const float halfband[4] = { 0.109106042f, 0.361632582f, 0.63347722f, 0.877443419f };

#ifdef GP5_LATE_LATCH
static uint32_t loop_steps, loop_bytes;            /* groups coded and loop-memory bytes, for the late-block latch */
#define LOOP_NOTE(x) (x)
#else
#define LOOP_NOTE(x) ((void)0)
#endif

#define GROUPS (LEAN_LOOP_N / LEAN_LOOP_G)
#define RING_CHUNK (2u * LEAN_LOOP_N)
#define SCALE 4096.0f                     /* code units a full-scale sample: 18 dB over it fits in 16 bits */
enum { C_PLAY, C_REC, C_OLD, C_NEW, C_HEAD, C_TAIL, C_FADE };
#define M_REC 1u
#define M_DUB 2u
#define M_PLAY 4u

/* n words of the loop memory. GP-50 0x29 reads come one byte late (l->rd = 1): an aligned word read returns the last
 * byte of the word read before it, then its own first three. So read in order, one word more. */
LEAN_LOOP_HOT static void loop_get(const lean_looper *l, uint32_t at, uint32_t *to, unsigned n)
{
    const volatile uint32_t *v = (const volatile uint32_t *)(l->mem + at);
    LOOP_NOTE(loop_bytes += 4u * n);
    if (!l->rd) {
        for (unsigned k = 0; k < n; k++) to[k] = v[k];
        return;
    }
    uint32_t a = v[0];
    for (unsigned k = 0; k < n; k++) {
        uint32_t b = v[k + 1u];
        to[k] = a >> 8 | b << 24;
        a = b;
    }
}

LEAN_LOOP_HOT static void loop_put(const lean_looper *l, uint32_t at, const uint32_t *from, unsigned n)
{
    volatile uint32_t *v = (volatile uint32_t *)(l->mem + at);
    LOOP_NOTE(loop_bytes += 4u * n);
    for (unsigned k = 0; k < n; k++) v[k] = from[k];
}

static inline __attribute__((always_inline)) int32_t loop_sat16(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : v;
}

static inline __attribute__((always_inline)) int32_t loop_round(float x)   /* to nearest, |x| < 2^22 */
{
    union { float f; int32_t i; } u = { x + 12582912.0f };
    return u.i - 0x4B400000;
}

#if defined(__ARM_FEATURE_SAT)
#include <arm_acle.h>
#define SAT(x, bits) __ssat(x, bits)
#else
#define SAT(x, bits) ((x) < -(1 << ((bits) - 1)) ? -(1 << ((bits) - 1)) : (x) >= 1 << ((bits) - 1) ? (1 << ((bits) - 1)) - 1 : (x))
#endif

/* Block-scaled DPCM (SNES BRR, NICAM's near-instantaneous companding): each sample a 4-bit step from a prediction, a
 * group's steps scaled by one shift, so its error follows its own loudness. The prediction is the last sample, or the
 * last slope carried on where that leaves the group a smaller residual (BRR's filter choice, two of its four). A chunk:
 * its first sample and the groups' filter bits, their shifts (4 bits each), then 8 B a group. st: those two words and
 * the last two samples; a chunk is read and written from its first group on. */
LEAN_LOOP_HOT static void dpcm_read(const lean_looper *l, uint32_t at, unsigned g, int32_t *restrict x, uint32_t *st)
{
    uint32_t w[2];
    LOOP_NOTE(loop_steps++);
    if (!g) loop_get(l, at, st, 2), st[2] = st[3] = (uint32_t)(int16_t)st[0];
    loop_get(l, at + 8u + 8u * g, w, 2);
    int32_t p1 = (int32_t)st[2], p2 = (int32_t)st[3], sh = (int32_t)(st[1] >> 4u * g & 15u);
    int32_t f = -(int32_t)(st[0] >> (16u + g) & 1u);
    for (unsigned j = 0; j < 2u; j++)
#pragma GCC unroll 8
        for (unsigned k = 0; k < 8u; k++) {
            int32_t y = SAT(p1 + ((p1 - p2) & f) + ((int32_t)(w[j] << (28u - 4u * k)) >> 28) * (1 << sh), 16);
            p2 = p1, p1 = y, x[8u * j + k] = y;
        }
    st[2] = (uint32_t)p1, st[3] = (uint32_t)p2;
}

LEAN_LOOP_HOT static void dpcm_write(const lean_looper *l, uint32_t at, unsigned g, const int32_t *restrict x, uint32_t *st)
{
    uint32_t w[2] = { 0, 0 }, r1 = 0, r2 = 0;
    LOOP_NOTE(loop_steps++);
    if (!g) st[2] = st[3] = (uint32_t)SAT(x[0], 16), st[0] = st[2] & 0xFFFFu;
    int32_t p1 = (int32_t)st[2], p2 = (int32_t)st[3], a = p1, d = p1 - p2;
#pragma GCC unroll 16
    for (unsigned k = 0; k < LEAN_LOOP_G; k++) {
        int32_t e = x[k] - a, e2 = e - d;
        r1 |= (uint32_t)(e ^ e >> 31), r2 |= (uint32_t)(e2 ^ e2 >> 31);
        a = x[k], d = e;
    }
    int32_t s1 = r1 >> 3 ? 32 - __builtin_clz(r1 >> 3) : 0, s2 = r2 >> 3 ? 32 - __builtin_clz(r2 >> 3) : 0;
    int32_t f = -(s2 < s1), sh = s2 < s1 ? s2 : s1, half = 1 << sh >> 1;
    st[0] = (st[0] & ~(1u << (16u + g))) | (uint32_t)(f & 1) << (16u + g);
    st[1] = (st[1] & ~(15u << 4u * g)) | (uint32_t)sh << 4u * g;
    loop_put(l, at, st, 2);
    for (unsigned j = 0; j < 2u; j++)
#pragma GCC unroll 8
        for (unsigned k = 0; k < 8u; k++) {
            int32_t pr = p1 + ((p1 - p2) & f), q = SAT((x[8u * j + k] - pr + half) >> sh, 4);
            p2 = p1, p1 = SAT(pr + q * (1 << sh), 16);
            w[j] |= ((uint32_t)q & 15u) << 4u * k;
        }
    loop_put(l, at + 8u + 8u * g, w, 2);
    st[2] = (uint32_t)p1, st[3] = (uint32_t)p2;
}

static int loop_bit(const uint32_t *m, uint32_t i) { return (int)(m[i >> 5] >> (i & 31u)) & 1; }

static uint32_t chunk_at(const lean_looper *l, uint32_t copy, uint32_t i)
{
    return ((copy ? l->half : 0u) + i) * LEAN_LOOP_CHUNK;
}

static uint32_t ring_at(const lean_looper *l, uint32_t entry, unsigned g)
{
    return l->cap * LEAN_LOOP_CHUNK + entry % LEAN_LOOP_RING * RING_CHUNK + g * 2u * LEAN_LOOP_G;
}

static uint32_t playing_copy(const lean_looper *l, uint32_t i)
{
    return l->layered && (loop_bit(l->cur, i) ^ (l->undone & loop_bit(l->latest, i)));
}

__attribute__((cold)) void lean_looper_init(lean_looper *l, uint8_t *mem, uint32_t bytes)
{
    static const uint32_t probe[4] = { 0x33221100u, 0x77665544u, 0xBBAA9988u, 0xFFEEDDCCu };
    uint32_t got[3];
    memset(l, 0, sizeof *l);
    l->mem = mem;
    loop_put(l, 0, probe, 4);
    for (; l->rd < 2u; l->rd++) {
        loop_get(l, 0, got, 3);
        if (got[0] == probe[0] && got[1] == probe[1] && got[2] == probe[2]) break;
    }
    if (l->rd < 2u) l->cap = (bytes - LEAN_LOOP_RING * RING_CHUNK) / LEAN_LOOP_CHUNK & ~63u;
    l->half = l->cap / 2u < 32u * LEAN_LOOP_WORDS ? l->cap / 2u : 32u * LEAN_LOOP_WORDS;
    l->rec_level = l->play_level = 1.0f;
    l->seam = GROUPS;
}

float lean_looper_seconds(uint32_t chunks)
{
    return (float)chunks * (float)LEAN_LOOP_N / (float)LEAN_LOOP_RATE;
}

int lean_looper_can_undo(const lean_looper *l)
{
    return l->layered && l->has_layer;
}

enum { T_NONE, T_REC, T_CLOSE, T_OVERDUB, T_PUNCH_OUT, T_PLAY, T_UNDO = 8 };

static void clear(lean_looper *l)
{
    l->state = LEAN_LOOP_EMPTY;
    l->len = l->pos = l->rec = 0;
    l->ring_head = l->ring_tail = l->ring_pending = 0;
    l->tent = T_NONE;
    l->closing = l->seam_due = l->pending = l->layered = l->has_layer = l->undone = l->phase = l->rphase = 0;
    l->clk = l->mode = l->dub_open = l->commit_g = 0;
    l->seam = GROUPS;
    for (unsigned w = 0; w < LEAN_LOOP_WORDS; w++) l->cur[w] = l->latest[w] = 0;
}

static void close_loop(lean_looper *l)
{
    l->len = l->rec + (l->rphase >= GROUPS / 2u);        /* to the nearest chunk */
    l->len += !l->len;
    l->pos = l->phase = 0;
    l->closing = 1;
}

/* the open ring entry ends before group g1 of its chunk; the first entry of an overdub carries the new-layer flag */
static void close_entry(lean_looper *l, unsigned g1)
{
    l->ring_idx[l->ring_head % LEAN_LOOP_RING] = l->pos | (uint32_t)l->dub_g0 << 24 | (uint32_t)g1 << 27
                                                 | (uint32_t)(l->ring_head == l->ring_pending) << 31;
    l->ring_head++;
    l->dub_open = 0;
}

static void drop_pending(lean_looper *l)
{
    l->ring_head = l->ring_pending;
    l->pending = l->dub_open = 0;
}

/* the newest overdub has not reached the loop yet: the ring holds all of it */
static int dub_in_ring(const lean_looper *l)
{
    return (l->dub_open || l->ring_head != l->ring_pending)
           && (l->ring_tail == l->ring_pending ? !l->commit_g && !l->wipe : (int32_t)(l->ring_pending - l->ring_tail) > 0);
}

LEAN_LOOP_CMD void lean_looper_command(lean_looper *l, int cmd)
{
    switch (cmd) {
    case LEAN_LOOP_A_PRESS:
        l->tent = T_NONE;
        switch (l->state) {
        case LEAN_LOOP_EMPTY: if (!l->cap) break; l->state = LEAN_LOOP_RECORDING; l->rec = l->rphase = 0; l->tent = T_REC; break;
        case LEAN_LOOP_RECORDING: close_loop(l); l->state = LEAN_LOOP_PLAYING; l->tent = T_CLOSE; break;
        case LEAN_LOOP_PLAYING:
            if (l->dub_open) close_entry(l, l->phase);
            l->state = LEAN_LOOP_OVERDUB;
            l->pending = 1;
            l->ring_pending = l->ring_head;
            l->tent = T_OVERDUB;
            break;
        case LEAN_LOOP_OVERDUB: l->state = LEAN_LOOP_PLAYING; l->tent = T_PUNCH_OUT; break;
        case LEAN_LOOP_STOPPED: l->state = LEAN_LOOP_PLAYING; l->pos = l->phase = 0; l->tent = T_PLAY; break;
        }
        break;
    case LEAN_LOOP_B_PRESS:
        l->tent = T_NONE;
        if (l->state == LEAN_LOOP_OVERDUB) { l->state = LEAN_LOOP_PLAYING; l->tent = T_PUNCH_OUT; }
        if (dub_in_ring(l)) {       /* undone by dropping it: an undo now would act on the layer before it */
            drop_pending(l);
            l->tent = T_NONE;
        } else if ((l->state == LEAN_LOOP_PLAYING || l->state == LEAN_LOOP_STOPPED) && lean_looper_can_undo(l)) {
            l->undone ^= 1u;
            l->tent |= T_UNDO;
        }
        break;
    case LEAN_LOOP_CANCEL:
        l->undone ^= (uint8_t)(l->tent >> 3);
        switch (l->tent & 7u) {
        case T_REC: clear(l); break;
        case T_CLOSE: l->state = LEAN_LOOP_RECORDING; l->len = 0; l->closing = 0; break;
        case T_OVERDUB: drop_pending(l); l->state = LEAN_LOOP_PLAYING; break;
        case T_PUNCH_OUT: l->state = LEAN_LOOP_OVERDUB; break;
        case T_PLAY: l->state = LEAN_LOOP_STOPPED; break;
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
        if (l->pending) drop_pending(l);
        if (l->state == LEAN_LOOP_RECORDING) { close_loop(l); l->seam_due = 1; }
        if (l->state != LEAN_LOOP_EMPTY) l->state = LEAN_LOOP_STOPPED;
        break;
    case LEAN_LOOP_B_HOLD:
        clear(l);
        break;
    }
}

/* One group of the ring's oldest entry added into the loop. The first entry of an overdub starts a new layer: an undone
 * one is dropped. A chunk the layer has not touched yet goes to the copy that is not playing, which keeps the playing
 * one as the undo; its other groups are copied along, and the chunk switches copies after its last group. */
LEAN_LOOP_HOT static void commit_group(lean_looper *l)
{
    uint32_t e = l->ring_idx[l->ring_tail % LEAN_LOOP_RING], i = e & 0xFFFFFFu, g = l->commit_g, g0 = e >> 24 & 7u;
    if (e >> 31) {      /* the bitmaps 64 words a call, in calls of their own: no block carries a long loop's */
        unsigned n = l->wipe, end = l->layered ? (l->len + 31u) / 32u : 0u;
        for (; n < end && n < l->wipe + 64u; n++) {
            l->cur[n] ^= l->latest[n] & -(uint32_t)l->undone;
            l->latest[n] = 0;
        }
        if (l->wipe < end) { l->wipe = (uint8_t)(l->wipe + 64u); return; }
        l->wipe = l->undone = 0;
        l->has_layer = l->layered;
        l->ring_idx[l->ring_tail % LEAN_LOOP_RING] = e & 0x7FFFFFFFu;
    }
    uint32_t c = l->layered && loop_bit(l->cur, i), first = l->layered && !loop_bit(l->latest, i);
    int dub = g >= g0 && g < (e >> 27 & 15u);
    if (i < l->len) {
        int32_t x[LEAN_LOOP_G];
        uint32_t d[LEAN_LOOP_G / 2u];
        if (g == g0 && !first)
            for (unsigned k = 0; k < 4u; k++) l->coder[C_NEW][k] = l->coder[C_OLD][k];
        dpcm_read(l, chunk_at(l, c, i), g, x, l->coder[C_OLD]);
        if (dub) {
            loop_get(l, ring_at(l, l->ring_tail, g), d, LEAN_LOOP_G / 2u);
            for (unsigned k = 0; k < LEAN_LOOP_G / 2u; k++) x[2u * k] += (int16_t)d[k], x[2u * k + 1u] += (int32_t)d[k] >> 16;
        }
        if (first || g >= g0)       /* each step builds on the one before: coded again to the chunk's end */
            dpcm_write(l, chunk_at(l, c ^ first, i), g, x, l->coder[C_NEW]);
        if (first && g == GROUPS - 1u) {
            l->cur[i >> 5] ^= 1u << (i & 31u);
            l->latest[i >> 5] |= 1u << (i & 31u);
        }
    }
    if (++l->commit_g == GROUPS) l->commit_g = 0, l->ring_tail++;
}

/* One group of the chunk recorded past the loop end crossfaded into the loop's first chunk, tail out and head in. */
LEAN_LOOP_HOT static void seam_group(lean_looper *l)
{
    int32_t head[LEAN_LOOP_G], tail[LEAN_LOOP_G];
    dpcm_read(l, chunk_at(l, 0, 0), l->seam, head, l->coder[C_HEAD]);
    dpcm_read(l, chunk_at(l, 0, l->len), l->seam, tail, l->coder[C_TAIL]);
    for (unsigned k = 0; k < LEAN_LOOP_G; k++) {
        int32_t j = (int32_t)(2u * (l->seam * LEAN_LOOP_G + k) + 1u);
        head[k] = (head[k] * j + tail[k] * (256 - j)) >> 8;
    }
    dpcm_write(l, chunk_at(l, 0, 0), l->seam, head, l->coder[C_FADE]);
    l->seam++;
}

LEAN_LOOP_HOT static void loop_group_begin(lean_looper *l)
{
    uint8_t m = 0;
    if ((l->state == LEAN_LOOP_RECORDING || l->closing) && l->rec < l->cap) m |= M_REC;
    if (l->state == LEAN_LOOP_OVERDUB) m |= M_DUB;
    if (l->len && l->state != LEAN_LOOP_RECORDING) m |= M_PLAY;
    if (l->dub_open && !(m & M_DUB)) close_entry(l, l->phase);
    l->mode = m;
    if (m & M_PLAY) {       /* decoded even unheard, and from one copy a chunk: each step builds on the one before */
        if (!l->phase) l->copy = (uint8_t)playing_copy(l, l->pos);
        dpcm_read(l, chunk_at(l, l->copy, l->pos), l->phase, l->play, l->coder[C_PLAY]);
    } else
        for (unsigned k = 0; k < LEAN_LOOP_G; k++) l->play[k] = 0;
}

LEAN_LOOP_HOT static void loop_group_end(lean_looper *l)
{
    if (l->mode & M_REC) {
        dpcm_write(l, chunk_at(l, 0, l->rec), l->rphase, l->take, l->coder[C_REC]);
        if (++l->rphase == GROUPS) {
            l->rphase = 0;
            if (++l->rec + LEAN_LOOP_SEAM >= l->cap && l->state == LEAN_LOOP_RECORDING) {
                close_loop(l);
                l->state = LEAN_LOOP_PLAYING;
                l->seam_due = 1;
            }
        }
    }
    if (l->mode & M_DUB) {
        if (!l->dub_open && l->ring_head - l->ring_tail < LEAN_LOOP_RING) l->dub_open = 1, l->dub_g0 = l->phase;
        if (l->dub_open) {
            union { uint32_t w[LEAN_LOOP_G / 2u]; int16_t s[LEAN_LOOP_G]; } d;
            for (unsigned k = 0; k < LEAN_LOOP_G; k++) d.s[k] = (int16_t)loop_sat16(l->take[k]);
            loop_put(l, ring_at(l, l->ring_head, l->phase), d.w, LEAN_LOOP_G / 2u);
        }
    }
    if (l->mode & M_PLAY && ++l->phase == GROUPS) {
        if (l->dub_open) close_entry(l, GROUPS);
        l->phase = 0;
        l->pos = l->pos + 1u < l->len ? l->pos + 1u : 0u;
    }
    if (l->seam < GROUPS) seam_group(l);
    else if (l->seam_due && l->rec >= l->len + LEAN_LOOP_SEAM) {
        l->layered = l->len <= l->half;
        l->closing = l->seam_due = 0;
        l->seam = 0;
    } else if (l->ring_tail != (l->pending ? l->ring_pending : l->ring_head))
        commit_group(l);
}

/* n samples at 22.05 kHz, as code units, from 2n of in */
LEAN_LOOP_HOT static void decimate(lean_looper *l, const float *in, int32_t *out, unsigned n)
{
    float *s = l->dec, g = 0.5f * l->rec_level * SCALE;
    if (!l->live)
        for (unsigned j = 0; j < 6u; j++) s[j] = 0.0f;
    float a0 = s[0], a1 = s[1], a2 = s[2], b0 = s[3], b1 = s[4], b2 = s[5];
#pragma GCC unroll 2
    for (unsigned m = 0; m < n; m++) {
        float x = in[2u * m + 1u], y = halfband[0] * (x - a1) + a0;
        a0 = x, x = halfband[2] * (y - a2) + a1, a1 = y, a2 = x;
        float v = in[2u * m], z = halfband[1] * (v - b1) + b0;
        b0 = v, v = halfband[3] * (z - b2) + b1, b1 = z, b2 = v;
        out[m] = loop_round((x + v) * g);
    }
    s[0] = a0, s[1] = a1, s[2] = a2, s[3] = b0, s[4] = b1, s[5] = b2;
}

/* n samples of the loop at 22.05 kHz added to 2n of io, with the 10 ms fade of a start or stop */
LEAN_LOOP_HOT static void loop_play(lean_looper *l, const int32_t *x, float *io, unsigned n, float target)
{
    float *s = l->up, d = (float)n * (2.0f / 441.0f), k = n == LEAN_LOOP_G ? 0.5f / LEAN_LOOP_G : 0.5f / (float)n;
    float to = l->gain < target ? (l->gain + d < target ? l->gain + d : target) : (l->gain - d > target ? l->gain - d : target);
    float g = l->gain * l->play_level * (1.0f / SCALE), step = (to - l->gain) * l->play_level * (k / SCALE);
    float a0 = s[0], a1 = s[1], a2 = s[2], b0 = s[3], b1 = s[4], b2 = s[5];
    l->gain = to;
#pragma GCC unroll 2
    for (unsigned m = 0; m < n; m++) {
        float v = (float)x[m], y = halfband[0] * (v - a1) + a0, z = halfband[1] * (v - b1) + b0;
        a0 = b0 = v;
        v = halfband[2] * (y - a2) + a1, a1 = y, a2 = v;
        g += step;
        io[2u * m] += v * g;
        v = halfband[3] * (z - b2) + b1, b1 = z, b2 = v;
        g += step;
        io[2u * m + 1u] += v * g;
    }
    s[0] = a0, s[1] = a1, s[2] = a2, s[3] = b0, s[4] = b1, s[5] = b2;
}

LEAN_LOOP_HOT void lean_looper_process(lean_looper *l, float *io)
{
    float target = l->state == LEAN_LOOP_PLAYING || l->state == LEAN_LOOP_OVERDUB ? 1.0f : 0.0f;
    int heard = target > 0.0f || l->gain > 0.0f;
    for (unsigned n = 0; n < LEAN_LOOP_HOP;) {
        if (!l->clk) loop_group_begin(l);
        unsigned run = LEAN_LOOP_G - l->clk < LEAN_LOOP_HOP - n ? LEAN_LOOP_G - l->clk : LEAN_LOOP_HOP - n;
        uint8_t live = l->mode & (M_REC | M_DUB);
        if (live) decimate(l, io + 2u * n, l->take + l->clk, run);
        l->live = live;
        if (heard) loop_play(l, l->play + l->clk, io + 2u * n, run, target);
        l->clk = (uint8_t)(l->clk + run);
        n += run;
        if (l->clk == LEAN_LOOP_G) {
            l->clk = 0;
            loop_group_end(l);
        }
    }
}
