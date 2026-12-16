#ifndef LIVEWDF_RIG_LINK_H
#define LIVEWDF_RIG_LINK_H

/* The GP-50 rig's cab, delay and reverb split between the DSP and the control CPU with no added latency on what is
 * played. The audio link hands block n to the control CPU and its answer arrives with block n + 3 (OpenGP5
 * audio-link.md), so the control CPU computes only what needs input at least 192 samples old:
 * - cab IR: zero-delay partitioned convolution (Gardner 1995). The DSP convolves taps 0..191, the control CPU taps
 *   192.. on the blocks it already has, and the DSP adds that tail when it arrives: exact. Where we differ from
 *   Gardner: the head is three block-sized FFT partitions, not direct form (a 64-sample block is already zero-delay),
 *   and the tail uses uniform partitions, since the 3-block link lag is the only delay to hide.
 * - delay: the line is read 192 samples early on the control CPU, so the echo lands on time (delay >= 192 samples).
 * - reverb: the control CPU runs it with 192 samples less pre-delay (a reverb's pre-delay >= 192 samples).
 * The DSP sends the amp's output only; the control CPU runs the whole cab itself to feed the delay and reverb, so one
 * mono block goes out and the sum of tail and wet comes back per side. Link frames are float bits in 32-bit words.
 * Header only, C99, no heap. */

#include <math.h>
#include <stdint.h>
#include <string.h>

#define RIG_LINK_BLOCK 64u
#define RIG_LINK_LAG 3u
#define RIG_LINK_HEAD (RIG_LINK_LAG * RIG_LINK_BLOCK)
#define RIG_LINK_MAX_PARTS 32u                        /* a 2048-tap IR; longer ones are cut there */
#define RIG_LINK_OUT_WORDS (1u + RIG_LINK_BLOCK)       /* sequence, amp output */
#define RIG_LINK_BACK_WORDS (1u + 2u * RIG_LINK_BLOCK) /* sequence it answers, left, right: cab tail + wet */
#define RIG_LINK_BINS (RIG_LINK_BLOCK + 1u)

typedef struct {
    float re, im;
} rig_link_bin;

/* uniformly partitioned overlap-save, partition = block, real FFT of 128 as a complex FFT of 64 plus a split step */
typedef struct {
    rig_link_bin forward[32], inverse[32], split[RIG_LINK_BINS], z[64];
    float history[2u * RIG_LINK_BLOCK];
    unsigned char reverse[64];
} rig_link_fft;

static inline void rig_link_fft_init(rig_link_fft* f)
{
    unsigned i, b;
    memset(f, 0, sizeof *f);
    for (i = 0; i < 64u; ++i)
        for (b = 0; b < 6u; ++b)
            f->reverse[i] = (unsigned char)(f->reverse[i] | ((i >> b) & 1u) << (5u - b));
    for (i = 0; i < 32u; ++i) {
        f->forward[i].re = f->inverse[i].re = (float)cos(-6.283185307179586 * i / 64.0);
        f->forward[i].im = (float)sin(-6.283185307179586 * i / 64.0);
        f->inverse[i].im = -f->forward[i].im;
    }
    for (i = 0; i < RIG_LINK_BINS; ++i) {
        f->split[i].re = (float)cos(-6.283185307179586 * i / 128.0);
        f->split[i].im = (float)sin(-6.283185307179586 * i / 128.0);
    }
}

static inline void rig_link_fft64(rig_link_fft* f, const rig_link_bin* twiddle)
{
    rig_link_bin* a = f->z;
    unsigned i, j, half, step;
    for (i = 0; i < 64u; ++i)
        if (i < f->reverse[i]) {
            rig_link_bin t = a[i];
            a[i] = a[f->reverse[i]];
            a[f->reverse[i]] = t;
        }
    for (half = 1, step = 32; half < 64u; half <<= 1, step >>= 1)
        for (i = 0; i < 64u; i += 2u * half)
            for (j = 0; j < half; ++j) {
                rig_link_bin w = twiddle[j * step], *u = a + i + j, *v = u + half;
                float tr = v->re * w.re - v->im * w.im, ti = v->re * w.im + v->im * w.re;
                v->re = u->re - tr;
                v->im = u->im - ti;
                u->re += tr;
                u->im += ti;
            }
}

static inline void rig_link_rfft(rig_link_fft* f, const float* x, rig_link_bin* spectrum)
{
    unsigned k;
    for (k = 0; k < 64u; ++k) {
        f->z[k].re = x[2u * k];
        f->z[k].im = x[2u * k + 1u];
    }
    rig_link_fft64(f, f->forward);
    for (k = 0; k < RIG_LINK_BINS; ++k) {
        rig_link_bin a = f->z[k & 63u], b = f->z[(64u - k) & 63u], w = f->split[k];
        float er = .5f * (a.re + b.re), ei = .5f * (a.im - b.im), odr = .5f * (a.im + b.im), odi = -.5f * (a.re - b.re);
        spectrum[k].re = er + w.re * odr - w.im * odi;
        spectrum[k].im = ei + w.re * odi + w.im * odr;
    }
}

/* the last 64 samples of the inverse transform, scaled by 128 (the partitions carry 1/128) */
static inline void rig_link_irfft(rig_link_fft* f, const rig_link_bin* spectrum, float* y)
{
    unsigned k;
    for (k = 0; k < 64u; ++k) {
        rig_link_bin a = spectrum[k], b = spectrum[64u - k], w = f->split[k];
        float er = a.re + b.re, ei = a.im - b.im, dr = a.re - b.re, di = a.im + b.im;
        float odr = dr * w.re + di * w.im, odi = di * w.re - dr * w.im;
        f->z[k].re = er - odi;
        f->z[k].im = ei + odr;
    }
    rig_link_fft64(f, f->inverse);
    for (k = 32; k < 64u; ++k) {
        y[2u * k - 64u] = f->z[k].re;
        y[2u * k - 63u] = f->z[k].im;
    }
}

/* the first 64 * parts taps of ir as partition spectra */
static inline void rig_link_partitions(rig_link_fft* f, const float* ir, unsigned taps, unsigned parts,
                                       rig_link_bin (*spectra)[RIG_LINK_BINS])
{
    float block[2u * RIG_LINK_BLOCK];
    unsigned p, i;
    for (p = 0; p < parts; ++p) {
        for (i = 0; i < 2u * RIG_LINK_BLOCK; ++i) {
            unsigned tap = p * RIG_LINK_BLOCK + i;
            block[i] = i < RIG_LINK_BLOCK && tap < taps ? ir[tap] / 128.f : 0.f;
        }
        rig_link_rfft(f, block, spectra[p]);
    }
}

/* a new input block into the spectra history, newest at *at */
static inline void rig_link_push(rig_link_fft* f, const float* in, rig_link_bin (*history)[RIG_LINK_BINS], unsigned parts,
                                 unsigned* at)
{
    memmove(f->history, f->history + RIG_LINK_BLOCK, RIG_LINK_BLOCK * sizeof *f->history);
    memcpy(f->history + RIG_LINK_BLOCK, in, RIG_LINK_BLOCK * sizeof *in);
    *at = *at == 0 ? parts - 1u : *at - 1u;
    rig_link_rfft(f, f->history, history[*at]);
}

/* the convolution with partitions skip.. of the IR: skip = 0 the whole IR now, skip = 3 the tail due 3 blocks on */
static inline void rig_link_sum(rig_link_fft* f, rig_link_bin (*spectra)[RIG_LINK_BINS],
                                rig_link_bin (*history)[RIG_LINK_BINS], unsigned parts, unsigned at, unsigned skip, float* out)
{
    rig_link_bin sum[RIG_LINK_BINS];
    unsigned p, k;
    memset(sum, 0, sizeof sum);
    for (p = 0; p + skip < parts; ++p) {
        const rig_link_bin *x = history[(at + p) % parts], *h = spectra[p + skip];
        for (k = 0; k < RIG_LINK_BINS; ++k) {
            sum[k].re += x[k].re * h[k].re - x[k].im * h[k].im;
            sum[k].im += x[k].re * h[k].im + x[k].im * h[k].re;
        }
    }
    rig_link_irfft(f, sum, out);
}

/* DSP side: the cab head, the frame out, the tail and wet back */
typedef struct {
    rig_link_fft fft;
    rig_link_bin spectra[RIG_LINK_LAG][RIG_LINK_BINS], history[RIG_LINK_LAG][RIG_LINK_BINS];
    unsigned at;
    uint32_t sequence;
} rig_link_dsp;

static inline void rig_link_dsp_init(rig_link_dsp* d, const float* ir, unsigned taps)
{
    memset(d, 0, sizeof *d);
    rig_link_fft_init(&d->fft);
    rig_link_partitions(&d->fft, ir, taps, RIG_LINK_LAG, d->spectra);
}

/* in: the amp's output block; send: the frame for the link; back: the frame it delivered with this block.
 * Returns 0 when back is not the answer to the block 3 back (start-up, a lost exchange): that block then lacks the cab
 * tail and the wet, which at start-up are silence anyway. */
static inline int rig_link_dsp_block(rig_link_dsp* d, const float* in, uint32_t* send, const uint32_t* back,
                                     float* left, float* right)
{
    float head[RIG_LINK_BLOCK];
    int answered = d->sequence >= RIG_LINK_LAG && back[0] == d->sequence - RIG_LINK_LAG;
    unsigned i;
    rig_link_push(&d->fft, in, d->history, RIG_LINK_LAG, &d->at);
    rig_link_sum(&d->fft, d->spectra, d->history, RIG_LINK_LAG, d->at, 0, head);
    for (i = 0; i < RIG_LINK_BLOCK; ++i) {
        float l = 0.f, r = 0.f;
        if (answered) {
            memcpy(&l, back + 1u + i, sizeof l);
            memcpy(&r, back + 1u + RIG_LINK_BLOCK + i, sizeof r);
        }
        left[i] = head[i] + l;
        right[i] = head[i] + r;
    }
    send[0] = d->sequence++;
    memcpy(send + 1u, in, RIG_LINK_BLOCK * sizeof *in);
    return answered;
}

/* control CPU side: the whole cab (wet input), its tail for the DSP, the delay and the reverb */
typedef void (*rig_link_reverb)(void* context, const float* in, float* left, float* right);

typedef struct {
    rig_link_fft fft;
    rig_link_bin spectra[RIG_LINK_MAX_PARTS][RIG_LINK_BINS], history[RIG_LINK_MAX_PARTS][RIG_LINK_BINS];
    unsigned parts, at;
    float* line;               /* caller's delay line, length >= delay + 64 */
    unsigned length, write, delay;
    float feedback, delay_mix, reverb_mix;
    rig_link_reverb reverb;    /* set up with the patch's pre-delay minus RIG_LINK_HEAD samples */
    void* reverb_context;
} rig_link_cpu;

static inline void rig_link_cpu_init(rig_link_cpu* c, const float* ir, unsigned taps, float* line, unsigned length)
{
    memset(c, 0, sizeof *c);
    rig_link_fft_init(&c->fft);
    c->parts = (taps + RIG_LINK_BLOCK - 1u) / RIG_LINK_BLOCK;
    c->parts = c->parts == 0 ? 1u : c->parts > RIG_LINK_MAX_PARTS ? RIG_LINK_MAX_PARTS : c->parts;
    rig_link_partitions(&c->fft, ir, taps, c->parts, c->spectra);
    c->line = line;
    c->length = length;
    memset(line, 0, length * sizeof *line);
}

/* echo after `samples` (>= RIG_LINK_HEAD, + 64 <= the line's length) */
static inline void rig_link_cpu_delay(rig_link_cpu* c, unsigned samples, float feedback, float mix)
{
    c->delay = samples;
    c->feedback = feedback;
    c->delay_mix = mix;
}

/* received: the DSP's frame for block n; answer: the frame due with block n + 3 */
static inline void rig_link_cpu_block(rig_link_cpu* c, const uint32_t* received, uint32_t* answer)
{
    float in[RIG_LINK_BLOCK], cab[RIG_LINK_BLOCK], tail[RIG_LINK_BLOCK], left[RIG_LINK_BLOCK], right[RIG_LINK_BLOCK];
    unsigned i;
    memcpy(in, received + 1u, sizeof in);
    rig_link_push(&c->fft, in, c->history, c->parts, &c->at);
    rig_link_sum(&c->fft, c->spectra, c->history, c->parts, c->at, 0, cab);
    rig_link_sum(&c->fft, c->spectra, c->history, c->parts, c->at, RIG_LINK_LAG, tail);
    memset(left, 0, sizeof left);
    memset(right, 0, sizeof right);
    if (c->reverb)
        c->reverb(c->reverb_context, cab, left, right);
    for (i = 0; i < RIG_LINK_BLOCK; ++i) {
        float echo = 0.f, l, r;
        if (c->delay) {
            unsigned s = c->write;
            c->line[s] = cab[i] + c->feedback * c->line[(s + c->length - c->delay) % c->length];
            echo = c->line[(s + c->length - (c->delay - RIG_LINK_HEAD)) % c->length];
            c->write = (s + 1u) % c->length;
        }
        l = tail[i] + (c->delay_mix * echo + c->reverb_mix * left[i]);
        r = tail[i] + (c->delay_mix * echo + c->reverb_mix * right[i]);
        memcpy(answer + 1u + i, &l, sizeof l);
        memcpy(answer + 1u + RIG_LINK_BLOCK + i, &r, sizeof r);
    }
    answer[0] = received[0];
}

#endif
