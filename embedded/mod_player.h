/* The GP-50 player for modulation and analog-delay devices (firmware/gp50/tools/pack_mod.py writes its blobs). The
 * desktop's bbd-lite and modulation-lite run the circuit's own oscillator and the BBD chips through the engine; here the
 * oscillator is one recorded cycle of the drawn circuit (Full, zero input), its rate, centre and swing tabled over the
 * knobs in it, and each BBD chip is a line of stages/2 cells that moves on its own clock: every clock edge samples the
 * input between host samples and shifts one cell, and the output staircase is integrated over each host sample (Holters
 * and Parker, DAFx-18, with the fixed circuit filters at host rate around the line as in Raffel and Smith, DAFx-10).
 * The desktop Lite's fitted sections play as they are, biquads as Simper's trapezoidal SVF. A phaser or vibe
 * (modulation-lite) plays ModulationLite::process in float. One header, included by the rig and the host tool;
 * no heap: the blob is copied into the slot's arena and its state lives there, the signals in caller scratch. */
#ifndef LIVEWDF_MOD_PLAYER_H
#define LIVEWDF_MOD_PLAYER_H

#include <math.h>
#include <stdint.h>
#include <string.h>

#ifndef GP5_CODE_RAM
#define GP5_CODE_RAM
#endif

#define MOD_MAGIC 0x444F4D4Cu /* "LMOD" */
#define MOD_VERSION 1u
#define MOD_BLOCK 64
#define MOD_KNOBS 8
#define MOD_SIGNALS 16
#define MOD_CHIPS 4
#define MOD_LFO_KNOBS 3
#define MOD_GRID 6
#define MOD_SHAPE 32
#define MOD_CURVE 9
#define MOD_NL 33
#define MOD_STAGES 4
#define MOD_TABLE 256

enum { MOD_BIQUAD, MOD_CLIP, MOD_GAIN, MOD_KNOB, MOD_COMPANDER, MOD_CONTROL };

typedef struct {
    uint32_t magic, version, bytes, state; /* body bytes after this header; the arena holds body + state bytes */
} mod_blob_header;

typedef struct {
    uint32_t cells, ring, in, out;      /* ring: first cell in the int16 pool after the body */
    float nl[MOD_NL], nl_lo, nl_step;   /* held output minus rest over the input volts, in cell units */
    float taps[3], period, slope, loss; /* host samples per edge at 0 V and per volt; slow-clock loss dB */
    float unit, phase, x1, held, c1, c2, out1, retained;  /* unit: volts per cell step */
    uint32_t write;
    /* history > 0 (a chorus or flanger: a short line on a fast clock): the input is kept per host sample instead of per
     * edge, with each sample's edges (Q12), and read where the edges since add up to the line's length: the same delay,
     * edge by edge, without the work of every edge; the chip's own aliasing and images, above the circuit's filters
     * at these clocks, are not played */
    uint32_t history, edges, back;
} mod_chip;

typedef struct {
    uint32_t knob[MOD_LFO_KNOBS], count, shape_knob;   /* shape_knob: an index into knob[], or MOD_LFO_KNOBS */
    float at[MOD_LFO_KNOBS][MOD_GRID];                 /* each knob's grid positions, ascending */
    float mean[MOD_LFO_KNOBS][MOD_GRID], swing[MOD_LFO_KNOBS][MOD_GRID], rate[MOD_LFO_KNOBS][MOD_GRID];
    float mean0, swing0, rate0;                        /* at the default knobs; rate: log cycles per sample */
    float shape[MOD_GRID][MOD_SHAPE];                  /* over the shape knob's grid, zero-mean and unit peak */
    float phase, control;
} mod_lfo;

typedef struct {
    uint32_t stages, tap, color, out_knob;             /* color, out_knob: a knob index or MOD_KNOBS */
    float lo, hi, attack, release, gamma, light;
    float g[2], in_gain[2], thump_gain[2], dry[2], hp[3];
    float nyquist[MOD_STAGES], sig_k[MOD_STAGES], sig_q[MOD_STAGES], out_curve[MOD_CURVE];
    float in[8], out[8], thump[3][8];                  /* SVF g1 g2 g3 n0 n1 n2, state s1 s2 */
    float s[MOD_STAGES + 1], m[MOD_STAGES + 1];
    float table[MOD_STAGES][MOD_TABLE];
} mod_phaser;

typedef struct {
    uint32_t kind;                                     /* 0 steps around BBD chips (bbd-lite), 1 phaser (modulation-lite) */
    uint32_t signals, output, words, chips, knobs;
    float gain;
    float knob[MOD_KNOBS];
    mod_lfo lfo;
    mod_chip chip[MOD_CHIPS];
    /* kind 0: `words` words of steps; kind 1: a mod_phaser. Then the chips' int16 cells. */
} mod_player;

/* A step: in, out (signal indices), chip (or ~0u), add, layers; then per layer a word kind | aux << 8 | params << 16 and
 * its params, a layer's state words last among them. mod_player_halves sets the other bits of add. */
#define MOD_ADD 1u
#define MOD_WET 2u        /* not on the dry half's way to the output */
#define MOD_DRY 4u        /* the dry share of the output: not in the wet half */
#define MOD_FEEDBACK 8u   /* the wet into the line's input: the wet half reads it its lead late */
#define MOD_AHEAD 16u     /* a chip step whose input is the dry signal: the wet half reads its line its lead early */
#define MOD_LEAD_MAX 128

/* An analog delay split in two (the GP-50 control CPU plays the wet half, its output added lead samples after the dry
 * half played that input): the wet half reads the first line of a chain lead samples early and feeds what it reads
 * back into the line lead samples late, so echo and repeats land on time. */
typedef struct {
    uint32_t lead, at, ahead, started;  /* ahead: bit c, chip c reads early; at_r, phase_r: where it reads then */
    uint32_t at_r[MOD_CHIPS];
    float phase_r[MOD_CHIPS], ring[MOD_LEAD_MAX];
} mod_lead;

static inline float mod_lerp(const float *y, int n, float pos)
{
    float at = (pos < 0.0f ? 0.0f : pos > 1.0f ? 1.0f : pos) * (float)(n - 1);
    int i = (int)at;
    if (i > n - 2) i = n - 2;
    return y[i] + (y[i + 1] - y[i]) * (at - (float)i);
}

static inline float mod_grid(const float *at, const float *y, float pos)
{
    int i = 0;
    while (i < MOD_GRID - 2 && pos > at[i + 1]) i++;
    float f = (pos - at[i]) / (at[i + 1] - at[i]);
    return y[i] + (y[i + 1] - y[i]) * (f < 0.0f ? 0.0f : f > 1.0f ? 1.0f : f);
}

/* 2^x and log2 x to about 1e-4, for the compander's power law */
static inline float mod_exp2(float x)
{
    x = x < -60.0f ? -60.0f : x > 60.0f ? 60.0f : x;
    float fl = floorf(x), f = x - fl;
    union { float f; int32_t i; } u = { 1.0f + f * (0.6931472f + f * (0.2402265f + f * (0.0555041f + f * 0.0096181f))) };
    u.i += (int32_t)fl << 23;
    return u.f;
}

static inline float mod_log2(float x)
{
    union { float f; int32_t i; } u = { x };
    float e = (float)((u.i >> 23) - 127);
    u.i = (u.i & 0x7FFFFF) | 0x3F800000;
    float m = u.f - 1.0f;
    return e + m * (1.4425449f + m * (-0.7181452f + m * (0.4575485f + m * (-0.2779042f + m * (0.1217970f + m * -0.0258411f)))));
}

static inline float mod_svf(const float *c, float *s, float x)
{
    float v3 = x - s[1], v1 = c[0] * s[0] + c[1] * v3, v2 = s[1] + c[1] * s[0] + c[2] * v3;
    s[0] = 2.0f * v1 - s[0], s[1] = 2.0f * v2 - s[1];
    return c[3] * x + c[4] * v1 + c[5] * v2;
}

static inline int16_t *mod_cells(mod_player *p) { return (int16_t *)(void *)((uint8_t *)p + sizeof *p + 4u * p->words); }
static inline mod_phaser *mod_phaser_of(mod_player *p) { return (mod_phaser *)(void *)((uint8_t *)p + sizeof *p); }

static void mod_player_reset(mod_player *p)
{
    uint32_t *w = (uint32_t *)(void *)(p + 1), *end = w + p->words;
    if (p->kind == 0)
        while (w < end) {
            uint32_t layers = w[4];
            w += 5;
            for (uint32_t l = 0; l < layers; l++) {
                uint32_t kind = w[0] & 0xFFu, n = w[0] >> 16, states = kind == MOD_BIQUAD ? 2u : kind == MOD_COMPANDER ? 4u : 0u;
                memset(w + 1 + n - states, 0, 4u * states);
                w += 1 + n;
            }
        }
    else {
        mod_phaser *f = mod_phaser_of(p);
        memset(f->s, 0, sizeof f->s), memset(f->m, 0, sizeof f->m);
        f->in[6] = f->in[7] = f->out[6] = f->out[7] = f->light = 0.0f;
        for (int i = 0; i < 3; i++) f->thump[i][6] = f->thump[i][7] = 0.0f;
    }
    for (uint32_t c = 0; c < p->chips; c++) {
        mod_chip *h = &p->chip[c];
        h->phase = h->x1 = h->held = h->c1 = h->c2 = h->out1 = 0.0f, h->write = h->edges = 0, h->back = h->history ? h->history - 1u : 0;
        memset(mod_cells(p) + h->ring, 0, h->history ? 4u * h->history : 2u * h->cells);
    }
    p->lfo.control = NAN;                              /* the phase stays where the blob put it: Full's at its start */
}

static void mod_player_set_knob(mod_player *p, int knob, float position)
{
    if (knob >= 0 && knob < (int)p->knobs) p->knob[knob] = position;
}

/* the clock volts at the end of the next n samples, the phase moved on by them */
static float mod_lfo_step(mod_lfo *o, const float *knob, int n)
{
    float mean = o->mean0, swing = o->swing0, rate = o->rate0, shape_at = 0.0f;
    for (uint32_t k = 0; k < o->count; k++) {
        float pos = knob[o->knob[k]];
        mean += mod_grid(o->at[k], o->mean[k], pos), swing += mod_grid(o->at[k], o->swing[k], pos);
        rate += mod_grid(o->at[k], o->rate[k], pos);
        if (k == o->shape_knob) shape_at = pos;
    }
    float row = 0.0f;
    if (o->shape_knob < o->count) {
        const float *at = o->at[o->shape_knob];
        int i = 0;
        while (i < MOD_GRID - 2 && shape_at > at[i + 1]) i++;
        row = (float)i + (shape_at - at[i]) / (at[i + 1] - at[i]);
        row = row < 0.0f ? 0.0f : row > (float)(MOD_GRID - 1) ? (float)(MOD_GRID - 1) : row;
    }
    int r = (int)row < MOD_GRID - 1 ? (int)row : MOD_GRID - 2;
    float t = o->phase * MOD_SHAPE, rf = row - (float)r;
    int i = (int)t, j = (i + 1) & (MOD_SHAPE - 1);
    float a = o->shape[r][i] + (o->shape[r][j] - o->shape[r][i]) * (t - (float)i);
    float b = o->shape[r + 1][i] + (o->shape[r + 1][j] - o->shape[r + 1][i]) * (t - (float)i);
    o->phase += (float)n * expf(rate);
    o->phase -= floorf(o->phase);
    return mean + swing * (a + (b - a) * rf);
}

/* A chip's clock edges over n samples, edge period ramping from t0 by dt a sample. Reading: out[i] = the staircase of
 * cells leaving the line, integrated over sample i - 1 (Full's chip is read a sample after it steps). Writing: the
 * input between samples, through the chip's transfer, into the cells. The cells read are always older than those
 * written in the same call (n edges never reach the line's length), so the two can run apart, read before any step. */
GP5_CODE_RAM static void mod_history_read(mod_player *p, mod_chip *h, float t0, float dt, int n, float *out)
{
    int16_t *slot = mod_cells(p) + h->ring;              /* pairs: the input through the transfer, the sample's edges */
    uint32_t size = h->history, at = h->write, back = h->back, edges = h->edges, line = h->cells << 12;
    float last = h->out1, g = h->retained * h->unit;
    for (int i = 0; i < n; i++) {
        out[i] = last;
        float t = t0 + dt * (float)(i + 1);
        uint32_t d = (uint32_t)(4096.0f / t), next = back + 1 == size ? 0 : back + 1;
        slot[2u * at + 1u] = (int16_t)(uint16_t)d;
        edges += d;
        if (++at == size) at = 0;
        for (;;) {
            uint32_t step = (uint16_t)slot[2u * next + 1u], held = (at + size - next) % size;
            if (edges < line || (edges - step < line && held < size - 2u)) break;
            edges -= step, back = next, next = back + 1 == size ? 0 : back + 1;
        }
        if (edges >= line) {
            float f = (float)(edges - line) / (float)(uint16_t)slot[2u * next + 1u];
            f = f > 1.0f ? 1.0f : f;
            last = g * ((float)slot[2u * back] + ((float)slot[2u * next] - (float)slot[2u * back]) * f);
        }
    }
    h->back = back, h->edges = edges, h->out1 = last;
}

GP5_CODE_RAM static void mod_history_write(mod_chip *h, int16_t *slot, int n, const float *in)
{
    uint32_t size = h->history, at = h->write;
    for (int i = 0; i < n; i++) {
        float u = (in[i] - h->nl_lo) * h->nl_step;
        u = u < 0.0f ? 0.0f : u > (float)(MOD_NL - 1) - 1e-3f ? (float)(MOD_NL - 1) - 1e-3f : u;
        int k = (int)u;
        float v = h->nl[k] + (h->nl[k + 1] - h->nl[k]) * (u - (float)k);
        slot[2u * at] = (int16_t)(v < -32767.0f ? -32767.0f : v > 32767.0f ? 32767.0f : v);
        if (++at == size) at = 0;
    }
    h->write = at;
}

/* at_r, phase_r: a read on its own position and clock phase (mod_lead), else where the writing is */
GP5_CODE_RAM static void mod_chip_read(mod_player *p, mod_chip *h, float t0, float dt, int n, float *out, uint32_t *at_r, float *phase_r)
{
    if (h->history) { mod_history_read(p, h, t0, dt, n, out); return; }
    const int16_t *cells = mod_cells(p) + h->ring;
    float phase = at_r ? *phase_r : h->phase, held = h->held, c1 = h->c1, c2 = h->c2, last = h->out1, g = h->retained * h->unit;
    float k0 = h->taps[0] * g, k1 = h->taps[1] * g, k2 = h->taps[2] * g;
    uint32_t size = h->cells, at = at_r ? *at_r : h->write;
    for (int i = 0; i < n; i++) {
        float t = t0 + dt * (float)(i + 1), from = 0.0f, acc = 0.0f;
        out[i] = last;
        while (phase < 1.0f) {
            float c = (float)cells[at];
            acc += held * (phase - from), from = phase;
            held = k0 * c + k1 * c1 + k2 * c2, c2 = c1, c1 = c;
            if (++at == size) at = 0;
            phase += t;
        }
        phase -= 1.0f;
        last = acc + held * (1.0f - from);
    }
    h->held = held, h->c1 = c1, h->c2 = c2, h->out1 = last;
    if (at_r) *at_r = at, *phase_r = phase;
}

GP5_CODE_RAM static void mod_chip_write(mod_player *p, mod_chip *h, float t0, float dt, int n, const float *in)
{
    if (h->history) { mod_history_write(h, mod_cells(p) + h->ring, n, in); return; }
    int16_t *cells = mod_cells(p) + h->ring;
    float phase = h->phase, x1 = h->x1, lo = h->nl_lo, step = h->nl_step;
    const float *nl = h->nl;
    uint32_t at = h->write, size = h->cells;
    for (int i = 0; i < n; i++) {
        float t = t0 + dt * (float)(i + 1), x = in[i];
        while (phase < 1.0f) {
            float u = ((x1 + (x - x1) * phase) - lo) * step;
            u = u < 0.0f ? 0.0f : u > (float)(MOD_NL - 1) - 1e-3f ? (float)(MOD_NL - 1) - 1e-3f : u;
            int k = (int)u;
            float v = nl[k] + (nl[k + 1] - nl[k]) * (u - (float)k);
            cells[at] = (int16_t)(v < -32767.0f ? -32767.0f : v > 32767.0f ? 32767.0f : v);
            if (++at == size) at = 0;
            phase += t;
        }
        phase -= 1.0f, x1 = x;
    }
    h->phase = phase, h->x1 = x1, h->write = at;
}

GP5_CODE_RAM static void mod_layer(mod_player *p, uint32_t *w, float *v, int n, float c0, float dc)
{
    uint32_t kind = w[0] & 0xFFu, aux = (w[0] >> 8) & 0xFFu;
    float *q = (float *)(void *)(w + 1);
    switch (kind) {
    case MOD_BIQUAD: {                                  /* the coefficients as locals: v might alias them */
        float s[2] = { q[6], q[7] }, c[6] = { q[0], q[1], q[2], q[3], q[4], q[5] };
        for (int i = 0; i < n; i++) v[i] = mod_svf(c, s, v[i]);
        q[6] = s[0], q[7] = s[1];
        break;
    }
    case MOD_CLIP: {                                    /* drive, bias, out / drive, the bias's own value */
        float a = q[0], b = q[1], o = q[2], r = q[3];
        for (int i = 0; i < n; i++) {
            float u = a * v[i] + b;
            v[i] = o * (u / (1.0f + sqrtf(u * u + 1e-6f)) - r);
        }
        break;
    }
    case MOD_GAIN: {
        float g = q[0], o = q[1];
        for (int i = 0; i < n; i++) v[i] = g * v[i] + o;
        break;
    }
    case MOD_KNOB: {
        float g = mod_lerp(q, MOD_CURVE, p->knob[aux]);
        for (int i = 0; i < n; i++) v[i] *= g;
        break;
    }
    case MOD_CONTROL:                                   /* lo, 1 / (hi - lo), the gain's knots over the clock volts */
        for (int i = 0; i < n; i++) v[i] *= mod_lerp(q + 2, MOD_CURVE, (c0 + dc * (float)(i + 1) - q[0]) * q[1]);
        break;
    case MOD_COMPANDER: {                               /* detector SVF, gain, attack mix, k, e0, gamma, feedback; states */
        float s[2] = { q[11], q[12] }, level = q[13], z = q[14], c[6] = { q[0], q[1], q[2], q[3], q[4], q[5] };
        float g = q[6], mix = q[7], k = q[8], e0 = q[9], gamma = q[10];
        for (int i = 0; i < n; i++) {
            float d = g * mod_svf(c, s, aux ? z : v[i]);
            level += mix * ((d < 0.0f ? -d : d) - level);
            z = v[i] = v[i] * k * mod_exp2(gamma * mod_log2((level > 0.0f ? level : 0.0f) + e0));
        }
        q[11] = s[0], q[12] = s[1], q[13] = level, q[14] = z;
        break;
    }
    }
}

/* skip: MOD_WET for the dry half, MOD_DRY for the wet half, 0 for the whole device */
static void mod_steps(mod_player *p, float (*sig)[MOD_BLOCK], int n, float c0, float dc, const float *t0, const float *dt,
                      uint32_t skip, mod_lead *lead)
{
    uint32_t *w = (uint32_t *)(void *)(p + 1), *end = w + p->words;
    while (w < end) {
        uint32_t in = w[0], out = w[1], chip = w[2], add = w[3], layers = w[4];
        w += 5;
        if (chip < MOD_CHIPS) {
            if (!(add & skip)) mod_chip_write(p, &p->chip[chip], t0[chip], dt[chip], n, sig[p->chip[chip].in]);
            continue;
        }
        if (add & skip) {
            if (!(add & MOD_ADD)) memset(sig[out], 0, 4u * (unsigned)n);
            for (uint32_t l = 0; l < layers; l++) w += 1 + (w[0] >> 16);
            continue;
        }
        float v[MOD_BLOCK];
        memcpy(v, sig[in], 4u * (unsigned)n);
        if (lead && (add & MOD_FEEDBACK))
            for (int i = 0; i < n; i++) {
                float late = lead->ring[lead->at];
                lead->ring[lead->at] = v[i], v[i] = late;
                if (++lead->at == lead->lead) lead->at = 0;
            }
        for (uint32_t l = 0; l < layers; l++) mod_layer(p, w, v, n, c0, dc), w += 1 + (w[0] >> 16);
        if (add & MOD_ADD) for (int i = 0; i < n; i++) sig[out][i] += v[i];
        else memcpy(sig[out], v, 4u * (unsigned)n);
    }
}

/* ModulationLite::process, one sample */
GP5_CODE_RAM static float mod_phaser_sample(mod_phaser *f, float x, float control, int color, float out_gain)
{
    float c = (control - f->lo) / (f->hi - f->lo), d[MOD_STAGES + 1], fb[MOD_STAGES + 1], h[MOD_STAGES + 1];
    if (f->attack > 0.0f || f->release > 0.0f) {          /* the lamp's light through the photocell's lag */
        float light = mod_exp2(f->gamma * mod_log2(control > 1e-9f ? control : 1e-9f));
        f->light = light + (light > f->light ? f->attack : f->release) * (f->light - light);
        c = (mod_exp2(mod_log2(f->light > 1e-20f ? f->light : 1e-20f) / f->gamma) - f->lo) / (f->hi - f->lo);
    }
    d[0] = f->hp[0], fb[0] = f->hp[1], h[0] = f->hp[2];
    for (uint32_t j = 1; j <= f->stages; j++) {
        float m = f->m[j], q = c + f->sig_k[j - 1] * m + f->sig_q[j - 1] * m * m;
        q = (q < 0.0f ? 0.0f : q > 1.0f ? 1.0f : q) * (MOD_TABLE - 1);
        int i = (int)q < MOD_TABLE - 2 ? (int)q : MOD_TABLE - 2;
        const float *row = &f->table[j - 1][i];
        float a = row[0] + (row[1] - row[0]) * (q - (float)i), ny = f->nyquist[j - 1] * (1.0f - a);
        float b0 = (1.0f + a + ny) * 0.5f, b1 = (1.0f + a - ny) * 0.5f;
        d[j] = b0, fb[j] = b1 - a * b0, h[j] = -a;
    }
    float u = f->in_gain[color] * mod_svf(f->in, f->in + 6, x), g = f->g[color], gain = 1.0f, held = 0.0f, dry = 0.0f;
    for (uint32_t j = 0; j <= f->tap; j++) gain *= d[j], held = d[j] * held + f->s[j];
    float v = u + g * (gain * u + held) / (1.0f - g * gain);
    for (uint32_t j = 0; j <= f->stages; j++) {
        float y = d[j] * v + f->s[j];
        f->s[j] = fb[j] * v + h[j] * f->s[j];
        f->m[j] = (v + y) * 0.5f;
        if (j == 0) dry = y;
        v = y;
    }
    float lfo = (control - (f->lo + f->hi) * 0.5f) / (f->hi - f->lo);
    float thump = mod_svf(f->thump[0], f->thump[0] + 6, lfo) + mod_svf(f->thump[1], f->thump[1] + 6, lfo)
                + mod_svf(f->thump[2], f->thump[2] + 6, lfo * lfo);
    return out_gain * mod_svf(f->out, f->out + 6, v + f->dry[color] * dry + f->thump_gain[color] * thump);
}

static void mod_run(mod_player *p, float *x, int frames, float (*sig)[MOD_BLOCK], uint32_t skip, mod_lead *lead)
{
    float c0 = p->lfo.control, c1 = mod_lfo_step(&p->lfo, p->knob, frames);
    if (c0 != c0) c0 = c1;
    p->lfo.control = c1;
    float dc = (c1 - c0) / (float)frames;
    if (p->kind == 1) {
        mod_phaser *f = mod_phaser_of(p);
        int color = f->color < MOD_KNOBS && p->knob[f->color] >= 0.5f;
        float g = p->gain * (f->out_knob < MOD_KNOBS ? mod_lerp(f->out_curve, MOD_CURVE, p->knob[f->out_knob]) : 1.0f);
        for (int i = 0; i < frames; i++) x[i] = mod_phaser_sample(f, x[i], c0 + dc * (float)(i + 1), color, g);
        return;
    }
    float t[MOD_CHIPS], dt[MOD_CHIPS], least = 1e30f;
    uint32_t ahead[MOD_CHIPS] = { 0 }, chips = skip == MOD_WET ? 0 : p->chips;
    for (uint32_t c = 0; c < chips; c++) {                  /* host samples per clock edge, linear in the clock volts */
        mod_chip *h = &p->chip[c];
        float a = h->period + h->slope * c0, b = h->period + h->slope * c1;
        a = a < 0.09f ? 0.09f : a, b = b < 0.09f ? 0.09f : b;
        t[c] = a, dt[c] = (b - a) / (float)frames;
        h->retained = mod_exp2(-0.1660964f * h->loss * sqrtf(1e3f * b / 44100.0f));
        if (lead && lead->ahead >> c & 1u) {                /* the read lead samples on: whole cells while the clock moves */
            uint32_t size = h->cells;
            if (!(lead->started >> c & 1u)) {
                uint32_t k = (uint32_t)(((float)lead->lead - h->phase) / a) + 1u;
                lead->at_r[c] = (h->write + k) % size, lead->phase_r[c] = h->phase + (float)k * a - (float)lead->lead;
                lead->started |= 1u << c;
                for (uint32_t d = 0; d < p->chips; d++)      /* a line fed by this one's output runs on the same clock lead samples on */
                    if (!(lead->ahead >> d & 1u) && p->chip[d].period == h->period && p->chip[d].slope == h->slope)
                        p->chip[d].phase = lead->phase_r[c];
            }
            for (int i = 0; i < 4; i++) {
                uint32_t k = (lead->at_r[c] + size - h->write) % size;
                float off = h->phase + (float)k * a - lead->phase_r[c], err = (float)lead->lead - off;
                if (err > 0.5f * a && k < size - 4u) lead->at_r[c] = (lead->at_r[c] + 1u) % size;
                else if (err < -0.5f * a && k) lead->at_r[c] = (lead->at_r[c] + size - 1u) % size;
                else break;
            }
            ahead[c] = (lead->at_r[c] + size - h->write) % size;
        }
        float reach = (float)(h->cells - 2u - ahead[c]) * (a < b ? a : b);
        if (reach < least) least = reach;
    }
    int chunk = least >= (float)frames ? frames : least < 1.0f ? 1 : (int)least;
    for (int at = 0; at < frames; at += chunk) {
        int n = frames - at < chunk ? frames - at : chunk;
        float ts[MOD_CHIPS];
        for (uint32_t c = 0; c < chips; c++) {
            ts[c] = t[c] + dt[c] * (float)at;
            int r = lead && lead->ahead >> c & 1u;
            mod_chip_read(p, &p->chip[c], ts[c], dt[c], n, sig[p->chip[c].out], r ? &lead->at_r[c] : 0, r ? &lead->phase_r[c] : 0);
        }
        memcpy(sig[0], x + at, 4u * (unsigned)n);
        mod_steps(p, sig, n, c0 + dc * (float)at, dc, ts, dt, skip, lead);
        for (int i = 0; i < n; i++) x[at + i] = p->gain * sig[p->output][i];
    }
}

/* x: frames (at most MOD_BLOCK) in the plugin's full-scale units, in place; sig: MOD_SIGNALS x MOD_BLOCK floats of scratch */
static void mod_player_process(mod_player *p, float *x, int frames, float (*sig)[MOD_BLOCK]) { mod_run(p, x, frames, sig, 0, 0); }
static void mod_player_dry(mod_player *p, float *x, int frames, float (*sig)[MOD_BLOCK]) { mod_run(p, x, frames, sig, MOD_WET, 0); }
static void mod_player_wet(mod_player *p, float *x, int frames, float (*sig)[MOD_BLOCK], mod_lead *lead)
{
    mod_run(p, x, frames, sig, MOD_DRY, lead);
}

/* Marks the steps of a delay (kind 0) for its two halves; 0 when it has no such split (no line, or more than one place
 * where the line's output meets the dry signal before the output). The output step's input is the wet share (from a
 * chip) plus the dry share; the dry half keeps that and whatever the dry share needs. */
static int mod_player_halves(mod_player *p, mod_lead *lead, uint32_t samples)
{
    enum { MOST = 64 };
    uint32_t *step[MOST], prod[MOD_SIGNALS][4], np[MOD_SIGNALS] = { 0 }, early[MOD_SIGNALS] = { 0 }, ins[MOST][4], nin[MOST];
    uint32_t steps = 0, early_in[MOST], out_at = MOST, feedback = 0, need[MOST] = { 0 };
    if (p->kind != 0 || !p->chips) return 0;
    for (uint32_t *w = (uint32_t *)(void *)(p + 1), *end = w + p->words; w < end && steps < MOST; steps++) {
        step[steps] = w;
        w += 5;
        for (uint32_t l = 0; l < step[steps][4]; l++) w += 1 + (w[0] >> 16);
    }
    for (uint32_t i = 0; i < steps; i++)
        if (step[i][1] == p->output && step[i][2] >= MOD_CHIPS) out_at = i;
    if (out_at == MOST) return 0;
    for (uint32_t c = 0; c < p->chips; c++) early[p->chip[c].out] = 1;
    for (int pass = 0; pass < 2; pass++) {                      /* the second knows what a read before a write gets */
        uint32_t last[MOD_SIGNALS];
        memcpy(last, early, sizeof last), memset(np, 0, sizeof np), feedback = 0;
        for (uint32_t i = 0; i < steps; i++) {
            uint32_t *w = step[i], chip = w[2] < MOD_CHIPS, in = chip ? p->chip[w[2]].in : w[0], mixed = 0, any = last[in];
            w[3] &= MOD_ADD, nin[i] = np[in];
            for (uint32_t k = 0; k < np[in]; k++) ins[i][k] = prod[in][k], mixed |= early_in[prod[in][k]] + 1u;
            if (np[in]) any = mixed >> 1;
            if (mixed == 3u && i != out_at) {                   /* the line's output meets the dry signal: feedback */
                for (uint32_t k = 0; k < np[in]; k++) if (early_in[prod[in][k]]) step[prod[in][k]][3] |= MOD_FEEDBACK, feedback++;
                any = 0;
            }
            early_in[i] = any;
            if (chip) { w[3] |= any ? MOD_WET : MOD_WET | MOD_AHEAD; continue; }
            uint32_t o = w[1];
            if (!(w[3] & MOD_ADD)) np[o] = 0;
            if (np[o] == 4u) return 0;
            prod[o][np[o]++] = i, early[o] = 0;
            for (uint32_t k = 0; k < np[o]; k++) early[o] |= early_in[prod[o][k]];
        }
        for (uint32_t c = 0; c < p->chips; c++) early[p->chip[c].out] = 1;
    }
    if (feedback > 1u) return 0;
    need[out_at] = 1;
    for (uint32_t k = 0; k < nin[out_at]; k++) if (!early_in[ins[out_at][k]]) step[ins[out_at][k]][3] |= MOD_DRY, need[ins[out_at][k]] = 1;
    for (uint32_t i = out_at; i-- > 0;)                         /* what the dry share needs */
        if (need[i]) for (uint32_t k = 0; k < nin[i]; k++) need[ins[i][k]] = 1;
    for (uint32_t i = 0; i < steps; i++) if (!need[i]) step[i][3] |= MOD_WET;
    if (lead) {
        memset(lead, 0, sizeof *lead);
        lead->lead = samples;
        for (uint32_t i = 0; i < steps; i++) if (step[i][3] & MOD_AHEAD) lead->ahead |= 1u << step[i][2];
    }
    return samples <= MOD_LEAD_MAX;
}

/* the body of a blob whose header is `header` and whose whole size is `bytes` plays from `room` bytes */
static int mod_player_fits(const void *header, uint32_t bytes, uint32_t room)
{
    mod_blob_header h;
    memcpy(&h, header, sizeof h);
    return h.magic == MOD_MAGIC && h.version == MOD_VERSION && bytes == sizeof h + h.bytes && h.bytes + h.state <= room;
}

#endif
