/* The GP-50 player for modulation and analog-delay devices (firmware/gp50/tools/pack_mod.py writes its blobs). The
 * desktop's bbd-lite and modulation-lite run the circuit's own oscillator and the BBD chips through the engine; here the
 * oscillator is one recorded cycle of the drawn circuit (Full, zero input), its rate, centre and swing tabled over the
 * knobs in it, and each BBD chip is a line of stages/2 cells that moves on its own clock: every clock edge samples the
 * input between host samples and shifts one cell, and the output staircase is integrated over each host sample (Holters
 * and Parker, DAFx-18, with the fixed circuit filters at host rate around the line as in Raffel and Smith, DAFx-10).
 * The desktop Lite's fitted sections play as they are, biquads as Simper's trapezoidal SVF. A phaser or vibe
 * (modulation-lite) plays ModulationLite::process in float, the Leslie (a DSP on the desktop too) plugin/source/Leslie.h's
 * left mic. One header, included by the rig and the host tool;
 * no heap: the blob is copied into the slot's arena and its state lives there, the signals in caller scratch. A split
 * pair composes exactly to the whole (dry(t) + wet(t) >= -120 dB AC) except the Electric Mistress, only to about
 * -37 dB AC: its flanger loop recombines dry and wet before a clip, and clip(sum) is not sum(clip). */
#ifndef LIVEWDF_MOD_PLAYER_H
#define LIVEWDF_MOD_PLAYER_H

#include <math.h>
#include <stdint.h>
#include <string.h>

#ifndef GP5_CODE_RAM
#define GP5_CODE_RAM
#endif
#ifndef GP5_FAST
#define GP5_FAST
#endif
/* the copy -Os calls out of line runs from code RAM: from flash its first call after boot is a cold fetch (7x a block) */
#if defined(__arm__) && !defined(GP5_HOST)
#define MOD_HOT __attribute__((section(".code_ram.mod")))
#else
#define MOD_HOT
#endif

#define MOD_MAGIC 0x444F4D4Cu /* "LMOD" */
#define MOD_VERSION 2u
#define MOD_COMPACT_VERSION 3u
#define MOD_ENVELOPE_VERSION 4u
#define MOD_BLOCK 64
#define MOD_KNOBS 8
#define MOD_SIGNALS 16
#define MOD_CHIPS 4
#define MOD_LFO_KNOBS 3
#define MOD_GRID 6
#define MOD_SHAPE 32
#define MOD_CURVE 9
#if defined(__GNUC__) && !defined(__clang__)
#define MOD_SMALL __attribute__((optimize("Os")))   /* the DSP's flash is full: the cheap-per-block devices' loops built for size */
#define MOD_INLINE static inline __attribute__((always_inline))   /* Os would call these in flash from code RAM */
#else
#define MOD_SMALL
#define MOD_INLINE static inline
#endif
#define MOD_NL 33
#define MOD_STAGES 4
#define MOD_TABLE 256
#define MOD_PHASER_COMPACT 0x100u
#define MOD_PHASER_POINTS 64
#define MOD_THUMP_STRIDE 32
#define MOD_RING 256 /* Leslie.h's 4 ms line at 44.1 kHz */
#define MOD_LAW 17
#define MOD_KNOTS 10
#define MOD_GAINS 33
#define MOD_SENSE 4
#define MOD_RECTIFIER_POINTS 129
#define MOD_RECTIFIER_TABLE 0x80u
#define MOD_BLOCK_VCA 0x40u

enum { MOD_BIQUAD, MOD_CLIP, MOD_GAIN, MOD_KNOB, MOD_COMPANDER, MOD_CONTROL, MOD_DYNAMICS };

/* Feedback envelope and soft gain cell at block rate, with real poles for the fixed output response. */
typedef struct {
    float attack, release, threshold, ratio, knee, drive, drive_change;
    float feed, pole[4], residue[4];
    float level, gain, saturation, z[4];
} mod_block_vca;

#define MOD_BLOCK_VCA_WORDS (sizeof(mod_block_vca) / sizeof(float))
#define MOD_BLOCK_VCA_LAYER (MOD_DYNAMICS | MOD_BLOCK_VCA << 8 | MOD_BLOCK_VCA_WORDS << 16)

/* A compressor's or gate's gain element driven by its desktop Lite's sidechain (DynamicsLight::process at 44.1 kHz): the
 * sense volts are the layer's input (feed-forward) or output (feedback) through the sense sections, the control volts of
 * one sample set the next sample's gain from the element's measured gain (log2) over the control volts, and how hard it
 * saturates there (x / sqrt(1 + (drive x)^2)); with photocells (an opto cell, spice photores) the gain is over the log2
 * of their summed conductance, each lit by the control volts and following it with its attack and release. Each law sits over a
 * knob at MOD_LAW positions (or knob >= MOD_KNOBS: its first value), as attack and release mixes and peak SVFs. */
typedef struct {
    float knob[5];                              /* attack, release, gain, quiescent, peak */
    float attack[MOD_LAW], release[MOD_LAW], gain[MOD_LAW], quiescent[MOD_LAW], peak[MOD_LAW][6];
    float hp[6], clip, diode, sharpness, sense_knob, sense_curve[MOD_CURVE], knots[MOD_KNOTS], slopes[MOD_KNOTS], base[MOD_KNOTS];
    float lo, scale, gains[MOD_GAINS], drives[MOD_GAINS], sense[MOD_SENSE][6];
    float cells, cell[2][6];                    /* attack mix, release mix, dark, span siemens, 1 / reference volts, gamma */
    float s[2 * MOD_SENSE + 4], level, control, lit[2];   /* states */
} mod_dynamics;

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
     * edge and read cells x t samples back (mod_history_read); the chip's own aliasing and images, above the circuit's
     * filters at these clocks, are not played */
    uint32_t history, edges, decimation; /* long history uses one cell per `decimation` host samples */
} mod_chip;

typedef struct {
    float mean[MOD_LFO_KNOBS][MOD_GRID], swing[MOD_LFO_KNOBS][MOD_GRID], rate[MOD_LFO_KNOBS][MOD_GRID];
    float mean0, swing0, rate0;                        /* at the default knobs; rate: log cycles per sample */
} mod_lfo_set;

typedef struct {
    uint32_t knob[MOD_LFO_KNOBS], count, shape_knob;   /* shape_knob: an index into knob[], or MOD_LFO_KNOBS */
    uint32_t switch_knob;                              /* a switch among them, or MOD_LFO_KNOBS */
    float at[MOD_LFO_KNOBS][MOD_GRID];                 /* each knob's grid positions, ascending */
    mod_lfo_set set[2];                                /* recorded at the switch's lower and upper throw: a switch can
                                                          stop the oscillator, so the knobs' moves follow it */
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
    float table[];
} mod_phaser;

/* An input-envelope filter with a rail-limited input stage and two optically swept integrators.
 * Panel order is Gain, Peak, Range, Mode, Filter On, Drive. Detector laws and cell values live in the model. */
typedef struct {
    float gain[MOD_LAW], damping[MOD_LAW], range[2], dark, span, cell[2];
    float detector[2][7], drive_offset[2], drive_direction[2], led_limit;
    float input_cut, audio_limit, output_gain;
    float dc, rect, smooth, light, band, low;
} mod_envelope_filter;

typedef struct {                                     /* Leslie.h, horn then drum; knobs Speed, Drive, Mix */
    float crossover, slow[2], fast[2], rise[2], fall[2], delay[2], depth[2];   /* speeds in cycles a sample, delays in samples */
    float low[2], phase[2], speed[2];
    uint32_t at;
    float ring[2][MOD_RING];                           /* the state bytes after the body */
} mod_rotary;

typedef struct {
    uint32_t kind;                                     /* 0 steps around BBD chips (bbd-lite), 1 phaser (modulation-lite), 2 rotary */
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

MOD_HOT static inline float mod_lerp(const float *y, int n, float pos)
{
    float at = (pos < 0.0f ? 0.0f : pos > 1.0f ? 1.0f : pos) * (float)(n - 1);
    int i = (int)at;
    if (i > n - 2) i = n - 2;
    return y[i] + (y[i + 1] - y[i]) * (at - (float)i);
}

/* 2^x and log2 x to about 1e-4, for the compander's power law */
MOD_HOT static inline float mod_exp2(float x)
{
    x = x < -60.0f ? -60.0f : x > 60.0f ? 60.0f : x;
    int32_t fl = (int32_t)x - (x < 0.0f && (float)(int32_t)x != x);   /* floor: no floorf call on the M4 */
    float f = x - (float)fl;
    union { float f; int32_t i; } u = { 1.0f + f * (0.6931472f + f * (0.2402265f + f * (0.0555041f + f * 0.0096181f))) };
    u.i += fl << 23;
    return u.f;
}

MOD_HOT static inline float mod_log2(float x)
{
    union { float f; int32_t i; } u = { x };
    float e = (float)((u.i >> 23) - 127);
    u.i = (u.i & 0x7FFFFF) | 0x3F800000;
    float m = u.f - 1.0f;
    return e + m * (1.4425449f + m * (-0.7181452f + m * (0.4575485f + m * (-0.2779042f + m * (0.1217970f + m * -0.0258411f)))));
}

MOD_INLINE float mod_svf(const float *c, float *s, float x)
{
    float v3 = x - s[1], v1 = c[0] * s[0] + c[1] * v3, v2 = s[1] + c[1] * s[0] + c[2] * v3;
    s[0] = 2.0f * v1 - s[0], s[1] = 2.0f * v2 - s[1];
    return c[3] * x + c[4] * v1 + c[5] * v2;
}

/* mod_svf with g2 = g g1 and g3 = g g2 taken out: v2 = s2 + g v1, so the output is n0 x + (n1 + n2 g) v1 + n2 s2 and
 * s2 moves by 2 g v1, eight operations a sample */
typedef struct { float g1, g2, g, n0, n1, n2; } mod_sect;
MOD_INLINE mod_sect mod_sect_of(const float *c, float gain)
{
    float g = c[2] / c[1];
    return (mod_sect){ c[0], c[1], 2.0f * g, gain * c[3], gain * (c[4] + c[5] * g), gain * c[5] };
}
MOD_INLINE float mod_sect_step(const mod_sect *c, float *s1, float *s2, float x)
{
    float v1 = c->g1 * *s1 + c->g2 * (x - *s2), y = c->n0 * x + c->n1 * v1 + c->n2 * *s2;
    *s1 = 2.0f * v1 - *s1, *s2 += c->g * v1;
    return y;
}

/* one section or two (r 0: one) a pass, so a sample is loaded and stored once per two, and the gain layer after them
 * (gain, offset) taken into the last */
GP5_CODE_RAM static void mod_sects(float *q, float *r, const float *gain, const float *x, float *v, int n)
{
    mod_sect c = mod_sect_of(q, r ? 1.0f : gain[0]), d = mod_sect_of(r ? r : q, gain[0]);
    float o = gain[1], s1 = q[6], s2 = q[7], t1 = r ? r[6] : 0.0f, t2 = r ? r[7] : 0.0f;
    if (r) {
        for (int i = 0; i < n; i++) v[i] = o + mod_sect_step(&d, &t1, &t2, mod_sect_step(&c, &s1, &s2, x[i]));
        r[6] = t1, r[7] = t2;
    } else
        for (int i = 0; i < n; i++) v[i] = o + mod_sect_step(&c, &s1, &s2, x[i]);
    q[6] = s1, q[7] = s2;
}

static inline int16_t *mod_cells(mod_player *p) { return (int16_t *)(void *)((uint8_t *)p + sizeof *p + 4u * p->words); }
static inline mod_phaser *mod_phaser_of(mod_player *p) { return (mod_phaser *)(void *)((uint8_t *)p + sizeof *p); }
static inline mod_envelope_filter *mod_envelope_of(mod_player *p) { return (mod_envelope_filter *)(void *)(p + 1); }
static inline mod_rotary *mod_rotary_of(mod_player *p) { return (mod_rotary *)(void *)((uint8_t *)p + sizeof *p); }

static void mod_player_reset(mod_player *p)
{
    uint32_t *w = (uint32_t *)(void *)(p + 1), *end = w + p->words;
    if (p->kind == 0)
        while (w < end) {
            uint32_t layers = w[4];
            w += 5;
            for (uint32_t l = 0; l < layers; l++) {
                uint32_t kind = w[0] & 0xFFu, n = w[0] >> 16, states = kind == MOD_BIQUAD ? 2u : kind == MOD_COMPANDER ? 4u
                                : w[0] == MOD_BLOCK_VCA_LAYER ? 7u : kind == MOD_DYNAMICS ? 2u * MOD_SENSE + 8u : 0u;
                memset(w + 1 + n - states, 0, 4u * states);
                w += 1 + n;
            }
        }
    else if (p->kind == 3) {
        mod_envelope_filter *e = mod_envelope_of(p);
        e->dc = e->rect = e->smooth = e->light = e->band = e->low = 0.0f;
    } else if (p->kind == 2) {
        mod_rotary *r = mod_rotary_of(p);
        memset(r->low, 0, sizeof r->low), memset(r->phase, 0, sizeof r->phase), memset(r->ring, 0, sizeof r->ring);
        r->speed[0] = r->slow[0], r->speed[1] = r->slow[1], r->at = 0;
    } else {
        mod_phaser *f = mod_phaser_of(p);
        memset(f->s, 0, sizeof f->s), memset(f->m, 0, sizeof f->m);
        f->in[6] = f->in[7] = f->out[6] = f->out[7] = f->light = 0.0f;
        for (int i = 0; i < 3; i++) f->thump[i][6] = f->thump[i][7] = 0.0f;
    }
    for (uint32_t c = 0; c < p->chips; c++) {
        mod_chip *h = &p->chip[c];
        h->phase = h->x1 = h->held = h->c1 = h->c2 = h->out1 = 0.0f, h->write = h->edges = 0;
        memset(mod_cells(p) + h->ring, 0, h->history ? (h->decimation ? 2u : 4u) * h->history : 2u * h->cells);
    }
    p->lfo.control = NAN;                              /* the phase stays where the blob put it: Full's at its start */
}

static void mod_player_set_knob(mod_player *p, int knob, float position)
{
    if (knob >= 0 && knob < (int)p->knobs) p->knob[knob] = position;
}

/* the clock volts at the end of the next n samples, the phase moved on by them */
GP5_FAST static float mod_lfo_step(mod_lfo *o, const float *knob, int n)
{
    const mod_lfo_set *set = &o->set[o->switch_knob < o->count && knob[o->knob[o->switch_knob]] >= 0.5f];
    float mean = set->mean0, swing = set->swing0, rate = set->rate0, shape_at = 0.0f;
    for (uint32_t k = 0; k < o->count; k++) {
        float pos = knob[o->knob[k]];
        const float *at = o->at[k];
        int i = 0;
        while (i < MOD_GRID - 2 && pos > at[i + 1]) i++;
        float f = (pos - at[i]) / (at[i + 1] - at[i]);
        f = f < 0.0f ? 0.0f : f > 1.0f ? 1.0f : f;
        mean += set->mean[k][i] + (set->mean[k][i + 1] - set->mean[k][i]) * f;
        swing += set->swing[k][i] + (set->swing[k][i + 1] - set->swing[k][i]) * f;
        rate += set->rate[k][i] + (set->rate[k][i + 1] - set->rate[k][i]) * f;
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
    o->phase -= (float)(int)o->phase;   /* never negative: no floorf call from flash */
    return mean + swing * (a + (b - a) * rf);
}

/* A chip's clock edges over n samples, edge period ramping from t0 by dt a sample. Reading: out[i] = the staircase of
 * cells leaving the line, integrated over sample i - 1 (Full's chip is read a sample after it steps). Writing: the
 * input between samples, through the chip's transfer, into the cells. The cells read are always older than those
 * written in the same call (n edges never reach the line's length), so the two can run apart, read before any step. */
/* A history chip as one line at host rate: out[i] = the input cells x t host samples back, between the two samples
 * there, a sample late as Full's; t is the clock when the sample was half-way through the line. */
GP5_CODE_RAM static void mod_history_read(mod_player *p, mod_chip *h, float t0, float dt, int n, float *out)
{
    const int16_t *slot = mod_cells(p) + h->ring;
    uint32_t size = h->history, stride = h->decimation ? 1u : 2u;
    float last = h->out1, g = h->retained * h->unit, most = (float)(size - 2u);
    float position = (float)(h->write + size), advance = 1.0f;
    float cells = (float)h->cells;
    if (h->decimation) {
        /* Each entry is centred in its averaging window. Limit the midpoint correction to a small clock move. */
        advance = 1.0f / (float)h->decimation;
        position += ((float)h->edges - 0.5f * (float)(h->decimation - 1u)) * advance;
        float shift = 0.5f * cells * dt;
        shift = shift < -0.15f ? -0.15f : shift > 0.15f ? 0.15f : shift;
        cells *= advance / (1.0f + shift);
    } else
        cells /= 1.0f + 0.5f * cells * dt;
    float d0 = cells * (t0 + dt), d1 = cells * (t0 + dt * (float)n);       /* the delay is linear over the call */
    d0 = d0 < most ? d0 : most, d1 = d1 < most ? d1 : most;
    float r = position - d0, step = n > 1 ? advance - (d1 - d0) / (float)(n - 1) : advance;
    for (int i = 0; i < n; i++, r += step) {
        out[i] = last;
        uint32_t j = (uint32_t)r, k;
        float f = r - (float)j;
        j = j >= size ? j - size : j, k = j + 1u == size ? 0u : j + 1u;
        last = g * ((float)slot[stride * j] + ((float)slot[stride * k] - (float)slot[stride * j]) * f);
    }
    h->out1 = last;
}

MOD_INLINE int16_t mod_history_cell(const mod_chip *h, float x)
{
    float u = (x - h->nl_lo) * h->nl_step;
    int k = (int)u;
    k = k < 0 ? 0 : k > MOD_NL - 2 ? MOD_NL - 2 : k;
    float f = u - (float)k;
    int32_t c = (int32_t)(h->nl[k] + (h->nl[k + 1] - h->nl[k]) * (f < 0.0f ? 0.0f : f));
    return (int16_t)(c < -32767 ? -32767 : c > 32767 ? 32767 : c);
}

GP5_CODE_RAM static void mod_history_write(mod_chip *h, int16_t *slot, int n, const float *in)
{
    uint32_t size = h->history, at = h->write;
    if (h->decimation) {
        uint32_t phase = h->edges, decimation = h->decimation;
        float sum = h->x1, scale = 1.0f / (float)decimation;
        for (int i = 0; i < n; i++) {
            sum += in[i];
            if (++phase != decimation) continue;
            slot[at] = mod_history_cell(h, sum * scale);
            if (++at == size) at = 0;
            sum = 0.0f, phase = 0;
        }
        h->x1 = sum, h->edges = phase;
    } else
        for (int i = 0; i < n; i++) {
            slot[2u * at] = mod_history_cell(h, in[i]);
            if (++at == size) at = 0;
        }
    h->write = at;
}

GP5_CODE_RAM static void mod_chip_read(mod_player *p, mod_chip *h, float t0, float dt, int n, float *out)
{
    if (h->history) { mod_history_read(p, h, t0, dt, n, out); return; }
    const int16_t *cells = mod_cells(p) + h->ring;
    float phase = h->phase, held = h->held, c1 = h->c1, c2 = h->c2, last = h->out1, g = h->retained * h->unit;
    float k0 = h->taps[0] * g, k1 = h->taps[1] * g, k2 = h->taps[2] * g;
    uint32_t size = h->cells, at = h->write;
    for (int i = 0; i < n; i++) {
        out[i] = last;
        last = held;
        if (phase < 1.0f) {
            float t = t0 + dt * (float)(i + 1), from = 0.0f, acc = 0.0f;
            do {
                float c = (float)cells[at];
                acc += held * (phase - from), from = phase;
                held = k0 * c + k1 * c1 + k2 * c2, c2 = c1, c1 = c;
                if (++at == size) at = 0;
                phase += t;
            } while (phase < 1.0f);
            last = acc + held * (1.0f - from);
        }
        phase -= 1.0f;
    }
    h->held = held, h->c1 = c1, h->c2 = c2, h->out1 = last;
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

/* The compressors, gates and phasers play as Lites; their engines stay for the reducer's reference host. */
#ifdef MOD_REFERENCE
MOD_HOT static inline float mod_law(const mod_player *p, float knob, const float *y)
{
    return knob < (float)MOD_KNOBS ? mod_lerp(y, MOD_LAW, p->knob[(int)knob]) : y[0];
}

/* The sense filters run at audio rate. The rectifier and gain cell update every eight samples, or every sixteen
 * for an optical cell, with attack and release powers matching the interval. */
static inline float mod_detector_mix(float mix, int stride)
{
    float k = 1.0f - mix;
    k *= k, k *= k, k *= k;
    if (stride == 16) k *= k;
    return 1.0f - k;
}

/* the gain cell at the control volts (photocells: lit by them, `lit` set when they move on) and its drive */
MOD_HOT static inline float mod_cell(mod_dynamics *d, float control, int stride, float *drive)
{
    float key = control;
    if (d->cells > 0.0f) {
        float total = 0.0f;
        for (int j = 0; j < (int)d->cells; j++) {
            const float *c = d->cell[j];
            float light = control * c[4], target = c[2] + c[3] * (light >= 1.0f ? 1.0f : light <= 1e-9f ? 0.0f : mod_exp2(c[5] * mod_log2(light)));
            if (stride) d->lit[j] += mod_detector_mix(target > d->lit[j] ? c[0] : c[1], stride) * (target - d->lit[j]);
            total += d->lit[j];
        }
        key = mod_log2(total);
    }
    float u = (key - d->lo) * d->scale * (MOD_GAINS - 1);
    u = u < 0.0f ? 0.0f : u > (float)(MOD_GAINS - 1) ? (float)(MOD_GAINS - 1) : u;
    int k = (int)u < MOD_GAINS - 2 ? (int)u : MOD_GAINS - 2;
    float f = u - (float)k;
    *drive = d->drives[k] + (d->drives[k + 1] - d->drives[k]) * f;
    return mod_exp2(d->gains[k] + (d->gains[k + 1] - d->gains[k]) * f);
}

MOD_INLINE float mod_rectify(const mod_dynamics *d, float a, const float *table)
{
    if (table) return mod_lerp(table, MOD_RECTIFIER_POINTS, a / (a + 0.25f));
    float a2 = a * a;
    float c = d->clip * (a < 0.25f ? a * (1.0f + a2 * (-0.3333333f + a2 * 0.1333333f)) : 1.0f - 2.0f / (mod_exp2(2.885390f * a) + 1.0f));
    float over = (sqrtf(c * c + 1e-8f) - d->diode) * d->sharpness;
    float soft = over > 30.0f ? over : over < -4.0f ? mod_exp2(1.442695f * over)
               : 0.6931472f * mod_log2(1.0f + mod_exp2(1.442695f * over));
    return soft / d->sharpness;
}

GP5_CODE_RAM MOD_SMALL static void mod_dynamics_run(const mod_player *p, mod_dynamics *d, int sections, uint32_t feedback,
                                                    const float *rectifier, const float *x0, float *v, int n)
{
    int stride = rectifier && d->cells > 0.0f ? 16 : 8;
    float attack = mod_detector_mix(mod_law(p, d->knob[0], d->attack), stride);
    float release = mod_detector_mix(mod_law(p, d->knob[1], d->release), stride);
    float inverse_stride = stride == 16 ? 0.0625f : 0.125f;
    float gain = mod_law(p, d->knob[2], d->gain), rest = mod_law(p, d->knob[3], d->quiescent), peak[6];
    float sense = d->sense_knob < (float)MOD_KNOBS ? mod_lerp(d->sense_curve, MOD_CURVE, p->knob[(int)d->sense_knob]) : 1.0f;
    float at = d->knob[4] < (float)MOD_KNOBS ? p->knob[(int)d->knob[4]] * (MOD_LAW - 1) : 0.0f;
    int r = (int)at < MOD_LAW - 2 ? (int)at : MOD_LAW - 2;
    for (int c = 0; c < 6; c++) peak[c] = d->peak[r][c] + (d->peak[r + 1][c] - d->peak[r][c]) * (at - (float)r);
    float level = d->level, control = d->control, inv = 1.0f / d->clip;
    float drive, cell = mod_cell(d, control, 0, &drive), dcell = 0.0f, ddrive = 0.0f;
    for (int i = 0; i < n; i++, cell += dcell, drive += ddrive) {
        float x = x0[i], dx = x * drive, y = x * cell / sqrtf(1.0f + dx * dx);
        float t = feedback ? y : x;
        for (int j = 0; j < sections; j++) t = mod_svf(d->sense[j], d->s + 4 + 2 * j, t);
        t = gain * mod_svf(peak, d->s + 2, mod_svf(d->hp, d->s, sense * t));
        v[i] = y;
        if (i & (stride - 1)) continue;
        float rect = mod_rectify(d, inv * fabsf(t), rectifier);
        level += (rect > level ? attack : release) * (rect - level);
        int j = 0;                                      /* base: the map's volts at each knot above the rest */
        while (j < MOD_KNOTS - 1 && level >= d->knots[j + 1]) j++;
        control = rest + d->base[j] + d->slopes[j] * (level - d->knots[j]);
        float to_drive, to = mod_cell(d, control, stride, &to_drive);
        dcell = (to - cell) * inverse_stride, ddrive = (to_drive - drive) * inverse_stride;
    }
    d->level = level, d->control = control;
}

GP5_CODE_RAM static void mod_block_vca_run(mod_block_vca *restrict d, const float *x, float *out, int n, float makeup)
{
    float level = d->level, gain = d->gain, drive = d->saturation;
    if (!gain) gain = 1.0f, drive = d->drive;
    float over = level > d->threshold ? level - d->threshold : 0.0f;
    float target = 1.0f / (1.0f + d->ratio * over * (1.0f + d->knee * over));
    float saturation = d->drive * (1.0f + d->drive_change * (1.0f - target));
    float inverse = 1.0f / (float)n, step = (target - gain) * inverse, grow = (saturation - drive) * inverse;
    float z0 = d->z[0], z1 = d->z[1], z2 = d->z[2], z3 = d->z[3], sum = 0.0f;
    for (int i = 0; i < n; i++) {
        float sample = x[i], t = drive * sample;
        float u = gain * sample / sqrtf(1.0f + t * t);
        out[i] = makeup * (d->feed * u + (z0 + z1) + (z2 + z3));
        z0 = d->pole[0] * z0 + d->residue[0] * u;
        z1 = d->pole[1] * z1 + d->residue[1] * u;
        z2 = d->pole[2] * z2 + d->residue[2] * u;
        z3 = d->pole[3] * z3 + d->residue[3] * u;
        sum += fabsf(u);
        gain += step;
        drive += grow;
    }
    float diff = sum * inverse - level;
    d->level = level + (diff > 0.0f ? d->attack : d->release) * diff;
    d->gain = target, d->saturation = saturation;
    d->z[0] = z0, d->z[1] = z1, d->z[2] = z2, d->z[3] = z3;
}

#endif

/* each layer reads x and writes v: the first of a step reads its input where it is, the rest v in place */
GP5_CODE_RAM static void mod_layer(mod_player *p, uint32_t *w, const float *x, float *v, int n, float c0, float dc)
{
    uint32_t kind = w[0] & 0xFFu, aux = (w[0] >> 8) & 0xFFu;
    float *q = (float *)(void *)(w + 1);
    switch (kind) {
    case MOD_CLIP: {                                    /* drive, bias, out / drive, the bias's own value */
        float a = q[0], b = q[1], o = q[2], r = q[3];
        for (int i = 0; i < n; i++) {
            float u = a * x[i] + b;
            v[i] = o * (u / (1.0f + sqrtf(u * u + 1e-6f)) - r);
        }
        break;
    }
    case MOD_GAIN: {
        float g = q[0], o = q[1];
        for (int i = 0; i < n; i++) v[i] = g * x[i] + o;
        break;
    }
    case MOD_KNOB: {
        float g = mod_lerp(q, MOD_CURVE, p->knob[aux]);
        for (int i = 0; i < n; i++) v[i] = g * x[i];
        break;
    }
    case MOD_CONTROL:                                   /* lo, 1 / (hi - lo), the gain's knots over the clock volts */
        for (int i = 0; i < n; i++) v[i] = x[i] * mod_lerp(q + 2, MOD_CURVE, (c0 + dc * (float)(i + 1) - q[0]) * q[1]);
        break;
    case MOD_COMPANDER: {                               /* detector SVF, gain, attack mix, k, e0, gamma, feedback; states */
        float s[2] = { q[11], q[12] }, level = q[13], z = q[14], c[6] = { q[0], q[1], q[2], q[3], q[4], q[5] };
        float g = q[6], mix = q[7], k = q[8], e0 = q[9], gamma = q[10];
        if (aux & 2u) {
            mod_sect detector = mod_sect_of(c, g);
            float gain = 0.0f;
            for (int i = 0; i < n; i++) {
                float d = mod_sect_step(&detector, s, s + 1, aux & 1u ? z : x[i]);
                level += mix * ((d < 0.0f ? -d : d) - level);
                if (!(i & 3)) gain = k * mod_exp2(gamma * mod_log2((level > 0.0f ? level : 0.0f) + e0));
                z = v[i] = x[i] * gain;
            }
        } else
            for (int i = 0; i < n; i++) {
                float d = g * mod_svf(c, s, aux ? z : x[i]);
                level += mix * ((d < 0.0f ? -d : d) - level);
                z = v[i] = x[i] * k * mod_exp2(gamma * mod_log2((level > 0.0f ? level : 0.0f) + e0));
            }
        q[11] = s[0], q[12] = s[1], q[13] = level, q[14] = z;
        break;
    }
#ifdef MOD_REFERENCE
    case MOD_DYNAMICS: {
        if (w[0] == MOD_BLOCK_VCA_LAYER) {
            mod_block_vca_run((mod_block_vca *)(void *)q, x, v, n, 1.0f);
            break;
        }
        const float *rectifier = aux & MOD_RECTIFIER_TABLE ? q : 0;
        mod_dynamics *d = (mod_dynamics *)(void *)(q + (rectifier ? MOD_RECTIFIER_POINTS : 0));
        mod_dynamics_run(p, d, (int)((aux & ~MOD_RECTIFIER_TABLE) >> 1), aux & 1u, rectifier, x, v, n);
        break;
    }
#endif
    }
}

/* y = a y + g x: an added step's sum into its signal (a 1), the device's output (a 0) */
GP5_CODE_RAM static void mod_mix(float *y, const float *x, float a, float g, int n)
{
    for (int i = 0; i < n; i++) y[i] = a * y[i] + g * x[i];
}

/* skip: MOD_WET for the dry half, MOD_DRY for the wet half, 0 for the whole device; signal 0 is the input x0 */
MOD_SMALL static void mod_steps(mod_player *p, float (*sig)[MOD_BLOCK], const float *x0, int n, float c0, float dc,
                                const float *t0, const float *dt, uint32_t skip)
{
    uint32_t *w = (uint32_t *)(void *)(p + 1), *end = w + p->words;
    while (w < end) {
        uint32_t in = w[0], out = w[1], chip = w[2], add = w[3], layers = w[4];
        w += 5;
        if (chip < MOD_CHIPS) {
            uint32_t from = p->chip[chip].in;
            if (!(add & skip)) mod_chip_write(p, &p->chip[chip], t0[chip], dt[chip], n, from ? sig[from] : x0);
            continue;
        }
        if (add & skip) {
            if (!(add & MOD_ADD)) memset(sig[out], 0, 4u * (unsigned)n);
            for (uint32_t l = 0; l < layers; l++) w += 1 + (w[0] >> 16);
            continue;
        }
        float sum[MOD_BLOCK], *v = add & MOD_ADD ? sum : sig[out];
        const float *x = in ? sig[in] : x0;
        if (!layers) mod_mix(v, x, 0.0f, 1.0f, n);
        for (uint32_t l = 0; l < layers; l++, x = v) {
            uint32_t *u = w + 1 + (w[0] >> 16);
            if ((w[0] & 0xFFu) == MOD_KNOB && l + 1 < layers && (u[0] & 0xFFu) == MOD_KNOB) {
                float g = 1.0f;
                do {
                    g *= mod_lerp((const float *)(const void *)(w + 1), MOD_CURVE, p->knob[(w[0] >> 8) & 0xFFu]);
                    w += 1 + (w[0] >> 16);
                } while (++l < layers && (w[0] & 0xFFu) == MOD_KNOB);
                --l;
                for (int i = 0; i < n; i++) v[i] = g * x[i];
                continue;
            }
            if ((w[0] & 0xFFu) != MOD_BIQUAD) {
                mod_layer(p, w, x, v, n, c0, dc), w = u;
                continue;
            }
            uint32_t pair = l + 1 < layers && (u[0] & 0xFFu) == MOD_BIQUAD, *after = pair ? u + 1 + (u[0] >> 16) : u;
            static float none[2] = { 1.0f, 0.0f };   /* in RAM: const would read it from flash */
            const float *gain = l + 1 + pair < layers && (after[0] & 0xFFu) == MOD_GAIN ? (const float *)(void *)(after + 1) : none;
            mod_sects((float *)(void *)(w + 1), pair ? (float *)(void *)(u + 1) : 0, gain, x, v, n);
            l += pair + (gain != none), w = gain != none ? after + 3 : after;
        }
        if (add & MOD_ADD) mod_mix(sig[out], v, 1.0f, 1.0f, n);
    }
}

#ifdef MOD_REFERENCE
/* ModulationLite::process over n samples, the clock volts c0 + dc (i + 1). A stage's all-pass at coefficient a with
 * its Nyquist term ny (1 - a): d = b0 = p + r a, fb = b1 - a b0 = r (1 - a^2), p = (1 + ny) / 2, r = (1 - ny) / 2.
 * The stages' coefficients are looked up at a group's first sample and held over the group, with the loop's gain:
 * two samples where signal dependence is strong and eight otherwise; compact linear and lamp stages use 32 samples,
 * the lamp's light stepped over the group at once. */
#define MOD_GROUP 8
MOD_INLINE void mod_stage_z(const float *kj, const float *tab, int last, float c, float m, float *z)
{
    float q = c + m * (kj[0] + kj[1] * m);
    q = q < 0.0f ? 0.0f : q > (float)last ? (float)last : q;
    int at = (int)q < last ? (int)q : last - 1;
    float t = tab[at] + (tab[at + 1] - tab[at]) * (q - (float)at);
    z[0] = kj[2] + kj[3] * t, z[1] = kj[3] * (1.0f - t * t), z[2] = t;
}

/* the lamp's light `steps` samples on toward the control volts' (the photocell's lag), as a table position */
MOD_HOT static float mod_lamp(mod_phaser *f, float control, int steps, float span)
{
    float light = mod_exp2(f->gamma * mod_log2(control > 1e-9f ? control : 1e-9f)), k = light > f->light ? f->attack : f->release, kn = k;
    while (--steps > 0) kn *= k;
    f->light = light + kn * (f->light - light);
    return (mod_exp2(mod_log2(f->light > 1e-20f ? f->light : 1e-20f) / f->gamma) - f->lo) * span;
}

GP5_CODE_RAM MOD_SMALL static void mod_phaser_run(mod_phaser *f, float *x, int n, float c0, float dc, int color, float out_gain)
{
    int compact = (f->stages & MOD_PHASER_COMPACT) != 0;
    int points = compact ? MOD_PHASER_POINTS : MOD_TABLE;
    float inverse = 1.0f / (f->hi - f->lo), span = (float)(points - 1) * inverse;
    float g = f->g[color], in_gain = f->in_gain[color], dry_gain = f->dry[color];
    float thump_gain = f->thump_gain[color], z[MOD_STAGES + 1][3], k[MOD_STAGES][4];   /* a stage's d, fb, a */
    uint32_t stages = f->stages & (MOD_PHASER_COMPACT - 1u), tap = g != 0.0f ? f->tap : 0u, lamp = f->attack > 0.0f || f->release > 0.0f;
    int group = MOD_GROUP, follows = 0;
    for (uint32_t j = 0; j < stages; j++) {
        k[j][0] = f->sig_k[j] * (float)(points - 1), k[j][1] = f->sig_q[j] * (float)(points - 1),
        k[j][2] = 0.5f + 0.5f * f->nyquist[j], k[j][3] = 0.5f - 0.5f * f->nyquist[j];
        float signal = f->sig_k[j] * f->sig_k[j] + f->sig_q[j] * f->sig_q[j];
        follows |= signal > 0.0f;
        if (signal > 0.25f) group = 2;
    }
    if (compact && (!follows || lamp)) group *= 4;
    mod_sect in = mod_sect_of(f->in, in_gain), out = mod_sect_of(f->out, out_gain);
    float is1 = f->in[6], is2 = f->in[7], os1 = f->out[6], os2 = f->out[7];
    float thump[MOD_BLOCK];
    if (thump_gain != 0.0f) {
        mod_sect a = mod_sect_of(f->thump[0], 1.0f), b = mod_sect_of(f->thump[1], 1.0f),
                 c = mod_sect_of(f->thump[2], 1.0f);
        int stride = compact ? MOD_THUMP_STRIDE : 1;
        float phase = (c0 + dc - (f->lo + f->hi) * 0.5f) * inverse, previous = f->m[0];
        float dc_thump = dc * inverse * (float)stride;
        for (int at = 0; at < n; at += stride, phase += dc_thump) {
            float value = thump_gain * (mod_sect_step(&a, f->thump[0] + 6, f->thump[0] + 7, phase)
                                      + mod_sect_step(&b, f->thump[1] + 6, f->thump[1] + 7, phase)
                                      + mod_sect_step(&c, f->thump[2] + 6, f->thump[2] + 7, phase * phase));
            if (compact) {
                int end = at + stride < n ? at + stride : n;
                float delta = (value - previous) * (1.0f / MOD_THUMP_STRIDE);
                for (int j = at; j < end; j++) thump[j] = previous += delta;
            } else thump[at] = value;
            previous = value;
        }
        f->m[0] = previous;
    } else memset(thump, 0, (size_t)n * sizeof *thump);
    float state[MOD_STAGES + 1];
    memcpy(state, f->s, sizeof state);
    for (uint32_t j = stages + 1; j <= MOD_STAGES; j++) {
        z[j][0] = 1.0f, z[j][1] = z[j][2] = state[j] = 0.0f;
    }
    z[0][0] = f->hp[0], z[0][1] = f->hp[1], z[0][2] = -f->hp[2];
    for (int i0 = 0; i0 < n; i0 += group) {
        int end = n - i0 < group ? n : i0 + group;
        float c = c0 + dc * (float)(i0 + 1), gain = z[0][0];
        c = lamp ? mod_lamp(f, c, end - i0, span) : (c - f->lo) * span;
        for (uint32_t j = 1; j <= stages; j++) {
            mod_stage_z(k[j - 1], f->table + (j - 1u) * (unsigned)points, points - 1, c, f->m[j], z[j]);
            if (j <= tap) gain *= z[j][0];
        }
        float loop = g / (1.0f - g * gain);
        for (int i = i0; i < end; i++) {
            float v = mod_sect_step(&in, &is1, &is2, x[i]);
            if (g != 0.0f) {
                float held = state[0];
                if (tap > 0) held = z[1][0] * held + state[1];
                if (tap > 1) held = z[2][0] * held + state[2];
                if (tap > 2) held = z[3][0] * held + state[3];
                if (tap > 3) held = z[4][0] * held + state[4];
                v += loop * (gain * v + held);
            }
            float dry = z[0][0] * v + state[0];
            state[0] = z[0][1] * v - z[0][2] * state[0], v = dry;
            int follow = follows && i + 1 == end;
            #pragma GCC unroll 4
            for (uint32_t j = 1; j <= MOD_STAGES; j++) {
                float y = z[j][0] * v + state[j];
                state[j] = z[j][1] * v - z[j][2] * state[j];
                if (follow) f->m[j] = (v + y) * 0.5f;
                v = y;
            }
            v += dry_gain * dry + thump[i];
            x[i] = mod_sect_step(&out, &os1, &os2, v);
        }
    }
    memcpy(f->s, state, sizeof state);
    f->in[6] = is1, f->in[7] = is2, f->out[6] = os1, f->out[7] = os2;
}
#endif

/* Leslie.h's left mic, (cos + sin) / sqrt 2 of a rotor at `phase` turns: sin 2 pi (phase + 1/8), within 2e-5 */
MOD_INLINE float mod_facing(float phase)
{
    float t = phase + 0.125f;
    t = t >= 0.5f ? t - 1.0f : t;
    t = t > 0.25f ? 0.5f - t : t < -0.25f ? -0.5f - t : t;
    float x = 6.2831853f * t, x2 = x * x;
    return x * (1.0f + x2 * (-1.0f / 6.0f + x2 * (1.0f / 120.0f + x2 * (-1.0f / 5040.0f))));
}

/* Each rotor's facing goes linearly from its angle at the block's start to the one at its end (Leslie.h's speed and
 * angle, sample by sample): under 2 degrees a block at the horn's fast speed. */
GP5_CODE_RAM MOD_SMALL static void mod_rotary_process(mod_player *p, float *x, int frames)
{
    mod_rotary *r = mod_rotary_of(p);
    float gain = 1.0f + 5.0f * p->knob[1], inverse = 1.0f / gain, mix = p->knob[2], co = r->crossover;
    float low0 = r->low[0], low1 = r->low[1], facing[2], step[2], delay[2], depth[2];
    for (int k = 0; k < 2; k++) {
        float target = p->knob[0] > 0.5f ? r->fast[k] : r->slow[k], speed = r->speed[k], phase = r->phase[k];
        facing[k] = mod_facing(phase);
        for (int i = 0; i < frames; i++) {
            speed += (target > speed ? r->rise[k] : r->fall[k]) * (target - speed);
            if ((phase += speed) >= 1.0f) phase -= 1.0f;
        }
        r->speed[k] = speed, r->phase[k] = phase;
        step[k] = (mod_facing(phase) - facing[k]) / (float)frames, delay[k] = r->delay[k], depth[k] = r->depth[k];
    }
    uint32_t at = r->at;
    for (int i = 0; i < frames; i++) {
        float in = x[i], u = in * gain, wet = 0.0f;
        u = u < -3.0f ? -3.0f : u > 3.0f ? 3.0f : u;
        float driven = u * (27.0f + u * u) / (27.0f + 9.0f * u * u) * inverse;
        low0 += co * (driven - low0);
        low1 += co * (low0 - low1);
        float band[2] = { driven - low1, low1 };
        for (int k = 0; k < 2; k++) {
            float *ring = r->ring[k], f = facing[k] += step[k];
            ring[at] = band[k];
            float read = (float)(at + MOD_RING) - (1.0f + delay[k] * (1.0f - f));
            uint32_t j = (uint32_t)read;
            float a = ring[j & (MOD_RING - 1)], b = ring[(j + 1) & (MOD_RING - 1)];
            wet += (1.0f + depth[k] * f) * (a + (read - (float)j) * (b - a));
        }
        at = (at + 1) & (MOD_RING - 1);
        x[i] = in + mix * (wet - in);
    }
    r->low[0] = low0, r->low[1] = low1, r->at = at;
}

MOD_INLINE float mod_envelope_bound(float x, float limit)
{
    return x < -limit ? -limit : x > limit ? limit : x;
}

GP5_CODE_RAM MOD_SMALL static void mod_envelope_run(mod_player *p, float *x, int n)
{
    enum { ENV_FILTER_STRIDE = 8 };
    mod_envelope_filter *e = mod_envelope_of(p);
    float gain = mod_lerp(e->gain, MOD_LAW, p->knob[0]);
    float damp = mod_lerp(e->damping, MOD_LAW, p->knob[1]);
    float range = e->range[p->knob[2] >= 0.5f];
    int mode = p->knob[4] >= 0.5f ? (int)(2.0f * p->knob[3] + 0.5f) : 3;
    int drive = p->knob[5] >= 0.5f;
    const float *d = e->detector[drive];
    float offset = e->drive_offset[drive], direction = e->drive_direction[drive];
    float cut = e->input_cut * gain, rail = e->audio_limit;
    float dc = e->dc, rect = e->rect, smooth = e->smooth, light = e->light, band = e->band, low = e->low;
    for (int at = 0; at < n; at += ENV_FILTER_STRIDE) {
        /* The two LDRs track the same LED. A trapezoidal update solves the filter's feedback at each sample. */
        float g = range * (e->dark + e->span * light), b = damp + g;
        float normalize = 1.0f / (1.0f + b * g);
        int end = at + ENV_FILTER_STRIDE < n ? at + ENV_FILTER_STRIDE : n;
        for (int i = at; i < end; i++) {
            float input = x[i] - dc;
            dc += cut * input;
            input = mod_envelope_bound(-gain * input, rail);
            float detected = input >= 0.0f ? d[0] * input : -d[1] * input;
            detected -= d[2];
            detected = detected < 0.0f ? 0.0f : detected > d[3] ? d[3] : detected;
            rect += (detected > rect ? d[4] : d[5]) * (detected - rect);
            smooth += d[6] * (rect - smooth);
            float led = offset + direction * smooth;
            led = led < 0.0f ? 0.0f : led > e->led_limit ? e->led_limit : led;
            light += (led > light ? e->cell[0] : e->cell[1]) * (led - light);
            float hp = mod_envelope_bound(normalize * ((2.0f - damp) * input + b * band - low), rail);
            float bp = mod_envelope_bound(band - g * hp, rail);
            float lp = mod_envelope_bound(low - g * bp, rail);
            band += 2.0f * (bp - band), low += 2.0f * (lp - low);
            x[i] = e->output_gain * (mode == 0 ? lp : mode == 1 ? bp : mode == 2 ? hp : input);
        }
    }
    e->dc = dc, e->rect = rect, e->smooth = smooth, e->light = light, e->band = band, e->low = low;
}

GP5_FAST MOD_SMALL static void mod_run(mod_player *p, float *x, int frames, float (*sig)[MOD_BLOCK], uint32_t skip)
{
    if (p->kind == 3) { mod_envelope_run(p, x, frames); return; }
    if (p->kind == 2) { mod_rotary_process(p, x, frames); return; }
#ifdef MOD_REFERENCE
    uint32_t *w = (uint32_t *)(void *)(p + 1);
    if (!skip && p->kind == 0 && p->words == 6u + MOD_BLOCK_VCA_WORDS && !p->chips &&
        !w[0] && w[1] == p->output && w[2] >= MOD_CHIPS && !w[3] && w[4] == 1u && w[5] == MOD_BLOCK_VCA_LAYER) {
        mod_block_vca_run((mod_block_vca *)(void *)(w + 6), x, x, frames, p->gain);
        return;
    }
#endif
    float c0 = p->lfo.control, c1 = mod_lfo_step(&p->lfo, p->knob, frames);
    if (c0 != c0) c0 = c1;
    p->lfo.control = c1;
    float dc = (c1 - c0) / (float)frames;
#ifdef MOD_REFERENCE
    if (p->kind == 1) {
        mod_phaser *f = mod_phaser_of(p);
        int color = f->color < MOD_KNOBS && p->knob[f->color] >= 0.5f;
        float g = p->gain * (f->out_knob < MOD_KNOBS ? mod_lerp(f->out_curve, MOD_CURVE, p->knob[f->out_knob]) : 1.0f);
        mod_phaser_run(f, x, frames, c0, dc, color, g);
        return;
    }
#endif
    float t[MOD_CHIPS], dt[MOD_CHIPS], least = 1e30f;
    uint32_t chips = skip == MOD_WET ? 0 : p->chips;
    for (uint32_t c = 0; c < chips; c++) {                  /* host samples per clock edge, linear in the clock volts */
        mod_chip *h = &p->chip[c];
        float a = h->period + h->slope * c0, b = h->period + h->slope * c1;
        a = a < 0.09f ? 0.09f : a, b = b < 0.09f ? 0.09f : b;
        t[c] = a, dt[c] = (b - a) / (float)frames;
        h->retained = mod_exp2(-0.1660964f * h->loss * sqrtf(1e3f * b / 44100.0f));
        float reach = (float)(h->cells - 2u) * (a < b ? a : b);
        if (reach < least) least = reach;
    }
    int chunk = least >= (float)frames ? frames : least < 1.0f ? 1 : (int)least;
    for (int at = 0; at < frames; at += chunk) {
        int n = frames - at < chunk ? frames - at : chunk;
        float ts[MOD_CHIPS];
        for (uint32_t c = 0; c < chips; c++) {
            ts[c] = t[c] + dt[c] * (float)at;
            mod_chip_read(p, &p->chip[c], ts[c], dt[c], n, sig[p->chip[c].out]);
        }
        mod_steps(p, sig, x + at, n, c0 + dc * (float)at, dc, ts, dt, skip);
        mod_mix(x + at, sig[p->output], 0.0f, p->gain, n);
    }
}

/* x: frames (at most MOD_BLOCK) in the plugin's full-scale units, in place; sig: MOD_SIGNALS x MOD_BLOCK floats of scratch */
static void mod_player_process(mod_player *p, float *x, int frames, float (*sig)[MOD_BLOCK]) { mod_run(p, x, frames, sig, 0); }
static void mod_player_dry(mod_player *p, float *x, int frames, float (*sig)[MOD_BLOCK]) { mod_run(p, x, frames, sig, MOD_WET); }
static void mod_player_wet(mod_player *p, float *x, int frames, float (*sig)[MOD_BLOCK]) { mod_run(p, x, frames, sig, MOD_DRY); }

/* Marks the steps of a delay (kind 0) for its two halves; 0 when it has no such split (no line, or more than one place
 * where the line's output meets the dry signal before the output). The output step's input is the wet share (from a
 * chip) plus the dry share; the dry half keeps that and whatever the dry share needs. The halves stay plain: the
 * consumer plays dry(t) and adds the wet half's output L samples later (the link lag it already runs on, as
 * lean_wet.c does) so echo and repeats land on time. */
static int mod_player_halves(mod_player *p)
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
            if (mixed == 3u && i != out_at) {                   /* the line's output meets the dry signal: the wet half
                                                                 * keeps it, its delay makes the recursion plain */
                for (uint32_t k = 0; k < np[in]; k++) if (early_in[prod[in][k]]) feedback++;
                any = 0;
            }
            early_in[i] = any;
            if (chip) { w[3] |= MOD_WET; continue; }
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
    return 1;
}

/* Each half idles a hair off the whole (about one int16 LSB at its own idle point, knob-independent): settle both on
 * silence after reset and the consumer subtracts these constants where it adds the halves back together. dry_p and
 * wet_p are the two marked copies; sig is MOD_SIGNALS x MOD_BLOCK floats of scratch. */
static void mod_player_idle_trim(mod_player *dry_p, mod_player *wet_p, float (*sig)[MOD_BLOCK], int blocks, float *dry_dc, float *wet_dc)
{
    float dry[MOD_BLOCK] = { 0 }, wet[MOD_BLOCK] = { 0 };
    *dry_dc = *wet_dc = 0.0f;
    for (int b = 0; b < blocks; b++) {
        float zeros[MOD_BLOCK] = { 0 };
        mod_player_dry(dry_p, zeros, MOD_BLOCK, sig);
        mod_player_wet(wet_p, zeros, MOD_BLOCK, sig);
    }
    mod_player_dry(dry_p, dry, MOD_BLOCK, sig);
    mod_player_wet(wet_p, wet, MOD_BLOCK, sig);
    for (int i = 0; i < MOD_BLOCK; i++) *dry_dc += dry[i] / MOD_BLOCK, *wet_dc += wet[i] / MOD_BLOCK;
}

static int mod_player_fits_parts(const void *header, const uint8_t *body, uint32_t bytes, uint32_t room)
{
    mod_blob_header h;
    if (bytes < sizeof h + sizeof(mod_player)) return 0;
    memcpy(&h, header, sizeof h);
    if (h.magic != MOD_MAGIC || (h.version != MOD_VERSION && h.version != MOD_COMPACT_VERSION && h.version != MOD_ENVELOPE_VERSION) ||
        h.bytes != bytes - sizeof h || h.bytes > room || h.state > room - h.bytes) return 0;
    uint32_t kind;
    memcpy(&kind, body, sizeof kind);
    if (h.version == MOD_ENVELOPE_VERSION)
        return kind == 3u && h.bytes == sizeof(mod_player) + sizeof(mod_envelope_filter) && h.state == 0u;
    if (kind == 3u) return 0;
    if (kind != 1u) return 1;
#ifndef MOD_REFERENCE
    return 0;
#endif
    uint32_t geometry[2];
    if (h.bytes < sizeof(mod_player) + sizeof(mod_phaser)) return 0;
    memcpy(geometry, body + sizeof(mod_player), sizeof geometry);
    int compact = (geometry[0] & MOD_PHASER_COMPACT) != 0;
    uint32_t stages = geometry[0] & ~MOD_PHASER_COMPACT;
    unsigned points = compact ? MOD_PHASER_POINTS : MOD_TABLE;
    return (!compact || h.version == MOD_COMPACT_VERSION) && stages <= MOD_STAGES && geometry[1] <= stages &&
           h.bytes == sizeof(mod_player) + sizeof(mod_phaser) + MOD_STAGES * points * sizeof(float);
}

static int mod_player_fits(const void *blob, uint32_t bytes, uint32_t room)
{
    return bytes >= sizeof(mod_blob_header)
        && mod_player_fits_parts(blob, (const uint8_t *)blob + sizeof(mod_blob_header), bytes, room);
}

#endif
