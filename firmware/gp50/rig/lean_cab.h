/* The cab (Bank 2008's parallel second-order filter fitted from a factory IR, pack_models.py fit_cab) and the noise gate
 * (the desktop's DSP gate, plugin/source/NoiseGate.h: the Boss NS-2's suppressor, on one channel at 44.1 kHz),
 * for the processor that plays them: the DSP's rig (lean_rig.c) or the control CPU's run (opengp5/nds32/lean_firmware.c).
 * The includer may place the block code with LEAN_CAB_CODE and the knob step with LEAN_CAB_FAST. */
#ifndef LEAN_CAB_H
#define LEAN_CAB_H
#include <math.h>
#include <string.h>
#include "../ui/lean_models.h"
#include "../opengp5/lean_link.h"
#ifndef LEAN_CAB_CODE
#define LEAN_CAB_CODE
#endif
#ifndef LEAN_CAB_FAST
#define LEAN_CAB_FAST
#endif

typedef struct { float g1, g2, g3, n1, n2; } cab_section;

typedef struct {
    float direct;
    cab_section s[LEAN_CAB_SECTIONS];
    float blob[LEAN_CAB_SECTIONS * 3u + LEAN_CAB_STEPS * (1u + 2u * LEAN_CAB_SECTIONS + 2u * LEAN_CAB_ALLPASS)];   /* poles, mixes, all-passes */
    float to[1u + 2u * LEAN_CAB_SECTIONS];          /* the mix the knobs ask for, reached over a few blocks */
    float state[LEAN_CAB_SECTIONS][2];
    float allpass[2u * LEAN_CAB_ALLPASS], allpass_to[2u * LEAN_CAB_ALLPASS], allpass_state[2];   /* a1, a2 */
    uint32_t sections;
} lean_cab;

typedef struct { float a[3], b[3], s[3], gain, step, fall, settle, held; } lean_gate;   /* low-passes v = a x + b s */

LEAN_CAB_CODE static void cab_block(lean_cab *c, float *x, float level)
{
    static float y[GP5_BLOCK];
    /* a 32nd of the way a block: a whole new cab (Adjusted for) glides in without a click, a quarter clicked */
    c->direct += 0.03125f * (c->to[0] - c->direct);
    for (unsigned i = 0; i < c->sections; i++) {
        c->s[i].n1 += 0.03125f * (c->to[1u + 2u * i] - c->s[i].n1);
        c->s[i].n2 += 0.03125f * (c->to[2u + 2u * i] - c->s[i].n2);
    }
    for (unsigned i = 0; i < 2u * LEAN_CAB_ALLPASS; i++) c->allpass[i] += 0.03125f * (c->allpass_to[i] - c->allpass[i]);
    for (unsigned n = 0; n < GP5_BLOCK; n++) y[n] = c->direct * x[n];
    for (unsigned i = 0; i < c->sections; i += 2u) {        /* two sections a pass, as the Lite player pairs them */
        cab_section p = c->s[i], d = c->s[i + 1u];          /* v2 = s2 + g v1, as mod_sect_step */
        float pg = p.g3 / p.g2, dg = d.g3 / d.g2, pn1 = p.n1 + p.n2 * pg, dn1 = d.n1 + d.n2 * dg;
        float s1 = c->state[i][0], s2 = c->state[i][1], t1 = c->state[i + 1u][0], t2 = c->state[i + 1u][1];
        pg *= 2.0f, dg *= 2.0f;
        for (unsigned n = 0; n < GP5_BLOCK; n++) {
            float v1 = p.g1 * s1 + p.g2 * (x[n] - s2), w1 = d.g1 * t1 + d.g2 * (x[n] - t2);
            y[n] += pn1 * v1 + p.n2 * s2 + dn1 * w1 + d.n2 * t2;
            s1 = 2.0f * v1 - s1, s2 += pg * v1, t1 = 2.0f * w1 - t1, t2 += dg * w1;
        }
        c->state[i][0] = s1, c->state[i][1] = s2, c->state[i + 1u][0] = t1, c->state[i + 1u][1] = t2;
    }
    float a1 = c->allpass[0], a2 = c->allpass[1], d1 = c->allpass_state[0], d2 = c->allpass_state[1];
    for (unsigned n = 0; n < GP5_BLOCK; n++) {               /* Tightness moves only the phase, as the plugin's CabShape */
        float v = y[n], o = a2 * v + d1;
        d1 = a1 * (v - o) + d2, d2 = v - a2 * o;
        x[n] = level * o;
    }
    c->allpass_state[0] = d1, c->allpass_state[1] = d2;
}

LEAN_CAB_FAST static void cab_step(const float *table, unsigned n, uint8_t knob, float *to)
{
    float t = (float)knob * ((float)(LEAN_CAB_STEPS - 1u) / 255.0f), f;
    unsigned k = (unsigned)t;
    if (k >= LEAN_CAB_STEPS - 1u) k = LEAN_CAB_STEPS - 2u;
    f = t - (float)k;
    const float *a = table + k * n, *b = a + n;
    for (unsigned i = 0; i < n; i++) to[i] = a[i] + f * (b[i] - a[i]);
}

LEAN_CAB_CODE static void cab_mix(lean_cab *c, const uint8_t *knob)        /* transparency's mix, tightness's all-passes */
{
    unsigned n = 1u + 2u * c->sections;
    cab_step(c->blob + 3u * c->sections, n, knob[1], c->to);
    cab_step(c->blob + 3u * c->sections + LEAN_CAB_STEPS * n, 2u * LEAN_CAB_ALLPASS, knob[2], c->allpass_to);
}

static float cab_level(uint8_t knob) { return expf(((float)knob - 128.0f) * (12.0f / 128.0f * 0.115129255f)); }

/* the blob's sections in c->blob: 1 when they are a whole cab, then playing from silence at the knobs' mix */
static int cab_load(lean_cab *c, uint32_t count, uint32_t bytes, const uint8_t *knob)
{
    if (count > LEAN_CAB_SECTIONS || (count & 1u)
        || bytes != LEAN_BLOB_HEADER + 4u * (3u * count + LEAN_CAB_STEPS * (1u + 2u * count + 2u * LEAN_CAB_ALLPASS))) return 0;
    c->sections = count;
    for (unsigned i = 0; i < count; i++) {
        c->s[i].g1 = c->blob[3u * i], c->s[i].g2 = c->blob[3u * i + 1u], c->s[i].g3 = c->blob[3u * i + 2u];
        c->state[i][0] = c->state[i][1] = 0.0f;
    }
    cab_mix(c, knob);
    memcpy(c->allpass, c->allpass_to, sizeof c->allpass), memset(c->allpass_state, 0, sizeof c->allpass_state);
    c->direct = c->to[0];
    for (unsigned i = 0; i < count; i++) c->s[i].n1 = c->to[1u + 2u * i], c->s[i].n2 = c->to[2u + 2u * i];
    return 1;
}

/* NoiseGate.h's charge current through the 1SS133 and 220 ohms at 0..4 V across both, and its constants */
static float gate_charge[64] = {
    0.0f, 2.3366e-10f, 1.3551e-09f, 6.7369e-09f, 3.2562e-08f, 1.564e-07f, 7.4845e-07f, 3.5383e-06f, 1.588e-05f,
    5.9973e-05f, 0.00016375f, 0.00032578f, 0.00052618f, 0.00074965f, 0.00098753f, 0.001235f, 0.0014892f, 0.0017482f,
    0.0020111f, 0.0022768f, 0.002545f, 0.002815f, 0.0030866f, 0.0033597f, 0.0036338f, 0.003909f, 0.004185f, 0.0044618f,
    0.0047393f, 0.0050175f, 0.0052961f, 0.0055753f, 0.0058549f, 0.0061349f, 0.0064152f, 0.006696f, 0.006977f,
    0.0072583f, 0.0075399f, 0.0078218f, 0.0081038f, 0.0083861f, 0.0086686f, 0.0089513f, 0.0092342f, 0.0095173f,
    0.0098005f, 0.010084f, 0.010367f, 0.010651f, 0.010935f, 0.011219f, 0.011503f, 0.011787f, 0.012071f, 0.012355f,
    0.01264f, 0.012924f, 0.013209f, 0.013493f, 0.013778f, 0.014063f, 0.014348f, 0.014633f
};
#define GATE_VOLTS (0.8232f * 1.26f / 0.8706f / RIG_VOLTS)   /* its volts per plugin full scale, the rig is at RIG_VOLTS */
#define GATE_CEILING 0.5963f
#define GATE_DIODE 0.04048f

LEAN_CAB_CODE static void gate_block(lean_gate *g, float *x)
{
    float c = g->s[0], d = g->s[1], f = g->s[2], held = g->held;
    for (unsigned n = 0; n < GP5_BLOCK; n++) {
        float v = GATE_VOLTS * x[n], lp = g->a[0] * v + g->b[0] * c, peak, drop;
        c = 2.0f * lp - c, v -= lp;
        lp = g->a[1] * v + g->b[1] * d, d = 2.0f * lp - d;
        lp = g->a[2] * (v - lp) + g->b[2] * f, f = 2.0f * lp - f;
        peak = v + g->gain * lp, peak = peak < 0.0f ? -peak : peak;
        if ((drop = ((peak < 2.0f ? peak : 2.0f) - held) * (63.0f / 4.0f)) > 0.0f) {
            unsigned at = drop < 62.0f ? (unsigned)drop : 62u;
            held += g->step * (gate_charge[at] + (drop - (float)at) * (gate_charge[at + 1u] - gate_charge[at]));
        }
        held = g->settle + (held - g->settle) * g->fall;
        /* the ceiling diode over one sample as NoiseGate.h's: e^u by a cubic 2^r (expf cost 2.5k a block), log1p by its Pade */
        if (held > GATE_CEILING) {
            float t = (held - GATE_CEILING) * (1.442695f / GATE_DIODE), r = t - (float)(int)t;
            union { float f; uint32_t u; } q = { 1.0f + r * (0.69543f + r * (0.22694f + r * 0.07738f)) };
            q.u += (uint32_t)(int)t << 23, q.f *= 6.15e-11f / (44100.0f * 4.7e-6f * GATE_DIODE);
            held -= GATE_DIODE * q.f * (6.0f + q.f) / (6.0f + 4.0f * q.f);
        }
        x[n] *= 0.8330f * (held < 1e-5f ? 1e-5f : held > 1.6f ? 1.6f : held);
    }
    g->s[0] = c, g->s[1] = d, g->s[2] = f, g->held = held;
}

static float gate_taper(float p)            /* the NS-2's pots' track, 15 % at half travel */
{
    float odds = p <= 0.0f ? 0.0f : p >= 1.0f ? 1e30f : powf(p / (1.0f - p), 1.78f), t = 0.15f * odds / (0.85f + 0.15f * odds);
    return t > 1e-4f ? t : 1e-4f;
}

static void gate_knobs(lean_gate *g, uint8_t threshold, uint8_t decay)
{
    float r = 2.2e3f + gate_taper(1.0f - (float)threshold / 255.0f) * 1e6f, rf = r * 1.82e6f / (r + 1.82e6f);
    float rd = 4.7e3f + gate_taper((float)decay / 255.0f) * 250e3f, drain = 1.0f / rd + 3.961e-6f;
    const float rc[3] = { 47e3f * 47e-9f, 220.0f * 10e-6f, rf * 100e-12f };   /* coupling, ground, feedback */
    for (unsigned i = 0; i < 3u; i++) {
        float w = 0.5f / (rc[i] * 44100.0f), t = tanf(w < 1.4f ? w : 1.4f);
        g->a[i] = t / (1.0f + t), g->b[i] = 1.0f / (1.0f + t);
    }
    g->gain = rf / 220.0f, g->step = 1.0f / (44100.0f * 4.7e-6f), g->fall = expf(-drain * g->step);
    g->settle = (-0.3096f / rd + 0.1727f * 3.961e-6f) / drain;
}

#endif
