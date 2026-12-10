/* The cab (Bank 2008's parallel second-order filter fitted from a factory IR, pack_models.py fit_cab) and the noise gate,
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

typedef struct { float env, gain, at; uint32_t open; } lean_gate;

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

LEAN_CAB_CODE static void gate_block(lean_gate *g, float *x)
{
    const float open_at = g->at;
    for (unsigned n = 0; n < GP5_BLOCK; n++) {
        float a = x[n] < 0.0f ? -x[n] : x[n];
        g->env += (a > g->env ? 0.2f : 0.0005f) * (a - g->env);
        g->open = g->open ? g->env > 0.7f * open_at : g->env > open_at;
        g->gain += (g->open ? 0.01f : 0.0002f) * ((float)g->open - g->gain);
        x[n] *= g->gain;
    }
}

static float gate_threshold(uint8_t knob) { return 1e-5f * expf((float)knob * (3.0f / 255.0f * 2.30258509f)); }   /* -100..-40 dB of a volt */

#endif
