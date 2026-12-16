#include "lean_models.h"
#include "../embedded/rig_budget.h"
#include "../opengp5/lean_link.h"
#include <math.h>
#include <string.h>

const char *const lean_kind_name[LEAN_KINDS] = { "Gate", "Wah", "Comp", "Drive", "Dist", "Amp", "Mod", "EQ",
                                                 "Power", "Cab", "Delay", "Reverb" };

static uint32_t cycles(uint32_t slots) { return (uint32_t)(((uint64_t)slots * LEAN_CYCLES_PER_KSLOT + 999u) / 1000u); }

uint32_t lean_model_cycles(unsigned model)
{
    return model < lean_model_count ? cycles(lean_model_table[model].slots) : 0u;
}

uint32_t lean_model_ctl_cycles(unsigned model)
{
    if (model >= lean_model_count) return 0u;
    const lean_model *m = &lean_model_table[model];
    return m->engine == LEAN_ENGINE_HALL ? m->ctl * LEAN_CTL_WET_CPI_X100 / 100u
         : m->ctl * (m->engine == LEAN_ENGINE_MOD ? LEAN_CTL_MOD_CPI_X10 : LEAN_CTL_CPI_X10) / 10u;
}

/* p with `model` in `slot`: the run (ctl), each slot's share of the bar and the bar */
typedef struct { rig_fit fit; uint16_t ctl; uint32_t bar[LEAN_SLOTS], total; } placed;

static placed place(const lean_patch *p, unsigned slot, unsigned model)
{
    /* the measured limit (lean_models.h) takes the place of rig_budget's headroom */
    rig_budget budget = { LEAN_BLOCK_CYCLES, LEAN_BLOCK_CYCLES * RIG_BUDGET_HEADROOM_PERMILLE / 1000u - LEAN_LIMIT_CYCLES,
                          LEAN_LITE_SLOTS * LEAN_RAM_ARENA, GP5_BLOCK, LEAN_CTL_WINDOW, LEAN_OVERLAP_CYCLES };
    rig_cost c[LEAN_SLOTS];
    uint32_t wet = 0, run;
    uint16_t there = 0;                                  /* the slots on the control CPU: the run and the hall */
    placed r;
    memset(&r, 0, sizeof r);
    for (unsigned i = 0; i < LEAN_SLOTS; i++) {
        unsigned s = p->order[i], m = s == slot ? model : p->slot[s].model;
        const lean_model *d = m < lean_model_count ? &lean_model_table[m] : 0;
        int hall = d && d->engine == LEAN_ENGINE_HALL;
        /* the plain Delay has no DSP player (its 0.5 s line is 88 KB, the DSP's delay arena 11.8 KB): the run plays it */
        c[i].cycles = d && d->engine == LEAN_ENGINE_DELAY ? LEAN_LIMIT_CYCLES + 1u : lean_model_cycles(m);
        c[i].ram_bytes = d && d->engine == LEAN_ENGINE_LITE ? d->ram : 0u;
        c[i].ctl_cycles = d && !hall && d->ram <= LEAN_CTL_ARENA ? lean_model_ctl_cycles(m) : 0u;
        if (hall) wet += lean_model_ctl_cycles(m), there |= (uint16_t)(1u << s);
    }
    budget.ctl_window = wet < LEAN_CTL_WINDOW ? LEAN_CTL_WINDOW - wet : 1u;
    r.fit = rig_split(&budget, c, LEAN_SLOTS, LEAN_OVF_WAIT_CYCLES, LEAN_PRE_CYCLES, LEAN_OVF_MAX, &run);
    uint32_t front = 0;
    for (unsigned i = 0; run && !(run >> i & 1u); i++) front += c[i].cycles;
    r.total = !run ? 0u : front > LEAN_OVERLAP_CYCLES ? LEAN_OVF_WAIT_CYCLES : front < LEAN_OVF_WAIT_CYCLES ? LEAN_OVF_WAIT_CYCLES - front : 0u;
    for (unsigned i = 0; i < LEAN_SLOTS; i++) {
        unsigned s = p->order[i], m = s == slot ? model : p->slot[s].model;
        if (run >> i & 1u) r.ctl |= (uint16_t)(1u << s);
        r.bar[s] = (r.ctl | there) >> s & 1u ? (uint32_t)((uint64_t)lean_model_ctl_cycles(m) * LEAN_LIMIT_CYCLES / LEAN_CTL_WINDOW)
                                             : lean_model_cycles(m);
        r.total += r.bar[s];
    }
    return r;
}

uint32_t lean_budget_limit(void) { return 2u * LEAN_LIMIT_CYCLES; }

uint32_t lean_patch_cycles(const lean_patch *p) { return place(p, LEAN_SLOTS, 0).total; }

uint32_t lean_budget_try(const lean_patch *p, unsigned slot, unsigned model, int *fits)
{
    placed r = place(p, slot, model);
    *fits = r.fit.fits;
    return r.total;
}

uint16_t lean_patch_place(const lean_patch *p) { return place(p, LEAN_SLOTS, 0).ctl; }

int lean_patch_early(const lean_patch *p)
{
    uint32_t front = 0;
    for (unsigned i = 0; i < LEAN_SLOTS && !(p->ctl >> p->order[i] & 1u); i++) front += lean_model_cycles(p->slot[p->order[i]].model);
    return p->ctl && front <= LEAN_OVERLAP_CYCLES;
}

uint32_t lean_slot_bar(const lean_patch *p, unsigned slot, uint32_t *before)
{
    placed r = place(p, LEAN_SLOTS, 0);
    *before = 0;
    for (unsigned i = 0; i < LEAN_SLOTS && p->order[i] != slot; i++) *before += r.bar[p->order[i]];
    return r.bar[slot];
}

unsigned lean_cycles_pct(uint32_t c)
{
    uint32_t limit = lean_budget_limit();
    return (unsigned)((c * 100ull + limit - 1u) / limit);
}

void lean_slot_set(lean_slot *s, unsigned model)
{
    s->model = (lean_model_id)model;
    s->on = 1;
    for (unsigned k = 0; k < LEAN_KNOBS; k++)
        s->knob[k] = model < lean_model_count ? lean_model_table[model].knob_default[k] : 0u;
}

unsigned lean_throw_of(unsigned model)                   /* a member row's throw byte (past its knobs), or 0xFFu */
{
    return model < lean_model_count && lean_model_table[model].knobs < LEAN_KNOBS
        ? lean_model_table[model].knob_default[lean_model_table[model].knobs] : 0xFFu;
}

const lean_switch *lean_switch_of(unsigned model)
{
    unsigned t = lean_throw_of(model);
    for (unsigned i = 0; i < lean_switch_count; i++) {
        const lean_switch *sw = &lean_switch_table[i];
        if (sw->model == model) return sw;
        if (t != 0xFFu)
            for (unsigned j = 0; j < sw->throws; j++)
                if (sw->member[j] == model) return sw;
    }
    return 0;
}

unsigned lean_switch_knob_of(const lean_switch *sw, unsigned model)
{
    const lean_model *m = &lean_model_table[model];
    const char *label = lean_model_table[sw->model].knob_name[sw->knob];
    for (unsigned k = 0; k < m->knobs; k++)
        if (!strcmp(m->knob_name[k], label)) return k;
    return LEAN_KNOBS;
}

int lean_turn_switch(lean_slot *s, unsigned knob, int detents)
{
    const lean_switch *sw = lean_switch_of(s->model);
    if (!sw || knob != lean_switch_knob_of(sw, s->model)) return 0;
    unsigned t = lean_throw_of(s->model);
    if (t >= sw->throws) t = (s->knob[knob] * (sw->throws - 1u) + 127u) / 255u;
    t = (unsigned)(((int)t + detents % sw->throws + sw->throws) % sw->throws);
    lean_slot next;
    lean_slot_set(&next, lean_throw_member(sw->model, t));
    next.on = s->on;
    const lean_model *from = &lean_model_table[s->model], *to = &lean_model_table[next.model];
    unsigned next_knob = lean_switch_knob_of(sw, next.model);
    for (unsigned k = 0; k < from->knobs; k++)
        if (k != knob)
            for (unsigned j = 0; j < to->knobs; j++)
                if (j != next_knob && !strcmp(from->knob_name[k], to->knob_name[j])) next.knob[j] = s->knob[k];
    if (next_knob < LEAN_KNOBS) next.knob[next_knob] = (uint8_t)(t * 255u / (sw->throws - 1u));
    *s = next;
    return 1;
}

unsigned lean_throw_member(unsigned model, unsigned t)   /* the row that plays throw t: its fit, the nearest below */
{
    const lean_switch *sw = lean_switch_of(model);
    return sw ? sw->member[t < sw->throws ? t : sw->throws - 1u] : model;
}

/* Least squares on the cab's own poles at the correction's points, as the pack fits a cab, each step then at the cab's
 * loudness under a guitar amp (pack_models.py fit_cab's band). The basis is the DSP's SVF (lean_rig.c): per section the
 * band pass g (1 - z^-2) / D and the low pass g^2 (1 + z^-1)^2 / D of g = tan(pi fc / fs), q = 1 / Q. */
void lean_cab_adjust(const uint8_t *cab, unsigned p, uint8_t *out)
{
    enum { M = 1u + 2u * LEAN_ADJUST_SECTIONS };
    uint32_t n, bytes;
    memcpy(&n, cab + 8, 4);
    memcpy(&bytes, cab + 12, 4);
    memcpy(out, cab, bytes);
    if (p >= lean_playback_count || n > LEAN_ADJUST_SECTIONS) return;
    const unsigned m = 1u + 2u * n;
    const float *pole = (const float *)(const void *)(cab + LEAN_BLOB_HEADER), *mix = pole + 3u * n;
    const float *c = lean_playback_table[p].correction;
    static float gram[M][M], rhs[LEAN_CAB_STEPS][M], loud[LEAN_CAB_STEPS][2];   /* off the control CPU's 4 KB stack */
    memset(gram, 0, sizeof gram), memset(rhs, 0, sizeof rhs), memset(loud, 0, sizeof loud);
    for (unsigned k = 0; k < LEAN_ADJUST_POINTS; k++) {
        float w = lean_adjust_w[k], z1r = cosf(w), z1i = -sinf(w), z2r = z1r * z1r - z1i * z1i, z2i = 2.0f * z1r * z1i;
        float f = w * (44100.0f / 6.28318531f), lo = f * f / 40000.0f, hi = 1.0f + f * f / 640000.0f;
        float band = f * lo / (1.0f + lo) / (hi * hi), br[M], bi[M];
        br[0] = 1.0f, bi[0] = 0.0f;
        for (unsigned i = 0; i < n; i++) {
            float g = pole[3u * i + 1u] / pole[3u * i], q = (1.0f / pole[3u * i] - 1.0f) / g - g, a = 1.0f + g * g;
            float dr = a + g * q + (2.0f * g * g - 2.0f) * z1r + (a - g * q) * z2r, di = (2.0f * g * g - 2.0f) * z1i + (a - g * q) * z2i;
            float s = 1.0f / (dr * dr + di * di), nr = g * (1.0f - z2r), ni = -g * z2i;
            br[1u + 2u * i] = (nr * dr + ni * di) * s, bi[1u + 2u * i] = (ni * dr - nr * di) * s;
            nr = g * g * (1.0f + 2.0f * z1r + z2r), ni = g * g * (2.0f * z1i + z2i);
            br[2u + 2u * i] = (nr * dr + ni * di) * s, bi[2u + 2u * i] = (ni * dr - nr * di) * s;
        }
        for (unsigned a = 0; a < m; a++)
            for (unsigned b = 0; b <= a; b++) gram[a][b] += br[a] * br[b] + bi[a] * bi[b];
        for (unsigned t = 0; t < LEAN_CAB_STEPS; t++) {
            float hr = 0.0f, hj = 0.0f;
            for (unsigned j = 0; j < m; j++) hr += mix[t * m + j] * br[j], hj += mix[t * m + j] * bi[j];
            float tr = hr * c[2u * k] - hj * c[2u * k + 1u], ti = hr * c[2u * k + 1u] + hj * c[2u * k];
            loud[t][0] += band * (hr * hr + hj * hj), loud[t][1] += band * (tr * tr + ti * ti);
            for (unsigned j = 0; j < m; j++) rhs[t][j] += br[j] * tr + bi[j] * ti;
        }
    }
    for (unsigned a = 0; a < m; a++)                      /* Cholesky, the lower triangle in place */
        for (unsigned b = 0; b <= a; b++) {
            float s = gram[a][b];
            for (unsigned j = 0; j < b; j++) s -= gram[a][j] * gram[b][j];
            gram[a][b] = a == b ? sqrtf(s) : s / gram[b][b];
        }
    float *o = (float *)(void *)(out + LEAN_BLOB_HEADER) + 3u * n;
    for (unsigned t = 0; t < LEAN_CAB_STEPS; t++) {
        float y[M], g = sqrtf(loud[t][0] / loud[t][1]);
        for (unsigned a = 0; a < m; a++) {
            y[a] = g * rhs[t][a];
            for (unsigned j = 0; j < a; j++) y[a] -= gram[a][j] * y[j];
            y[a] /= gram[a][a];
        }
        for (unsigned a = m; a-- > 0;) {
            for (unsigned j = a + 1u; j < m; j++) y[a] -= gram[j][a] * y[j];
            y[a] /= gram[a][a];
        }
        memcpy(o + t * m, y, 4u * m);
    }
}
