#include "lean_models.h"
#include "../../../embedded/rig_budget.h"
#include "../opengp5/lean_link.h"
#include "../audio/lean_looper.h"
#include <math.h>
#include <string.h>

const char *const lean_kind_name[LEAN_KINDS] = { "Gate", "Wah", "Comp", "Drive", "Dist", "Amp", "Mod", "EQ",
                                                 "Power", "Cab", "Delay", "Reverb" };

static uint32_t cycles(uint32_t slots) { return (uint32_t)(((uint64_t)slots * LEAN_CYCLES_PER_KSLOT + 999u) / 1000u); }

uint32_t lean_model_cycles(unsigned model)
{
    return model < lean_model_count ? cycles(lean_model_table[model].slots) : 0u;
}

/* the control CPU's worst block for a model at the build's block (pack_models.py estimates its instructions as
 * slots * block / 40), its knob move included, in the control CPU's own cycles */
uint32_t lean_model_ctl_cycles(unsigned model)
{
    return model < lean_model_count
               ? (uint32_t)((uint64_t)lean_model_table[model].slots * GP5_BLOCK / 40u * LEAN_CTL_CPI_X10 / 10u)
               : 0u;
}

static rig_fit patch_fit(const lean_patch *p, unsigned slot, unsigned model)
{
    /* the 10 % margin on the measured overhead takes the place of rig_budget's headroom */
    const rig_budget budget = { LEAN_BLOCK_CYCLES, LEAN_OVERHEAD_CYCLES * 11u / 10u
                                - LEAN_BLOCK_CYCLES * (1000u - RIG_BUDGET_HEADROOM_PERMILLE) / 1000u,
                                LEAN_LITE_SLOTS * LEAN_RAM_ARENA, GP5_BLOCK, LEAN_LINK_BYTES };
    rig_cost c[LEAN_SLOTS];
    for (unsigned s = 0; s < LEAN_SLOTS; s++) {
        unsigned m = s == slot ? model : p->slot[s].model;
        c[s].cycles = !(p->ctl >> s & 1u) ? lean_model_cycles(m) : p->ctl & ((1u << s) - 1u) ? 0u : LEAN_OVF_WAIT_CYCLES;
        c[s].ctl_cycles = p->ctl >> s & 1u ? lean_model_ctl_cycles(m) : 0u;
        c[s].ram_bytes = m < lean_model_count && lean_model_table[m].engine == 0u ? lean_model_table[m].ram : 0u;
    }
    if (p->ctl)                                     /* the run's knob move costs one slot's extra work (pack_models.py) */
        for (unsigned s = 0; s < LEAN_SLOTS; s++)
            if (p->ctl >> s & 1u) {
                c[s].ctl_cycles += lean_model_ctl_cycles(p->slot[s].model) / 10u;
                break;
            }
    return rig_fits(&budget, c, LEAN_SLOTS);
}

uint32_t lean_budget_limit(void)
{
    lean_patch empty;
    for (unsigned s = 0; s < LEAN_SLOTS; s++) empty.slot[s].model = LEAN_NO_MODEL;
    empty.ctl = 0;
    return patch_fit(&empty, LEAN_SLOTS, 0).limit_cycles;
}

uint32_t lean_looper_cycles(unsigned state)
{
    return state == LEAN_LOOP_RECORDING || state == LEAN_LOOP_OVERDUB ? LEAN_LOOP_REC_CYCLES
           : state == LEAN_LOOP_PLAYING ? LEAN_LOOP_PLAY_CYCLES : 0u;
}

uint32_t lean_patch_cycles(const lean_patch *p) { return patch_fit(p, LEAN_SLOTS, 0).total_cycles; }

uint32_t lean_budget_try(const lean_patch *p, unsigned slot, unsigned model, int *fits)
{
    rig_fit f = patch_fit(p, slot, model);
    *fits = f.fits;
    return f.total_cycles;
}

unsigned lean_cycles_pct(uint32_t c)
{
    uint32_t limit = lean_budget_limit();
    return (unsigned)((c * 100ull + limit - 1u) / limit);
}

void lean_slot_set(lean_slot *s, unsigned model)
{
    s->model = (uint8_t)model;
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
    for (unsigned i = 0; i < lean_switch_count; i++)
        if (lean_switch_table[i].model == model ||
            (t != 0xFFu && memchr(lean_switch_table[i].member, model, lean_switch_table[i].throws)))
            return &lean_switch_table[i];
    return 0;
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
