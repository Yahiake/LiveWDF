#ifndef LIVEWDF_RIG_BUDGET_H
#define LIVEWDF_RIG_BUDGET_H

/* Patch admission for the GP-50 DSP, shared by the firmware, the on-device editor and the desktop/Android budget bars.
 * A rig fits when the worst-case block cost of its slots (fixed order, knob move included, from the per-model table)
 * stays within the headroom share of the block minus the reserve, its model state fits the RAM arena, and the slots
 * played on the control CPU stay within that CPU's span between link exchanges. A rig that does not fit is refused,
 * never played with slots bypassed. C99 and C++, no heap. */

#include <stdint.h>

#define RIG_BUDGET_MAX_SLOTS 12u /* gate, wah, comp, drive, dist, preamp, mod, eq, power amp, cab, delay, reverb */
#define RIG_BUDGET_HEADROOM_PERMILLE 850u
/* the control-side constraint, as pack_models.py overflow() models it: the link's wire time must leave 90 % of the
 * block, and the control CPU never takes more than 65 % */

typedef struct {
    uint32_t block_cycles;  /* DSP cycles per 64-sample block: 278464 at 44.1 kHz; the fit's and the bars' unit */
    uint32_t reserve_cycles; /* held back for what can start at any time: looper, platform I/O */
    uint32_t ram_bytes;      /* arena for model state */
    uint32_t block_samples;  /* samples per DSP block at the build (the link exchanges once per such block) */
    uint32_t ctl_window;     /* the control CPU's room for a run per block, in its own cycles; 0 = no control CPU */
} rig_budget;

typedef struct {
    uint32_t cycles;     /* worst block on the DSP, in the block_cycles unit; 0 for an empty slot */
    uint32_t ram_bytes;
    uint32_t ctl_cycles; /* the slot's worst block on the control CPU, its knob move included, in the control CPU's
                          * own cycles at the build's block; the caller folds the run's knob-move rise into one slot */
} rig_cost;

typedef struct {
    int fits;
    uint32_t total_cycles, limit_cycles, total_ram;
    uint16_t share_permille[RIG_BUDGET_MAX_SLOTS]; /* of limit_cycles, for the budget bars */
} rig_fit;

static inline rig_fit rig_fits(const rig_budget* budget, const rig_cost* slots, unsigned count)
{
    rig_fit fit = {0, 0, 0, 0, {0}};
    uint64_t usable = (uint64_t)budget->block_cycles * RIG_BUDGET_HEADROOM_PERMILLE / 1000u;
    uint64_t cycles = 0, ram = 0, ctl = 0;
    unsigned i;
    const uint32_t dsp_limit = usable > budget->reserve_cycles ? (uint32_t)(usable - budget->reserve_cycles) : 0u;
    uint64_t window = budget->block_samples ? (uint64_t)budget->ctl_window * 64u / budget->block_samples : 0u;
    for (i = 0; i < count && i < RIG_BUDGET_MAX_SLOTS; ++i) {
        cycles += slots[i].cycles;
        ram += slots[i].ram_bytes;
        ctl += slots[i].ctl_cycles;
    }
    ctl = budget->block_samples ? ctl * 64u / budget->block_samples : 0u; /* to the block_cycles unit */
    fit.total_cycles = cycles > 0xffffffffu ? 0xffffffffu : (uint32_t)cycles;
    fit.total_ram = ram > 0xffffffffu ? 0xffffffffu : (uint32_t)ram;
    fit.fits = count <= RIG_BUDGET_MAX_SLOTS && cycles <= dsp_limit && (!ctl || !window || ctl <= window)
               && ram <= budget->ram_bytes;
    /* For a patch with slots on the control CPU the binding wall can be the window, not the DSP: the limit is then
     * the DSP total scaled by the window's use, so the bars read 100 % at that edge. All-DSP use, or the DSP edge
     * binding, keeps the plain DSP limit. */
    uint64_t dsp_use = dsp_limit ? cycles * 1000u / dsp_limit : 0xffffu;
    uint64_t ctl_use = ctl && window ? ctl * 1000u / window : 0u;
    fit.limit_cycles = ctl_use > dsp_use ? (uint32_t)((cycles * 1000u + ctl_use - 1u) / ctl_use) : dsp_limit;
    for (i = 0; i < count && i < RIG_BUDGET_MAX_SLOTS; ++i) {
        uint64_t share = fit.limit_cycles ? (uint64_t)slots[i].cycles * 1000u / fit.limit_cycles : 0xffffu;
        fit.share_permille[i] = (uint16_t)(share > 0xffffu ? 0xffffu : share);
    }
    return fit;
}

#endif
