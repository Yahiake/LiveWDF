#ifndef LIVEWDF_RIG_BUDGET_H
#define LIVEWDF_RIG_BUDGET_H

/* Patch admission for the GP-50 DSP, shared by the firmware, the on-device editor and the desktop/Android budget bars.
 * A rig fits when the worst-case block cost of its slots (fixed order, knob move included, from the per-model table)
 * stays within the headroom share of the block minus the reserve, and its model state fits the RAM arena. A rig that
 * does not fit is refused, never played with slots bypassed. C99 and C++, no heap. */

#include <stdint.h>

#define RIG_BUDGET_MAX_SLOTS 10u /* gate, comp, drive, dist, amp (preamp + power amp Lite), mod, eq, cab, delay, reverb */
#define RIG_BUDGET_HEADROOM_PERMILLE 850u

typedef struct {
    uint32_t block_cycles;   /* DSP cycles per 64-sample block: 278464 at 44.1 kHz */
    uint32_t reserve_cycles; /* held back for what can start at any time: looper, platform I/O */
    uint32_t ram_bytes;      /* arena for model state */
} rig_budget;

typedef struct {
    uint32_t cycles;    /* worst block; 0 for an empty slot */
    uint32_t ram_bytes;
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
    uint64_t cycles = 0, ram = 0;
    unsigned i;
    fit.limit_cycles = usable > budget->reserve_cycles ? (uint32_t)(usable - budget->reserve_cycles) : 0u;
    for (i = 0; i < count && i < RIG_BUDGET_MAX_SLOTS; ++i) {
        uint64_t share = fit.limit_cycles ? (uint64_t)slots[i].cycles * 1000u / fit.limit_cycles : 0xffffu;
        fit.share_permille[i] = (uint16_t)(share > 0xffffu ? 0xffffu : share);
        cycles += slots[i].cycles;
        ram += slots[i].ram_bytes;
    }
    fit.total_cycles = cycles > 0xffffffffu ? 0xffffffffu : (uint32_t)cycles;
    fit.total_ram = ram > 0xffffffffu ? 0xffffffffu : (uint32_t)ram;
    fit.fits = count <= RIG_BUDGET_MAX_SLOTS && cycles <= fit.limit_cycles && ram <= budget->ram_bytes;
    return fit;
}

#endif
