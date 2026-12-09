#include "lean_models.h"
#include "../../../embedded/rig_budget.h"

const char *const lean_kind_name[LEAN_KINDS] = { "Gate", "Drive", "Amp", "Power", "EQ", "Cab", "Delay", "Reverb" };

static uint32_t cycles(uint32_t slots) { return (uint32_t)(((uint64_t)slots * LEAN_CYCLES_PER_KSLOT + 999u) / 1000u); }

uint32_t lean_model_cycles(unsigned model)
{
    return model < lean_model_count ? cycles(lean_model_table[model].slots) : 0u;
}

static rig_fit patch_fit(const lean_patch *p, unsigned slot, unsigned model)
{
    const uint32_t steady = LEAN_OVERHEAD_CYCLES + LEAN_LOOPER_CYCLES;
    const uint32_t spike = LEAN_OVERHEAD_CYCLES + LEAN_LOOPER_WORST_CYCLES
                           - LEAN_BLOCK_CYCLES * (1000u - RIG_BUDGET_HEADROOM_PERMILLE) / 1000u;
    const rig_budget budget = { LEAN_BLOCK_CYCLES, steady > spike ? steady : spike, 4u * LEAN_RAM_ARENA };
    rig_cost c[LEAN_SLOTS];
    for (unsigned s = 0; s < LEAN_SLOTS; s++) {
        unsigned m = s == slot ? model : p->slot[s].model;
        c[s].cycles = lean_model_cycles(m);
        c[s].ram_bytes = m < lean_model_count && lean_model_table[m].engine == 0u ? lean_model_table[m].ram : 0u;
    }
    return rig_fits(&budget, c, LEAN_SLOTS);
}

uint32_t lean_budget_limit(void)
{
    lean_patch empty = { .slot = { { LEAN_NO_MODEL }, { LEAN_NO_MODEL }, { LEAN_NO_MODEL }, { LEAN_NO_MODEL },
                                   { LEAN_NO_MODEL }, { LEAN_NO_MODEL }, { LEAN_NO_MODEL }, { LEAN_NO_MODEL } } };
    return patch_fit(&empty, LEAN_SLOTS, 0).limit_cycles;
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
    return (unsigned)((c * 100ull + LEAN_BLOCK_CYCLES - 1u) / LEAN_BLOCK_CYCLES);
}

void lean_slot_set(lean_slot *s, unsigned model)
{
    s->model = (uint8_t)model;
    s->on = 1;
    for (unsigned k = 0; k < LEAN_KNOBS; k++)
        s->knob[k] = model < lean_model_count ? lean_model_table[model].knob_default[k] : 0u;
}
