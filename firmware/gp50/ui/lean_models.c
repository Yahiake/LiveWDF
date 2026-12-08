#include "lean_models.h"

const char *const lean_kind_name[LEAN_KINDS] = {
    "Gate", "Comp", "Drive", "Dist", "Amp", "Mod", "EQ", "Cab", "Delay", "Reverb"
};

/* Stub catalogue: the real list and costs come from the plan store (7E 21) and the Lite budget stream. */
const lean_model lean_model_table[] = {
    { "Noise Gate", LEAN_GATE, 2, 4000, { "Thresh", "Release" }, { 90, 128 } },
    { "Dyna Comp", LEAN_COMP, 3, 18000, { "Sens", "Output", "Attack" }, { 140, 128, 100 } },
    { "Ross Comp", LEAN_COMP, 3, 20000, { "Sustain", "Level", "Tone" }, { 128, 128, 128 } },
    { "TS808", LEAN_DRIVE, 3, 42000, { "Drive", "Tone", "Level" }, { 110, 128, 150 } },
    { "Klon", LEAN_DRIVE, 3, 48000, { "Gain", "Treble", "Output" }, { 90, 128, 160 } },
    { "Micro Amp", LEAN_DRIVE, 1, 22000, { "Gain" }, { 128 } },
    { "DOD 250", LEAN_DRIVE, 2, 30000, { "Gain", "Level" }, { 128, 128 } },
    { "RAT", LEAN_DIST, 3, 46000, { "Dist", "Filter", "Volume" }, { 150, 100, 128 } },
    { "Big Muff", LEAN_DIST, 3, 70000, { "Sustain", "Tone", "Volume" }, { 160, 128, 128 } },
    { "Fuzz Face", LEAN_DIST, 2, 120000, { "Fuzz", "Volume" }, { 200, 128 } },
    { "Plexi", LEAN_AMP, 6, 110000, { "Gain", "Mid", "Master", "Bass", "Treble", "Presence" },
      { 150, 128, 110, 128, 140, 120 } },
    { "Deluxe", LEAN_AMP, 3, 95000, { "Volume", "Treble", "Bass" }, { 120, 140, 128 } },
    { "AC15", LEAN_AMP, 4, 90000, { "Volume", "Cut", "Treble", "Bass" }, { 130, 100, 140, 128 } },
    { "5150", LEAN_AMP, 6, 125000, { "Gain", "Mid", "Master", "Low", "High", "Presence" },
      { 170, 100, 100, 140, 128, 128 } },
    { "Chorus", LEAN_MOD, 3, 9000, { "Rate", "Depth", "Mix" }, { 80, 128, 128 } },
    { "Phaser", LEAN_MOD, 2, 11000, { "Rate", "Depth" }, { 70, 160 } },
    { "Leslie", LEAN_MOD, 3, 16000, { "Speed", "Drive", "Mix" }, { 0, 90, 200 } },
    { "Graphic EQ", LEAN_EQ, 5, 10000, { "Low", "Mid", "High", "Lo Mid", "Hi Mid" }, { 128, 128, 128, 128, 128 } },
    { "Cab 4x12", LEAN_CAB, 3, 14000, { "Mic", "Lo Cut", "Hi Cut" }, { 128, 40, 200 } },
    { "Cab 1x12", LEAN_CAB, 3, 14000, { "Mic", "Lo Cut", "Hi Cut" }, { 128, 60, 190 } },
    { "Digital Dly", LEAN_DELAY, 3, 7000, { "Mix", "Feedback", "Time" }, { 80, 90, 128 } },
    { "Tape Echo", LEAN_DELAY, 4, 15000, { "Mix", "Feedback", "Time", "Wow" }, { 90, 110, 128, 60 } },
    { "Hall", LEAN_REVERB, 3, 26000, { "Mix", "Decay", "Tone" }, { 70, 128, 128 } },
    { "Spring", LEAN_REVERB, 3, 18000, { "Mix", "Dwell", "Tone" }, { 80, 128, 128 } },
};
const unsigned lean_model_count = sizeof lean_model_table / sizeof lean_model_table[0];

uint32_t lean_budget_limit(void)
{
    return LEAN_BLOCK_CYCLES * (LEAN_HEADROOM_PCT - LEAN_LOOPER_RESERVE_PCT) / 100u;
}

static uint32_t slot_cycles(unsigned model)
{
    return model < lean_model_count ? lean_model_table[model].worst_cycles : 0u;
}

uint32_t lean_patch_cycles(const lean_patch *p)
{
    uint32_t c = LEAN_IO_CYCLES;
    for (unsigned s = 0; s < LEAN_SLOTS; s++) c += slot_cycles(p->slot[s].model);
    return c;
}

uint32_t lean_budget_try(const lean_patch *p, unsigned slot, unsigned model, int *fits)
{
    uint32_t c = lean_patch_cycles(p) - slot_cycles(p->slot[slot].model) + slot_cycles(model);
    *fits = c <= lean_budget_limit();
    return c;
}

unsigned lean_cycles_pct(uint32_t cycles)
{
    return (unsigned)((cycles * 100ull + LEAN_BLOCK_CYCLES - 1u) / LEAN_BLOCK_CYCLES);
}

void lean_slot_set(lean_slot *s, unsigned model)
{
    s->model = (uint8_t)model;
    s->on = 1;
    for (unsigned k = 0; k < LEAN_KNOBS; k++)
        s->knob[k] = model < lean_model_count ? lean_model_table[model].knob_default[k] : 0u;
}
