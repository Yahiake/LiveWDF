#ifndef LIVEWDF_GP50_SIM_H
#define LIVEWDF_GP50_SIM_H

/* A simulated GP-50 speaking the device side of the link (link/gp50_link.h), so the Rig apps and the tests run end to
 * end without a pedal. C99, no heap, as the firmware's dispatcher will be. Every figure here is SIMULATED: the cycle
 * budget is the GP-50's measured 278,464 cycles per 64 samples, model costs are E22's emulated Thumb slot counts per
 * Lite taken as cycles, store and RAM sizes come from gp50-lean-firmware.md §2. */

#include "gp50_link.h"

#ifdef __cplusplus
extern "C" {
#endif

#define GP50_SIM_MODELS 40
#define GP50_SIM_PATCHES 16
#define GP50_SIM_STORE (512u * 1024u)
#define GP50_SIM_STAGING (64u * 1024u)

typedef struct {
    uint8_t key[GP50_KEY_BYTES];
    char name[GP50_NAME_BYTES];
    uint8_t kind, knobs, user;
    uint32_t cycles, ram, offset;
} gp50_sim_model;

typedef struct gp50_sim {
    gp50_sim_model model[GP50_SIM_MODELS];
    int models;
    gp50_patch patch[GP50_SIM_PATCHES];
    int patches;
    gp50_patch edit;
    uint8_t store[GP50_SIM_STORE];
    uint32_t store_used;
    uint8_t staging[GP50_SIM_STAGING];
    gp50_receiver receiver;
    gp50_decoder decoder;
    uint32_t cycles_per_slot_milli, now, next_push, late, noise;
    uint32_t last[GP50_SLOTS_MAX], worst[GP50_SLOTS_MAX];
    uint16_t push_ms;
    uint8_t mask, seq, pending_knobs;
    char pending_name[GP50_NAME_BYTES];
    void (*emit)(void* user, const uint8_t* bytes, size_t count);
    void* user;
} gp50_sim;

void gp50_sim_init(gp50_sim* sim, uint32_t cycles_per_slot_milli);
void gp50_sim_input(gp50_sim* sim, const uint8_t* bytes, size_t count);
/* Budget and meter pushes that are due at `now_ms`. */
void gp50_sim_tick(gp50_sim* sim, uint32_t now_ms);
/* A knob turned or a patch chosen on the pedal itself. */
void gp50_sim_turn(gp50_sim* sim, int slot, int knob, int value);
int gp50_sim_load(gp50_sim* sim, int patch);

#ifdef __cplusplus
}
#endif

#endif
