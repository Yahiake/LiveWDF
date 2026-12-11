/* What the lean UI needs from the audio engine and the patch store. The GP-50 build sends these to the DSP
 * (opengp5/nds32/lean_firmware.c); the UI never touches audio itself. Slot list and per-slot costs come from the
 * patch and the model table (lean_models.h); measured costs, when the engine has them, in the status. */
#ifndef LEAN_ENGINE_H
#define LEAN_ENGINE_H
#include "lean_models.h"

typedef struct {
    uint8_t loop_state, loop_can_undo, loop_undone;
    uint32_t loop_pos, loop_len, loop_rec, loop_cap;   /* looper codec blocks (lean_looper_seconds) */
    float tuner_hz;                                     /* 0: no clear pitch */
    float in_peak, out_peak;                            /* 0..1 since the last status */
    uint32_t slot_cycles[LEAN_SLOTS];                   /* measured worst per block, 0 = not measured */
    uint8_t loading;                                    /* model data on its way to the DSP */
    int8_t battery, charging;                           /* 0..4 bars, charger in; -1: not read yet */
} lean_engine_status;

void lean_engine_load(const lean_patch *p);
void lean_engine_knob(unsigned slot, unsigned knob, uint8_t value);
void lean_engine_level(uint8_t level);
void lean_engine_slot_on(unsigned slot, int on);
void lean_engine_order(const uint8_t *order);
void lean_engine_tempo(uint16_t bpm10);
void lean_engine_metronome(int on, unsigned beats, unsigned level);   /* beats per bar 1..8, level 0..100 */
enum { LEAN_PEDAL_VOLUME, LEAN_PEDAL_WAH, LEAN_PEDAL_OFF };  /* the treadle's job: the level's squared taper, the Wah slot's knob, or nothing */
void lean_engine_pedal_wah(uint8_t value, int mode);
int lean_engine_pedal_raw(unsigned *raw);               /* the expression jack's ADC count; 0: none read */
void lean_engine_ring_led(unsigned sw, int on);          /* footswitch A / B: red on, green off; -1: the default */
void lean_engine_looper(int cmd);                       /* enum lean_loop_cmd */
void lean_engine_looper_levels(uint8_t rec, uint8_t play);
void lean_engine_tuner(int on, int mute);
void lean_engine_status_get(lean_engine_status *s);

int lean_store_load(unsigned n, lean_patch *p);         /* 1: a saved patch was there */
int lean_store_save(unsigned n, const lean_patch *p);   /* 0: saved */

#define LEAN_GAIN_0DB 120u                              /* gains in half dB from -60 dB */
/* settings of the pedal, not of a patch; a4: Hz - 420, cab_for: the amp every cab is adjusted for (lean_models.h),
 * jack: what the EXP/FS jack holds, reverse: two switches as next / previous, exp_heel / exp_toe: the pedal's ADC
 * range, 0: stock's; the metronome's beats per bar and level (its tempo is the patch's) */
enum { LEAN_JACK_VOLUME, LEAN_JACK_WAH, LEAN_JACK_SWITCH, LEAN_JACK_SWITCHES, LEAN_JACK_OFF };  /* Off last: a saved global keeps its value */
typedef struct { uint8_t input, output, usb, a4, cab_for, jack, reverse; uint16_t exp_heel, exp_toe; uint8_t metro_beats, metro_level; } lean_global;
void lean_engine_global(const lean_global *g);
int lean_global_load(lean_global *g);                   /* 1: saved ones were there */
int lean_global_save(const lean_global *g);             /* 0: saved */
#endif
