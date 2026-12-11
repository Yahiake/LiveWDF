/* The rig's delay and hall, wet only, on the control CPU (E23's split, embedded/rig_link.h): the DSP sends the signal
 * at their place in the rig over the audio link and adds what comes back there, LEAN_WET_LEAD samples after it played. The delay line is
 * read that much early and the hall's outputs tap its lines that much before their ends (its shortest line is 1,502
 * samples), so the wet lands on time and the dry signal gets no added latency. Delay times start at 20 ms, above the lead. Mod sweeps the
 * repeats as the desktop echo's chorus does (OutputEffects.cpp Chorus: a triangle adding up to 1.5 ms, 0.1 to 5 Hz);
 * its chorus of the dry signal stays with the DSP's Mod slot. */
#include "lean_wet.h"

#define WET_SWEEP 67u                              /* 1.5 ms */
#define WET_LINE (22050u + LEAN_WET_LEAD + GP5_BLOCK + WET_SWEEP)    /* 0.5 s of delay and the sweep */
#define HALL_RATE 4u                               /* the network at 11.025 kHz (E23: 6 lines, Householder) */
#define HT(x) ((x) * 2u / HALL_RATE)
#define HALL_LEAD (LEAN_WET_LEAD / HALL_RATE)

static float line[WET_LINE], echo_ring[LEAN_WET_LEAD], sweep_phase;
static uint32_t at;

/* The hall (adapted from Dreamcatcher dsp/hall.h via the pack firmware's effects.h, MIT, Copyright (c) 2026 the
 * Dreamcatcher contributors): four Schroeder allpasses into six feedback lines with a Householder matrix, at a quarter
 * of the rate behind a [1 2 2 2 1]/8 decimator, linearly interpolated back up. */
static const uint32_t hall_delay[6] = { HT(751), HT(1069), HT(1277), HT(1487), HT(1709), HT(2113) };
static const uint32_t hall_diffuser[4] = { 71u / 2u, 53u / 2u, 191u / 2u, 139u / 2u };
static const float hall_pole[6] = { 0.087998f, 0.124929f, 0.148905f, 0.172935f, 0.198116f, 0.243257f };
static float hall_lines[HT(751) + HT(1069) + HT(1277) + HT(1487) + HT(1709) + HT(2113)];
static float hall_diffusers[(71u + 53u + 191u + 139u) / 2u];
static float hall_gain[6], hall_absorption[6], hall_down, hall_last[2];
static uint32_t hall_line_next[6], hall_diffuser_next[4], hall_age;
static uint8_t hall_decay_knob = 0xFFu;

static void hall_decay(float seconds)
{
    for (unsigned i = 0; i < 6u; i++)        /* the decay of the full-length line, as on the DSP before */
        hall_gain[i] = powf(10.0f, -3.0f * (float)(hall_delay[i] * HALL_RATE) / (44100.0f * seconds))
                       * (1.0f - hall_pole[i]) * 0.40824829f;
}

static void hall_step(float input, float *left, float *right)
{
    float *l = hall_diffusers, mix[6], tap[6], total = 0.0f;
    for (unsigned i = 0; i < 4u; i++) {
        uint32_t pos = hall_diffuser_next[i];
        float stored = hall_age >= hall_diffuser[i] ? l[pos] : 0.0f, sum = input + 0.6f * stored;
        l[pos++] = sum;
        hall_diffuser_next[i] = pos == hall_diffuser[i] ? 0 : pos;
        l += hall_diffuser[i];
        input = stored - 0.6f * sum;
    }
    l = hall_lines;
    for (unsigned i = 0; i < 6u; i++) {
        uint32_t t = hall_line_next[i] + HALL_LEAD;
        mix[i] = hall_age >= hall_delay[i] ? l[hall_line_next[i]] : 0.0f;
        tap[i] = hall_age + HALL_LEAD >= hall_delay[i] ? l[t < hall_delay[i] ? t : t - hall_delay[i]] : 0.0f;
        total += mix[i];
        l += hall_delay[i];
    }
    *left = 0.404f * (tap[0] + tap[2] + tap[4]);
    *right = 0.404f * (tap[1] + tap[3] + tap[5]);
    total *= 2.0f / 6.0f;
    l = hall_lines;
    for (unsigned i = 0; i < 6u; i++) {
        uint32_t pos = hall_line_next[i];
        float filtered = hall_gain[i] * 2.44948974f * (mix[i] - total) + hall_pole[i] * hall_absorption[i];
        hall_absorption[i] = filtered;
        l[pos++] = filtered + ((i & 1u) ? -0.5f : 0.5f) * input;
        hall_line_next[i] = pos == hall_delay[i] ? 0 : pos;
        l += hall_delay[i];
    }
    if (hall_age < hall_delay[5]) hall_age++;
}

void lean_wet_block(const lean_wet *p, const float *in, float *left, float *right)
{
    static float hall_in[GP5_BLOCK];
    float mix_d = p->delay_on ? (float)p->delay[0] / 255.0f : 0.0f, fb = p->delay_on ? 0.85f * (float)p->delay[1] / 255.0f : 0.0f;
    float mix_r = p->hall_on ? (float)p->hall[0] / 255.0f : 0.0f;
    uint32_t d = (uint32_t)(44.1f * (20.0f + 480.0f * (float)p->delay[2] / 255.0f));
    float sweep = (float)p->delay[3] * (66.15f / 255.0f), step = (0.1f + 4.9f * (float)p->delay[4] / 255.0f) / 44100.0f;
    if (p->hall_on && p->hall[1] != hall_decay_knob) hall_decay_knob = p->hall[1], hall_decay(1.0f + 4.0f * (float)hall_decay_knob / 255.0f);
    if (!p->hall_on && hall_age) {
        hall_age = 0;
        hall_down = hall_last[0] = hall_last[1] = 0.0f;
        for (unsigned i = 0; i < 6u; i++) hall_absorption[i] = 0.0f, hall_line_next[i] = 0;
        for (unsigned i = 0; i < 4u; i++) hall_diffuser_next[i] = 0;
    }
    for (unsigned n = 0; n < GP5_BLOCK && !p->delay_on; n++, at++) {   /* off: the line only takes the input, as on */
        line[at % WET_LINE] += in[n];
        line[(at + LEAN_WET_LEAD) % WET_LINE] = echo_ring[at % LEAN_WET_LEAD] = 0.0f;
        left[n] = right[n] = 0.0f;
        hall_in[n] = in[n];
    }
    for (unsigned n = 0; n < GP5_BLOCK && p->delay_on; n++) {
        if ((sweep_phase += step) >= 1.0f) sweep_phase -= 1.0f;
        float back = sweep * fabsf(2.0f * sweep_phase - 1.0f), f = back - (float)(uint32_t)back;
        uint32_t w = at % WET_LINE, r = (at + WET_LINE + LEAN_WET_LEAD - d - (uint32_t)back) % WET_LINE;
        float now = echo_ring[at % LEAN_WET_LEAD], echo;
        line[w] += in[n];
        echo = line[r] + f * (line[(r + WET_LINE - 1u) % WET_LINE] - line[r]);
        echo_ring[at % LEAN_WET_LEAD] = echo;
        line[(at + LEAN_WET_LEAD) % WET_LINE] = fb * echo;
        left[n] = right[n] = mix_d * echo;
        hall_in[n] = in[n] + mix_d * now;
        at++;
    }
    if (!p->hall_on) return;
    for (unsigned n = 0; n < GP5_BLOCK; n += HALL_RATE) {
        float x = 0.125f * hall_down + 0.25f * (hall_in[n] + hall_in[n + 1] + hall_in[n + 2]) + 0.125f * hall_in[n + 3], l, r;
        hall_down = hall_in[n + 3];
        hall_step(x, &l, &r);
        for (unsigned k = 0; k < HALL_RATE; k++) {
            float t = (float)(k + 1u) / HALL_RATE;
            left[n + k] += mix_r * (hall_last[0] + t * (l - hall_last[0]));
            right[n + k] += mix_r * (hall_last[1] + t * (r - hall_last[1]));
        }
        hall_last[0] = l, hall_last[1] = r;
    }
}
