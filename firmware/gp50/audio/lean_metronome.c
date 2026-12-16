/* The metronome, added to the output after the looper (opengp5/dsp/firmware.h), so no loop records it and no amp or cab
 * plays it. The tempo in tenths of a BPM is added up every sample and a beat is METRO_BEAT of it: a click starts on
 * its exact sample wherever it falls in a block, and the beats never drift. A click is a sine decaying in 3 ms, the
 * bar's first an octave up and louder. */
#include <stdint.h>
#ifndef LEAN_METRO_HOT
#define LEAN_METRO_HOT
#endif
#define METRO_BEAT 26460000u                /* 44,100 samples x 600 tenths of a BPM */
#define METRO_LEN 1024u                     /* the click's samples, -67 dB at the end */

typedef struct { uint32_t bpm10, acc, left; uint8_t on, beats, beat; float gain, a1, y1, y2; } lean_metro;

/* on | beats per bar << 1 | level 0..100 << 8; switched on, the next sample is the bar's first beat */
static void lean_metro_set(lean_metro *m, uint32_t v)
{
    if ((v & 1u) && !m->on) m->acc = METRO_BEAT - m->bpm10, m->beat = 0, m->left = 0;
    m->on = (uint8_t)(v & 1u);
    m->beats = (uint8_t)(v >> 1 & 15u) ? (uint8_t)(v >> 1 & 15u) : 1u;
    m->gain = (float)(v >> 8 & 127u) * 0.005f;
}

/* at most one beat a block, and a click (METRO_LEN) has ended before the next (11,025 samples at 240 BPM) */
LEAN_METRO_HOT static void lean_metro_process(lean_metro *m, float *l, float *r, unsigned frames)
{
    uint32_t bpm10 = m->bpm10, to = METRO_BEAT - m->acc;
    unsigned n = 0;
    m->acc += frames * bpm10;
    if (to <= frames * bpm10) {                  /* the beat's sample: the first whose tempo reaches METRO_BEAT */
        int first = !m->beat;
        n = (to + bpm10 - 1u) / bpm10 - 1u;
        m->acc -= METRO_BEAT;
        m->beat = (uint8_t)(m->beat + 1u < m->beats ? m->beat + 1u : 0u);
        /* two-pole resonator, r = exp(-1 / (3 ms x 44.1 kHz)): a1 = 2 r cos w, started at sin w for a peak of 1 */
        m->a1 = first ? 1.9048976f : 1.9648274f;
        m->y1 = m->gain * (first ? 0.2811111f : 0.6f * 0.1419943f), m->y2 = 0.0f;
        m->left = METRO_LEN;
    }
    unsigned end = m->left < frames - n ? n + m->left : frames;
    if (n >= end) return;
    float a1 = m->a1, y1 = m->y1, y2 = m->y2;    /* in registers: l and r could alias them */
    m->left -= end - n;
    for (; n < end; n++) {
        float y = y1;
        l[n] += y, r[n] += y;
        y1 = a1 * y - 0.9849965f * y2, y2 = y;
    }
    m->y1 = y1, m->y2 = y2;
}
