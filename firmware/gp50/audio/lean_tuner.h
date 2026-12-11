/* GP-50 tuner: McLeod's NSDF ("A smarter way to find pitch", McLeod & Wyvill 2005), the method of the LiveWDF
 * app's tuner, in the time domain on the DSP. Input lowpassed (4th-order Butterworth at 1.2 kHz) and decimated
 * 4:1 to 11.025 kHz; a 1024-sample window (93 ms); lags 2..400 (down to 27.6 Hz: a bass's low B).
 * The NSDF is spread over the blocks of one hop (LEAN_TUNER_HOP decimated samples, 12 estimates a second) so each
 * block costs about the same. Pitch: the first key maximum at >= 0.9 of the highest, parabolic interpolation,
 * then refined on the key maximum nearest the longest lag that is a multiple of that period, which divides the
 * interpolation error by the multiple (it matters for short periods: 16.7 lags at the high E's 12th fret). */
#ifndef LEAN_TUNER_H
#define LEAN_TUNER_H
#include <stdint.h>
#ifndef LEAN_TUNER_HOT
#define LEAN_TUNER_HOT
#endif

#define LEAN_TUNER_RATE 11025.0f
#define LEAN_TUNER_W 1024u
#define LEAN_TUNER_MIN_LAG 2u
#define LEAN_TUNER_MAX_LAG 400u
#define LEAN_TUNER_HOP 919u             /* decimated samples per estimate (~12 a second) */
#define LEAN_TUNER_CLARITY 0.8f

typedef struct {
    float ring[2u * LEAN_TUNER_W];
    float frame[LEAN_TUNER_W];
    float nsdf[LEAN_TUNER_MAX_LAG + 2u];
    float lp[2][4];
    uint32_t written, since, lag;
    uint8_t phase, busy;
    float last[3];
    float hz;                           /* the last smoothed estimate; 0 = no clear pitch */
    float clarity, energy;
    uint32_t estimates;
} lean_tuner;

void lean_tuner_init(lean_tuner *t);
void lean_tuner_process(lean_tuner *t, const float *in, unsigned samples);   /* a multiple of 32 at 44.1 kHz */
/* note: MIDI number nearest hz at reference a4 (440), cents: -50..+50 from it. 0 when there is no pitch. */
int lean_tuner_note(float hz, float a4, float *cents);
#endif
