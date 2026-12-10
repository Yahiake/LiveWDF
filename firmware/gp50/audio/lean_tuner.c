#include "lean_tuner.h"
#include <math.h>
#include <string.h>

/* RBJ lowpass sections at 1.2 kHz, 44.1 kHz, Q 0.5412 and 1.3066: b0 b1 b2 a1 a2 */
static const float lowpass[2][5] = {
    { 0.00629974382f, 0.0125994876f, 0.00629974382f, -1.70312834f, 0.728327311f },
    { 0.00684435673f, 0.0136887135f, 0.00684435673f, -1.8503638f, 0.877741223f },
};
#define LAGS_PER_32 4u                  /* lags per 32 samples: 400 lags well inside a hop (3676 samples) */

void lean_tuner_init(lean_tuner *t)
{
    memset(t, 0, sizeof *t);
}

static float parabola(const float *y, uint32_t i, float *peak)
{
    float a = y[i - 1u], b = y[i], c = y[i + 1u], d = a - 2.0f * b + c;
    float off = d < 0.0f ? 0.5f * (a - c) / d : 0.0f;
    *peak = b - 0.25f * (a - c) * off;
    return (float)i + off;
}

static float pick(lean_tuner *t)
{
    const float *r = t->nsdf;
    uint32_t keys[64], n = 0, best = 0, i = LEAN_TUNER_MIN_LAG;
    float top = 0.0f, period, peak;
    while (i <= LEAN_TUNER_MAX_LAG && r[i] > 0.0f) i++;                  /* the lobe around lag 0 */
    for (; i < LEAN_TUNER_MAX_LAG && n < 64u; i++) {
        if (r[i] <= 0.0f) continue;
        uint32_t m = i;
        while (i < LEAN_TUNER_MAX_LAG && r[i] > 0.0f) { if (r[i] > r[m]) m = i; i++; }
        if (i == LEAN_TUNER_MAX_LAG && r[i] > 0.0f && m + 1u >= LEAN_TUNER_MAX_LAG) break;   /* still rising at the last lag */
        keys[n++] = m;
        if (r[m] > top) top = r[m];
    }
    t->clarity = top;
    if (!n || top < LEAN_TUNER_CLARITY) return 0.0f;
    while (r[keys[best]] < 0.9f * top) best++;
    period = parabola(r, keys[best], &peak);
    uint32_t k = (uint32_t)((float)(LEAN_TUNER_MAX_LAG - 2u) / period);
    if (k >= 2u) {
        uint32_t c = (uint32_t)(period * (float)k + 0.5f), m = c;
        for (uint32_t j = c - 2u; j <= c + 2u; j++) if (r[j] > r[m]) m = j;
        if (r[m] > 0.5f * top && m > c - 2u && m < c + 2u) period = parabola(r, m, &peak) / (float)k;
    }
    return LEAN_TUNER_RATE / period;
}

static void settle(lean_tuner *t, float hz)
{
    float a, b, c, med;
    t->estimates++;
    if (hz <= 0.0f) { t->hz = 0.0f; t->last[0] = t->last[1] = t->last[2] = 0.0f; return; }
    t->last[2] = t->last[1]; t->last[1] = t->last[0]; t->last[0] = hz;
    a = t->last[0]; b = t->last[1] ? t->last[1] : a; c = t->last[2] ? t->last[2] : b;
    med = a > b ? (b > c ? b : (a > c ? c : a)) : (a > c ? a : (b > c ? c : b));
    if (t->hz <= 0.0f || fabsf(1200.0f * log2f(med / t->hz)) > 30.0f) t->hz = med;
    else t->hz += 0.3f * (med - t->hz);
}

LEAN_TUNER_HOT static void nsdf_lags(lean_tuner *t, uint32_t from, uint32_t to)
{
    const float *x = t->frame;
    for (uint32_t lag = from; lag < to; lag++) {
        float acf = 0.0f;
        for (uint32_t n = 0; n + lag < LEAN_TUNER_W; n++) acf += x[n] * x[n + lag];
        t->nsdf[lag] = t->energy > 0.0f ? 2.0f * acf / t->energy : 0.0f;
        t->energy -= x[lag] * x[lag] + x[LEAN_TUNER_W - 1u - lag] * x[LEAN_TUNER_W - 1u - lag];
    }
}

void lean_tuner_process(lean_tuner *t, const float *in, unsigned samples)
{
    for (unsigned n = 0; n < samples; n++) {
        float x = in[n];
        for (unsigned s = 0; s < 2u; s++) {
            const float *c = lowpass[s];
            float *z = t->lp[s], y = c[0] * x + z[0];
            z[0] = c[1] * x - c[3] * y + z[1];
            z[1] = c[2] * x - c[4] * y;
            x = y;
        }
        if (++t->phase & 3u) continue;
        t->ring[t->written % LEAN_TUNER_W] = t->ring[t->written % LEAN_TUNER_W + LEAN_TUNER_W] = x;
        t->written++;
        if (++t->since >= LEAN_TUNER_HOP && t->written >= LEAN_TUNER_W && !t->busy) {
            memcpy(t->frame, t->ring + t->written % LEAN_TUNER_W, sizeof t->frame);
            t->since = 0;
            t->busy = 1;
            t->lag = LEAN_TUNER_MIN_LAG - 1u;
            t->energy = 0.0f;
            for (uint32_t i = 0; i < LEAN_TUNER_W; i++) t->energy += 2.0f * t->frame[i] * t->frame[i];
            for (uint32_t i = 0; i < t->lag; i++)
                t->energy -= t->frame[i] * t->frame[i] + t->frame[LEAN_TUNER_W - 1u - i] * t->frame[LEAN_TUNER_W - 1u - i];
        }
    }
    if (!t->busy) return;
    uint32_t lags = LAGS_PER_32 * samples / 32u;
    uint32_t to = t->lag + lags > LEAN_TUNER_MAX_LAG + 2u ? LEAN_TUNER_MAX_LAG + 2u : t->lag + lags;
    nsdf_lags(t, t->lag, to);
    t->lag = to;
    if (to == LEAN_TUNER_MAX_LAG + 2u) { t->busy = 0; settle(t, pick(t)); }
}

int lean_tuner_note(float hz, float a4, float *cents)
{
    float m;
    int note;
    if (hz <= 0.0f) { *cents = 0.0f; return 0; }
    m = 69.0f + 12.0f * log2f(hz / a4);
    note = (int)floorf(m + 0.5f);
    *cents = 100.0f * (m - (float)note);
    return note;
}
