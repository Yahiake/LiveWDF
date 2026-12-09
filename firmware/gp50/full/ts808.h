#pragma once

struct Amp { float memory, gain, resistance, low, high; };
#include "ts808_coefficients.h"

struct RootMode {
    float inverse[2][2];
    float diode_to_amp[2];
    float impedance;
};

struct Ts808 {
    float transfer[ROWS][COLS + 3];
    struct RootMode mode[4];
    float capacitor[STATES], pole[2], level;
    unsigned region;
    unsigned rail_samples, rejected;
};

static inline float ts808_clamp(float value, float low, float high)
{
    return value < low ? low : value > high ? high : value;
}

/* drive and tone are fractions of their tracks: the knob's travel through its taper */
static void ts808_set_controls(struct Ts808* s, float drive, float tone, float level)
{
    s->level = 2.0f * ts808_clamp(level, 0.0001f, 0.9999f);
    tone = ts808_clamp(tone, 0.0001f, 0.9999f);
    const float r[3] = {
        ts808_max_r[0] * ts808_clamp(drive, 0.0001f, 1.0f),
        ts808_max_r[1] * (1.0f - tone),
        ts808_max_r[2] * tone,
    };
    for (int row = 0; row < ROWS; ++row)
        for (int c = 0; c < COLS + 3; ++c)
            s->transfer[row][c] = ts808_baseline[row][c];

    // Each adjusted branch stamps a rank-one conductance update. Snapshot its row
    // so all corrections use the same coefficients.
    for (int adjust = 0; adjust < 3; ++adjust) {
        const int control = ROWS - 3 + adjust;
        float port[COLS + 3];
        for (int col = 0; col < COLS + 3; ++col)
            port[col] = s->transfer[control][col];
        const float delta = 1.0f / r[adjust] - 1.0f / ts808_max_r[adjust];
        const float scale = delta / (1.0f + delta * port[COLS + adjust]);
        for (int row = 0; row < ROWS; ++row) {
            const float response = s->transfer[row][COLS + adjust] * scale;
            for (int col = 0; col < COLS + 3; ++col)
                s->transfer[row][col] -= response * port[col];
        }
    }

    // The two amplifier output currents form a linear system for any choice
    // of free or clamped poles. Eliminate them from the diode's loaded equation.
    for (unsigned clamped = 0; clamped < 4; ++clamped) {
        struct RootMode* mode = &s->mode[clamped];
        float a[2][3];
        for (unsigned i = 0; i < 2; ++i) {
            const float gain = (clamped & (1u << i)) ? 0.0f : ts808_amps[i].gain;
            for (unsigned j = 0; j < 3; ++j)
                a[i][j] = gain * s->transfer[2*i + 1][CURRENTS + j]
                          - s->transfer[2*i][CURRENTS + j];
            a[i][i] += ts808_amps[i].resistance;
        }
        const float reciprocal = 1.0f / (a[0][0]*a[1][1] - a[0][1]*a[1][0]);
        mode->inverse[0][0] = a[1][1] * reciprocal;
        mode->inverse[0][1] = -a[0][1] * reciprocal;
        mode->inverse[1][0] = -a[1][0] * reciprocal;
        mode->inverse[1][1] = a[0][0] * reciprocal;
        for (unsigned i = 0; i < 2; ++i)
            mode->diode_to_amp[i] = -(mode->inverse[i][0]*a[0][2] + mode->inverse[i][1]*a[1][2]);
        mode->impedance = -(s->transfer[4][CURRENTS + 2]
            + s->transfer[4][CURRENTS] * mode->diode_to_amp[0]
            + s->transfer[4][CURRENTS + 1] * mode->diode_to_amp[1]);
    }
}

static void ts808_reset(struct Ts808* s)
{
    for (int i = 0; i < STATES; ++i)
        s->capacitor[i] = 0.0f;
    s->pole[0] = ts808_initial_pole[0];
    s->pole[1] = ts808_initial_pole[1];
    s->region = s->rail_samples = s->rejected = 0;
    ts808_set_controls(s, 0.5f, 0.5f, 0.5f);
}

static inline float ts808_open(const struct Ts808* s, int row, float input)
{
    const float* r = s->transfer[row];
    float value = r[0] + r[STATES + 1] * input;
    for (int i = 0; i < STATES; ++i)
        value += r[i + 1] * s->capacitor[i];
    return value;
}

static inline float ts808_diode(float open, float impedance)
{
    const float voltage_step = 1.0f / DIODE_TICKS;
    const float abs_open = open < 0.0f ? -open : open;
    unsigned lower = 0;
    for (unsigned step = DIODE_TICKS; step; step >>= 1) {
        const unsigned i = lower + step;
        if ((float)i * voltage_step + impedance * ts808_diode_lut[i] < abs_open)
            lower = i;
    }
    const float i0 = ts808_diode_lut[lower];
    const float di = ts808_diode_lut[lower + 1] - i0;
    const float drop = abs_open - (float)lower * voltage_step - impedance * i0;
    const float value = i0 + di * (drop / (voltage_step + impedance * di));
    return open < 0.0f ? -value : value;
}

static inline float ts808_loaded(const struct Ts808* s, int row, float open, const float i[3])
{
    const float* c = s->transfer[row] + CURRENTS;
    return open + c[0]*i[0] + c[1]*i[1] + c[2]*i[2];
}

static unsigned ts808_solve(const struct Ts808* s, unsigned region, const float q[5],
                           float current[3], float pole[2])
{
    const unsigned status[2] = {region % 3u, region / 3u};
    const unsigned clamped = (status[0] != 0u) + 2u * (status[1] != 0u);
    const struct RootMode* m = &s->mode[clamped];
    float rhs[2];
    for (unsigned i = 0; i < 2u; ++i) {
        const struct Amp* amp = &ts808_amps[i];
        const float p = status[i] == 0u ? amp->memory * s->pole[i] + amp->gain * q[2*i + 1]
                      : status[i] == 1u ? amp->low : amp->high;
        rhs[i] = q[2*i] - p;
    }
    for (unsigned i = 0; i < 2u; ++i)
        current[i] = m->inverse[i][0]*rhs[0] + m->inverse[i][1]*rhs[1];
    const float target = q[4] + s->transfer[4][CURRENTS]*current[0] + s->transfer[4][CURRENTS + 1]*current[1];
    current[2] = ts808_diode(target, m->impedance);
    for (unsigned i = 0; i < 2u; ++i)
        current[i] += m->diode_to_amp[i]*current[2];

    unsigned active[2];
    for (unsigned i = 0; i < 2u; ++i) {
        const struct Amp* amp = &ts808_amps[i];
        pole[i] = ts808_loaded(s, 2*i, q[2*i], current) - amp->resistance * current[i];
        const float free_pole = status[i] == 0u ? pole[i] :
            amp->memory * s->pole[i] + amp->gain * ts808_loaded(s, 2*i + 1, q[2*i + 1], current);
        active[i] = free_pole < amp->low ? 1u : free_pole > amp->high ? 2u : 0u;
    }
    return active[0] + 3u*active[1];
}

static float ts808_step(struct Ts808* s, float input)
{
    float q[5], current[3], pole[2];
    for (int r = 0; r < 5; ++r)
        q[r] = ts808_open(s, r, input);
    unsigned region = s->region;
    unsigned next = ts808_solve(s, region, q, current, pole);
    if (next != region) {
        region = next;
        next = ts808_solve(s, region, q, current, pole);
        if (next != region) {
            for (region = 0; region < 9u; ++region)
                if (ts808_solve(s, region, q, current, pole) == region)
                    break;
            if (region == 9u) {
                ++s->rejected;
                return 0.0f;
            }
        }
    }
    const float result = ts808_loaded(s, 5, ts808_open(s, 5, input), current);
    float capacitor[STATES];
    for (int r = 0; r < STATES; ++r)
        capacitor[r] = ts808_loaded(s, 6 + r, ts808_open(s, 6 + r, input), current);
    for (int i = 0; i < STATES; ++i)
        s->capacitor[i] = capacitor[i];
    s->pole[0] = ts808_clamp(pole[0], ts808_amps[0].low, ts808_amps[0].high);
    s->pole[1] = ts808_clamp(pole[1], ts808_amps[1].low, ts808_amps[1].high);
    s->region = region;
    s->rail_samples += region != 0u;
    return s->level * result;
}
