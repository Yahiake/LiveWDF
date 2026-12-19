/* The device Lite player (device_lite_player.h at deviceLiteLimits, float) in C99 for the GP-50's control CPU,
 * whose gcc 4.9 has no C++20. Same blob, same arithmetic in the same order: on the host it matches lite_host sample for
 * sample. Structs mirror the C++ image field by field; lite_player_size checks them against the blob's layout hash. */
#include "lite_player.h"
#include "lite_fir_ring.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

enum { KERNEL = 32, KNOBS = 12, CONTROLS = 6, KFIR_KNOBS = 3, CHUNK = 64 };

typedef struct { int32_t offset; uint32_t count; } span;
typedef float kernel_taps[KERNEL];
typedef float table_point[5];
#define AT(table, type) ((type*)((unsigned char*)&(table) + (table).offset))

typedef struct { float a1, a2, a3, m0, m1, m2, ic1, ic2; } biquad;

typedef struct {
    int32_t type; /* peak, low cut, low shelf, table, high shelf */
    float hz, db, q, lowest, highest;
    span knobDb, knobOctaves;
    bool moves;
} band;

/* device_lite_player.h's Cell */
typedef struct {
    float row[6]; /* attack, release, threshold, ratio, knee, drive */
    float change, expand, level, gain, saturation;
} cell_state;

/* device_lite_player.h's Tap */
typedef struct {
    float row[6];
    float start, phase, delay, sum;
    uint32_t decimation, write, edges;
    float squeeze, swell, swell_gain;
} tap_state;

/* device_lite_player.h's Sweep */
typedef struct {
    float row[6];
    float start, phase, control;
} sweep_state;

enum { PART_NONE, PART_CELL, PART_TAP, PART_SWEEP };

typedef struct {
    int branches, kernelSize, biquadCount;
    bool fir, clip, biquad, rail;
    float branchGain[1], branchBias[1];
    span taps, history, biquads, controlMix;
    union {
        float folded[CONTROLS][4];
        cell_state cell;
        tap_state tap;
        sweep_state sweep;
    };
    float postClipLowLeak, inputGain, overshootBeta;
    float outputGain, clipShape, clipGateThreshold;
    float clipGateSharpness, textureAmount, railLow, railHigh;
    float previous, lowState, clipBias;
    bool sag, biasEnv, memory, edge;
    float sagAmount, sagDecay, sagState, hysteresis, edgeAmount, edgeGain;
    int rows, columns;
    bool knobbed, reactive, bassTap;
    uint8_t part;
    float rate;
    span bands, knobLevelDb;
    float knobLevel;
    int kfirKnobCount;
    int kfirKnobs[KFIR_KNOBS];
    span kfirTaps;
    int clipKnob;
    int clipPoints[3];
    span clipCurves;
    float clipDrive, clipShift, clipLevel;
} layer;

typedef struct {
    float lowInputGain, lowAlpha, maxAlpha, fastAlpha, slowAlpha, lowState, fastState, slowState;
    span knobs;
} control;

struct lite_player {
    span layers;
    control control;
    biquad bandLimit;
    float knobDefaults[KNOBS], knobPositions[KNOBS];
    span knobCurves;
    int knobCurveSizes[KNOBS];
    span knobLevelCurves;
    int knobLevelSizes[KNOBS];
    span knobPotCurves;
    int knobPotSizes[KNOBS];
    int layerCount, knobCount;
    bool knobPairs, knobWarp;
    bool zeroKnobs[KNOBS];
    float zeroFade;
    float gainScale, fitFullScaleVolts;
    int skipKnob, skipSize, skipPoints;
    float skipGain;
    float skipTaps[KERNEL];
    float skipHistory[KERNEL - 1];
    bool bandLimited;
    float skipCurve[33];
    float levelCurve[33];
    int levelPoints;
    float levelLowDb, levelSpanDb, levelPower, levelGain;
    bool loaded, knobsMoved, envelopeInactive;
    uint32_t arenaBytes, arenaCapacity;
};

static float clampf(float v, float lo, float hi) { return v < lo ? lo : hi < v ? hi : v; }
static float maxf(float a, float b) { return a < b ? b : a; }
static float minf(float a, float b) { return b < a ? b : a; }
static float smooth_abs(float v) { return sqrtf(v * v + 1.e-6f); }
static float one_pole(float input, float alpha, float* state) { return *state = alpha * *state + (1.f - alpha) * input; }

static float log2_approx(float x)
{
    int32_t bits;
    float m;
    memcpy(&bits, &x, sizeof bits);
    const int32_t mantissa = (bits & 0x7FFFFF) | 0x3F800000;
    memcpy(&m, &mantissa, sizeof m);
    m -= 1.f;
    return (float)((bits >> 23) - 127) + m * (1.4425449f + m * (-.7181452f + m * (.4575485f + m * (-.2779042f + m * (.1217970f + m * -.0258411f)))));
}

static float exp2_approx(float t)
{
    const float nearest = (t + 12582912.f) - 12582912.f;
    const int whole = (int)nearest;
    const float f = t - nearest;
    const float power = 1.00000012f + f * (.693146944f + f * (.240221217f + f * (.0555074252f + f * (.00967546925f + f * .00132669800f))));
    const uint32_t bits = (uint32_t)(whole + 127) << 23;
    float scale;
    memcpy(&scale, &bits, sizeof scale);
    return power * scale;
}

static float sigmoid_pade(float value)
{
    const float z = clampf(value * .5f, -4.97f, 4.97f), z2 = z * z;
    const float t = z * (135135.f + z2 * (17325.f + z2 * (378.f + z2))) / (135135.f + z2 * (62370.f + z2 * (3150.f + z2 * 28.f)));
    return .5f + .5f * t;
}

static float sigmoid(float value)
{
    if (value >= 0.f)
        return 1.f / (1.f + expf(-value));
    const float term = expf(value);
    return term / (1.f + term);
}

static float interpolate(const float* curve, int size, float scaled)
{
    const int point = (int)clampf(scaled, 0.f, (float)(size - 2));
    const float frac = scaled - (float)point;
    return curve[point] + (curve[point + 1] - curve[point]) * frac;
}

static float curve_at(const float* curve, int size, float position)
{
    return interpolate(curve, size, clampf(position, 0.f, 1.f) * (float)(size - 1));
}

static void svf_set(biquad* s, float g, float k, float m0, float m1, float m2)
{
    s->a1 = 1.f / (1.f + g * (g + k)), s->a2 = g * s->a1, s->a3 = g * s->a2;
    s->m0 = m0, s->m1 = m1, s->m2 = m2;
}

#define SVF(s, input, out) do { \
        const float v3 = (input) - s##2, v1 = s##g1 * s##1 + s##g2 * v3, v2 = s##2 + s##g2 * s##1 + s##g3 * v3; \
        s##1 = 2.f * v1 - s##1; \
        s##2 = 2.f * v2 - s##2; \
        out = s##n0 * (input) + s##n1 * v1 + s##n2 * v2; \
    } while (0)

/* Sections in pairs, so a sample is loaded and stored once per two; `gain` scales the last section's output. */
static void svf_process(biquad* sections, int count, float* restrict samples, int frames, float gain)
{
    int at = 0;
    for (; at + 1 < count; at += 2) {
        biquad *first = sections + at, *second = sections + at + 1;
        const float last = at + 2 == count ? gain : 1.f;
        const float pg1 = first->a1, pg2 = first->a2, pg3 = first->a3, pn0 = first->m0, pn1 = first->m1, pn2 = first->m2;
        const float qg1 = second->a1, qg2 = second->a2, qg3 = second->a3, qn0 = second->m0 * last, qn1 = second->m1 * last, qn2 = second->m2 * last;
        float p1 = first->ic1, p2 = first->ic2, q1 = second->ic1, q2 = second->ic2;
        for (int frame = 0; frame < frames; ++frame) {
            float mid, out;
            SVF(p, samples[frame], mid);
            SVF(q, mid, out);
            samples[frame] = out;
        }
        first->ic1 = p1, first->ic2 = p2, second->ic1 = q1, second->ic2 = q2;
    }
    if (at < count) {
        biquad* s = sections + at;
        const float pg1 = s->a1, pg2 = s->a2, pg3 = s->a3, pn0 = s->m0 * gain, pn1 = s->m1 * gain, pn2 = s->m2 * gain;
        float p1 = s->ic1, p2 = s->ic2;
        for (int frame = 0; frame < frames; ++frame) {
            float out;
            SVF(p, samples[frame], out);
            samples[frame] = out;
        }
        s->ic1 = p1, s->ic2 = p2;
    }
}

/* A table clip plays no FIR, so taps holds its segments as lines (intercept, slope) over the index at its zero and level,
 * the last one repeated up to TABLE_LINES so one saturate clamps the index. */
#define TABLE_BITS 4
#define TABLE_LINES (1 << TABLE_BITS)
static void layer_fold_table(layer* l)
{
    const span* table = AT(l->controlMix, span);
    const float* knots = AT(*table, float);
    const int n = (int)table->count;
    const float range = l->clipShape, scale = (float)(n - 1) / (2.f * range), level = l->outputGain * l->clipLevel;
    const float zero = interpolate(knots, n, (l->clipBias + l->clipShift + range) * scale);
    float* line = AT(l->taps, float);
    for (int i = 0; i < TABLE_LINES; ++i) {
        const int k = i < n - 2 ? i : n - 2;
        line[2 * i + 1] = (knots[k + 1] - knots[k]) * level, line[2 * i] = (knots[k] - zero) * level - (float)k * line[2 * i + 1];
    }
}

static void layer_follow(layer* l, const float* knobs, const float* positions)
{
    for (int index = 0; index < l->biquadCount; ++index) {
        const band* b = AT(l->bands, band) + index;
        if (b->type != 3)
            continue;
        const table_point* table = AT(b->knobOctaves, table_point);
        const uint32_t points = b->knobOctaves.count / 5;
        const float at = clampf(positions[(int)b->q], 0.f, 1.f) * (float)(points - 1);
        uint32_t low = (uint32_t)at;
        if (low > points - 2)
            low = points - 2;
        float v[5];
        for (int i = 0; i < 5; ++i)
            v[i] = table[low][i] + (table[low + 1][i] - table[low][i]) * (at - (float)low);
        svf_set(AT(l->biquads, biquad) + index, v[0], v[1], v[3], v[3] * (v[2] - v[1]), v[4]);
    }
    if (l->kfirKnobCount > 0) {
        float* mixed = AT(l->taps, float);
        memset(mixed, 0, KERNEL * sizeof *mixed);
        kernel_taps* sets = AT(l->kfirTaps, kernel_taps);
        for (int corner = 0; corner < 1 << l->kfirKnobCount; ++corner) {
            float weight = 1.f;
            for (int k = 0; k < l->kfirKnobCount; ++k) {
                const float position = positions[l->kfirKnobs[k]];
                weight *= (corner >> k & 1) != 0 ? position : 1.f - position;
            }
            for (int tap = 0; tap < l->kernelSize; ++tap)
                mixed[tap] += weight * sets[corner][tap];
        }
    }
    if (l->clipKnob >= 0) {
        span* curves = AT(l->clipCurves, span);
        const float position = positions[l->clipKnob];
        l->clipDrive = expf(curve_at(AT(curves[0], float), l->clipPoints[0], position));
        l->clipShift = curve_at(AT(curves[1], float), l->clipPoints[1], position);
        l->clipLevel = expf(curve_at(AT(curves[2], float), l->clipPoints[2], position));
        if (l->rows == 0)
            layer_fold_table(l);
    }
    const float* levelDbs = AT(l->knobLevelDb, float);
    float levelDb = 0.f;
    for (uint32_t k = 0; k < l->knobLevelDb.count; ++k)
        levelDb += levelDbs[k] * knobs[k];
    l->knobLevel = exp2_approx(levelDb * (3.32192809f / 20.f));
    band* bands = AT(l->bands, band);
    biquad* sections = AT(l->biquads, biquad);
    for (int index = 0; index < l->biquadCount; ++index) {
        const band* b = bands + index;
        if (!b->moves)
            continue;
        const float *knobDb = AT(b->knobDb, float), *knobOctaves = AT(b->knobOctaves, float);
        float db = b->db, octaves = 0.f;
        for (uint32_t k = 0; k < b->knobDb.count; ++k) {
            db += knobDb[k] * knobs[k];
            octaves += knobOctaves[k] * knobs[k];
        }
        const float hz = minf(clampf(b->hz * exp2_approx(octaves), b->lowest, b->highest), .45f * l->rate);
        const float a = exp2_approx(clampf(db, -30.f, 30.f) * (3.32192809f / 40.f)), k = 1.f / maxf(b->q, 1e-3f);
        const float g = tanf(3.14159265f * hz / l->rate);
        if (b->type == 1)
            svf_set(sections + index, g, k, 1.f, -k, -1.f);
        else if (b->type == 2)
            svf_set(sections + index, g / sqrtf(a), k, 1.f, k * (a - 1.f), a * a - 1.f);
        else if (b->type == 4)
            svf_set(sections + index, g * sqrtf(a), k, a * a, k * (1.f - a) * a, 1.f - a * a);
        else
            svf_set(sections + index, g, k / a, 1.f, k / a * (a * a - 1.f), 0.f);
    }
}

static void layer_fold_knobs(layer* l, const float* knobs)
{
    const span* mix = AT(l->controlMix, span);
    for (int output = 0; l->clip && output < l->rows; ++output) {
        const float* row = AT(mix[output], float);
        float sum = 0.f;
        for (int source = 3; source < l->columns; ++source)
            sum += row[source] * knobs[source - 3];
        l->folded[output][0] = row[0], l->folded[output][1] = row[1], l->folded[output][2] = row[2], l->folded[output][3] = sum;
    }
    for (int index = 0; l->part != PART_NONE && index < 6; ++index) {
        const float* row = AT(mix[index], float);
        float sum = row[0];
        for (int source = 3; source < l->columns; ++source)
            sum += row[source] * knobs[source - 3];
        l->tap.row[index] = sum; /* every part starts with its six rows */
    }
}

static void layer_reset(layer* l)
{
    memset(AT(l->history, float), 0, l->history.count * sizeof(float));
    biquad* sections = AT(l->biquads, biquad);
    for (uint32_t s = 0; s < l->biquads.count; ++s)
        sections[s].ic1 = sections[s].ic2 = 0.f;
    l->previous = l->lowState = l->sagState = 0.f;
    if (l->part == PART_CELL)
        l->cell.level = 0.f, l->cell.gain = 1.f, l->cell.saturation = l->cell.row[5];
    if (l->part == PART_SWEEP) {
        l->sweep.phase = l->sweep.start, l->sweep.control = -1.f;
        memset(AT(l->kfirTaps, kernel_taps)[5] + 16, 0, 8 * sizeof(float));
        AT(l->kfirTaps, kernel_taps)[5][27] = 0.f;
    }
    if (l->part == PART_TAP)
        l->tap.phase = l->tap.start, l->tap.delay = l->tap.sum = l->tap.squeeze = l->tap.swell = l->tap.swell_gain = 0.f, l->tap.write = l->tap.edges = 0;
}

/* device_lite_player.h's tapRead and tapWrite */
static void layer_tap_read(layer* l, float* restrict samples, float* restrict dry, int frames)
{
    tap_state* t = &l->tap;
    const float* shape = AT(l->kfirTaps, kernel_taps)[0];
    const int16_t* line = AT(l->history, int16_t);
    const uint32_t size = 2u * l->history.count - 1u, end = size << 15;
    const float at = t->phase * 32.f, f = at - (float)(int)at;
    const int i = (int)at, j = (i + 1) & 31;
    const float to = t->row[1] + t->row[2] * (shape[i] + (shape[j] - shape[i]) * f), from = t->delay > 0.f ? t->delay : to;
    t->phase += (float)frames * exp2_approx(t->row[0]);
    t->phase -= (float)(int)t->phase;
    t->delay = to;
    const float decimation = (float)t->decimation, advance = 1.f / decimation, glide = (to - from) / (float)frames;
    const float read = (float)(t->write + size) + ((float)t->edges - .5f * (decimation - 1.f) - from - glide) * advance;
    uint32_t position = (uint32_t)((read < (float)size ? read : read - (float)size) * 32768.f);
    const uint32_t step = (uint32_t)((1.f - glide) * advance * 32768.f);
    for (int frame = 0; frame < frames; ++frame) {
        const int16_t* pair = line + (position >> 15);
        const int32_t a = pair[0];
        dry[frame] = samples[frame];
        samples[frame] = (float)(a * 32768 + (pair[1] - a) * (int32_t)(position & 32767));
        position += step;
        position = position >= end ? position - end : position;
    }
    if (l->kfirTaps.count > 1) {
        const float *c = AT(l->kfirTaps, kernel_taps)[1] + 5, k = c[0], e0 = c[1], gamma = c[2], mix = c[3], detect = c[4];
        float swell = t->swell, gain = t->swell_gain;
        for (int frame = 0; frame < frames; ++frame) {
            swell += mix * (detect * fabsf(samples[frame]) - swell);
            if (!(frame & 3))
                gain = k * exp2_approx(gamma * log2_approx(swell + e0));
            samples[frame] *= gain;
        }
        t->swell = swell, t->swell_gain = gain;
    }
}

static void layer_tap_write(layer* l, float* restrict samples, const float* restrict dry, int frames)
{
    tap_state t = l->tap;
    int16_t* line = AT(l->history, int16_t);
    const uint32_t size = 2u * l->history.count - 1u;
    const float put = 16384.f / (float)t.decimation, *c = l->kfirTaps.count > 1 ? AT(l->kfirTaps, kernel_taps)[1] : 0;
    for (int frame = 0; frame < frames; ++frame) {
        const float x = dry[frame], w = samples[frame];
        samples[frame] = t.row[4] * x + t.row[5] * w;
        t.sum += x + t.row[3] * w;
        if (++t.edges < t.decimation)
            continue;
        float u = t.sum * put;
        if (c) {
            u *= c[0] * exp2_approx(c[2] * log2_approx(t.squeeze + c[1]));
            t.squeeze += c[3] * (c[4] * fabsf(u) - t.squeeze);
        }
        const int v = (int)u;
        line[t.write] = (int16_t)(v < -32768 ? -32768 : v > 32767 ? 32767 : v);
        t.write = t.write + 1 == size ? 0 : t.write + 1;
        t.sum = 0.f, t.edges = 0;
    }
    line[size] = line[0];
    l->tap.sum = t.sum, l->tap.squeeze = t.squeeze, l->tap.write = t.write, l->tap.edges = t.edges;
}

/* device_lite_player.h's playSweep, the signal terms kept from a group's last sample only (the Andes' cost) */
static float sweep_pass(float v, const float* d, const float* fb, const float* a, float* state, float* m)
{
    for (int stage = 0; stage < 4; ++stage) {
        const float y = d[stage] * v + state[stage];
        state[stage] = fb[stage] * v - a[stage] * state[stage];
        if (m)
            m[stage] = .5f * (v + y);
        v = y;
    }
    return v;
}

/* the loop back from the stages' end (its gain g, solved without delay) and the high-pass h ahead of them */
static float sweep_high(float v, float g, float loop, float gain, const float* d, const float* state, const float* h, float* high)
{
    if (g != 0.f) {
        float held = *high;
        for (int stage = 0; stage < 4; ++stage)
            held = d[stage] * held + state[stage];
        v += loop * (gain * v + held);
    }
    const float in = h[0] * v + *high;
    *high = h[1] * v - h[2] * *high;
    return in;
}

static void layer_sweep(layer* l, float* restrict samples, int frames)
{
    sweep_state* w = &l->sweep;
    kernel_taps* tables = AT(l->kfirTaps, kernel_taps);
    float* k = tables[5];
    const float at = w->phase * 32.f, f = at - (float)(int)at;
    const int i = (int)at, j = (i + 1) & 31;
    const float cycles = exp2_approx(w->row[0]), swing = w->row[2] + w->row[3] * cycles;
    const float low = tables[0][i] + w->row[5] * tables[6][i], high = tables[0][j] + w->row[5] * tables[6][j];
    const float to = w->row[1] + swing * (low + (high - low) * f), from = w->control >= 0.f ? w->control : to;
    w->phase += (float)frames * cycles;
    w->phase -= (float)(int)w->phase;
    w->control = to;
    const float glide = (to - from) / (float)frames, dry = w->row[4], g = l->clipDrive - 1.f;
    float d[4], fb[4], a[4], state[4], high_pass = k[27];
    memcpy(state, k + 16, sizeof state);
    for (int start = 0; start < frames; start += 8) {
        const float control = from + glide * (float)(start + 1);
        for (int stage = 0; stage < 4; ++stage) {
            const float m = k[20 + stage], q = clampf(control + m * (k[8 + stage] + k[12 + stage] * m), 0.f, 31.f);
            const int low = (int)q < 30 ? (int)q : 30;
            const float* table = tables[1 + stage];
            const float t = table[low] + (table[low + 1] - table[low]) * (q - (float)low);
            d[stage] = k[stage] + k[4 + stage] * t, fb[stage] = k[4 + stage] * (1.f - t * t), a[stage] = t;
        }
        const float gain = k[24] * d[0] * d[1] * d[2] * d[3], loop = g / (1.f - g * gain);
        const int end = start + 8 < frames ? start + 8 : frames;
        for (int frame = start; frame < end - 1; ++frame) {
            const float in = sweep_high(samples[frame], g, loop, gain, d, state, k + 24, &high_pass);
            samples[frame] = dry * in + sweep_pass(in, d, fb, a, state, 0);
        }
        const float in = sweep_high(samples[end - 1], g, loop, gain, d, state, k + 24, &high_pass);
        samples[end - 1] = dry * in + sweep_pass(in, d, fb, a, state, k + 20);
    }
    memcpy(k + 16, state, sizeof state);
    k[27] = high_pass;
}

/* knob_clip moves the cell's level sense (clipDrive) and its output (clipLevel). */
static void layer_cell(layer* l, float* restrict samples, int frames)
{
    cell_state c = l->cell;
    const float* r = c.row;
    const float eighth = -8.f / l->rate, attack = 1.f - exp2_approx(r[0] * eighth), release = 1.f - exp2_approx(r[1] * eighth);
    for (int at = 0; at < frames; at += 8) {
        const float level = c.level * l->clipDrive, below = r[2] / maxf(level, 1e-9f), below2 = below * below;
        const float over = maxf(c.expand > 0.f ? below2 * below2 - 1.f : level - r[2], 0.f);
        const float target = 1.f / (1.f + r[3] * over * (1.f + r[4] * over));
        const float saturation = r[5] * (1.f + c.change * (1.f - target));
        const float step = (target - c.gain) * .125f, grow = (saturation - c.saturation) * .125f;
        float gain = c.gain, drive = c.saturation, sum = 0.f;
        const int end = at + 8 < frames ? at + 8 : frames;
        for (int frame = at; c.expand > 0.f && frame < end; ++frame) {
            sum += fabsf(samples[frame]);
            samples[frame] *= gain * l->clipLevel;
            gain += step;
        }
        for (int frame = at; c.expand == 0.f && frame < end; ++frame) {
            const float x = samples[frame], t = drive * x, u = gain * x / sqrtf(1.f + t * t);
            samples[frame] = u * l->clipLevel;
            sum += fabsf(u);
            gain += step, drive += grow;
        }
        const float diff = sum * .125f - c.level;
        c.level += (diff > 0.f ? attack : release) * diff;
        c.gain = target, c.saturation = saturation;
    }
    l->cell.level = c.level, l->cell.gain = c.gain, l->cell.saturation = c.saturation;
}

static void layer_fir(layer* l, float* restrict samples, int frames)
{
    const int kept = l->kernelSize - 1;
    float* history = AT(l->history, float);
    float gains[1];
    const bool fold = !l->clip && !l->rail;
    for (int branch = 0; branch < 1; ++branch)
        gains[branch] = fold ? l->branchGain[branch] * (l->outputGain * l->knobLevel) : l->branchGain[branch];
    kernel_taps* taps = AT(l->taps, kernel_taps);
    if (l->branches == 1 && lite_fir_ring(l->kernelSize, l->branchBias[0], taps[0], history, samples, frames, gains[0]))
        return;
    float line[KERNEL + CHUNK];
    line[0] = 0.f;
    memcpy(line + 1, history, (size_t)kept * sizeof *line);
    memcpy(line + 1 + kept, samples, (size_t)frames * sizeof *line);
    int frame = 0;
    /* Four outputs per pass over the taps, each summed in tap order as one output at a time would be. */
    for (; frame + 4 <= frames; frame += 4) {
        const float* newest = line + 1 + kept + frame;
        float f0 = 0.f, f1 = 0.f, f2 = 0.f, f3 = 0.f;
        for (int branch = 0; branch < l->branches; ++branch) {
            const float* kernel = taps[branch];
            const float bias = l->branchBias[branch], gain = gains[branch];
            float s0 = bias, s1 = bias, s2 = bias, s3 = bias;
            float x0 = newest[0], x1 = newest[1], x2 = newest[2], x3 = newest[3];
            int tap = 0;
            for (; tap + 4 <= l->kernelSize; tap += 4) {
                const float* c = kernel + tap;
                s0 += c[0] * x0, s1 += c[0] * x1, s2 += c[0] * x2, s3 += c[0] * x3, x3 = newest[-tap - 1];
                s0 += c[1] * x3, s1 += c[1] * x0, s2 += c[1] * x1, s3 += c[1] * x2, x2 = newest[-tap - 2];
                s0 += c[2] * x2, s1 += c[2] * x3, s2 += c[2] * x0, s3 += c[2] * x1, x1 = newest[-tap - 3];
                s0 += c[3] * x1, s1 += c[3] * x2, s2 += c[3] * x3, s3 += c[3] * x0, x0 = newest[-tap - 4];
            }
            for (; tap < l->kernelSize; ++tap) {
                const float c = kernel[tap];
                s0 += c * x0, s1 += c * x1, s2 += c * x2, s3 += c * x3;
                x3 = x2, x2 = x1, x1 = x0, x0 = newest[-tap - 1];
            }
            f0 += s0 * gain, f1 += s1 * gain, f2 += s2 * gain, f3 += s3 * gain;
        }
        samples[frame] = f0, samples[frame + 1] = f1, samples[frame + 2] = f2, samples[frame + 3] = f3;
    }
    for (; frame < frames; ++frame) {
        const float* newest = line + 1 + kept + frame;
        float out = 0.f;
        for (int branch = 0; branch < l->branches; ++branch) {
            float sum = l->branchBias[branch];
            for (int tap = 0; tap < l->kernelSize; ++tap)
                sum += taps[branch][tap] * newest[-tap];
            out += sum * gains[branch];
        }
        samples[frame] = out;
    }
    memcpy(history, line + 1 + frames, (size_t)kept * sizeof *line);
}

static void layer_process(layer* l, float* restrict samples, int frames, const float (*signals)[CHUNK], float lowInputGain,
                          float lowAlpha, float maxAlpha)
{
    float dry[CHUNK];
    if (l->part == PART_TAP)
        layer_tap_read(l, samples, dry, frames);
    if (l->fir)
        layer_fir(l, samples, frames);
    const bool foldTail = !l->clip && !l->rail;
    if (l->biquad)
        svf_process(AT(l->biquads, biquad), l->biquadCount, samples, frames, foldTail ? l->outputGain * l->knobLevel : 1.f);
    if (l->part == PART_CELL) {
        layer_cell(l, samples, frames);
        return;
    }
    if (l->part == PART_TAP) {
        layer_tap_write(l, samples, dry, frames);
        return;
    }
    if (l->part == PART_SWEEP) {
        layer_sweep(l, samples, frames);
        return;
    }
    if (l->rail) {
        for (int frame = 0; frame < frames; ++frame)
            samples[frame] = clampf(samples[frame] * l->outputGain, l->railLow, l->railHigh);
        return;
    }
    if (!l->clip)
        return;

    if (l->rows == 0) {
        const int n = (int)AT(l->controlMix, span)->count;
        const float range = l->clipShape, scale = (float)(n - 1) / (2.f * range);
        const float drive = l->inputGain * l->clipDrive, bias = l->clipBias + l->clipShift;
        const float* line = AT(l->taps, float);
        const float a = drive * scale, b = (bias + range) * scale;
        for (int i = 0; i < frames; ++i) {
            const float q = samples[i] * a + b;
#ifdef __nds32__
            const int at = __builtin_nds32_pe_clip((int)q, TABLE_BITS);
#else
            const int at = (int)q < 0 ? 0 : (int)q > TABLE_LINES - 1 ? TABLE_LINES - 1 : (int)q;
#endif
            samples[i] = line[2 * at] + q * line[2 * at + 1];
        }
        return;
    }

    const float shape = clampf(l->clipShape, .25f, 8.f), gateThreshold = clampf(l->clipGateThreshold, .1f, 1.5f);
    const float sharpness = clampf(l->clipGateSharpness, 1.f, 12.f), texture = clampf(l->textureAmount, 0.f, 2.f);
    const float rest = l->clipBias + l->clipShift, restAbs = smooth_abs(rest), leak = clampf(l->postClipLowLeak, 0.f, 1.f);
    const float drive = l->inputGain * l->clipDrive, level = l->outputGain * l->clipLevel;
    const float lowA = clampf(lowAlpha, 0.f, maxAlpha), sagA = clampf(l->sagDecay, 0.f, maxAlpha);
    float last = l->previous, low = l->lowState, sagged = l->sagState;
    const float (*mix)[4] = (const float (*)[4])l->folded;
    const bool gated = texture > 1e-3f || l->memory || l->edge;
    /* Envelopes moving only the drive row leave every other control a per-block constant. */
    bool still = !gated && !l->sag;
    for (int output = 1; still && output < CONTROLS; ++output)
        still = mix[output][0] == 0.f && mix[output][1] == 0.f && mix[output][2] == 0.f;
    if (still) {
        const float spike = l->overshootBeta * maxf(0.f, 1.f + mix[3][3]), bias = rest + (l->biasEnv ? mix[4][3] : 0.f);
        const float hard = shape * maxf(.25f, 1.f + mix[2][3]), b = 1.f + hard * restAbs, restTerm = rest / b;
        const float m0 = mix[0][0], m1 = mix[0][1], m2 = mix[0][2], m3 = mix[0][3];
        const bool driveMoves = m0 != 0.f || m1 != 0.f || m2 != 0.f;
        for (int frame = 0; frame < frames; ++frame) {
            float c = m3;
            if (driveMoves)
                c = c + m0 * signals[0][frame] + m1 * signals[1][frame] + m2 * signals[2][frame];
            const float driven = samples[frame] * drive * maxf(.25f, 1.f + c);
            const float spiked = driven + spike * (driven - last);
            last = driven;
            const float biased = spiked + bias;
            const float clipped = biased / (1.f + hard * smooth_abs(biased)) - restTerm;
            samples[frame] = (clipped + leak * one_pole((spiked - clipped) * lowInputGain, lowA, &low)) * level;
        }
        l->previous = last, l->lowState = low;
        return;
    }
    float rows[CONTROLS][4];
    memcpy(rows, mix, sizeof rows);
    const float overshoot = l->overshootBeta, sagAmount = l->sagAmount, hysteresis = l->hysteresis;
    const float edgeAmount = l->edgeAmount, edgeGain = l->edgeGain;
    const bool biasEnv = l->biasEnv, sag = l->sag, memory = l->memory, edge = l->edge;
    /* Only the control rows this layer reads: the others would come out as unused sums. */
#define CONTROL(o) (rows[o][3] + rows[o][0] * s0 + rows[o][1] * s1 + rows[o][2] * s2)
    for (int frame = 0; frame < frames; ++frame) {
        const float s0 = signals[0][frame], s1 = signals[1][frame], s2 = signals[2][frame];
        const float driven = samples[frame] * drive * maxf(.25f, 1.f + CONTROL(0));
        const float slope = driven - last;
        const float spiked = driven + overshoot * maxf(0.f, 1.f + CONTROL(3)) * slope;
        last = driven;
        const float threshold = gated ? gateThreshold * maxf(.25f, 1.f + CONTROL(1)) : 0.f;
        float bias = rest;
        if (biasEnv)
            bias += CONTROL(4);
        if (sag)
            bias -= sagAmount * one_pole(maxf(0.f, spiked), sagA, &sagged);
        float biased = spiked + bias;
        const float gate = gated ? sigmoid_pade((smooth_abs(biased) - threshold) * sharpness) : 0.f;
        float hardness = 1.f + CONTROL(2) + texture * gate;
        if (memory)
            hardness += hysteresis * sigmoid((smooth_abs(s2 + CONTROL(5)) - threshold) * sharpness);
        const float dynamicShape = shape * maxf(.25f, hardness);
        if (edge)
            biased += edgeAmount * gate * tanhf(edgeGain * slope);
        const float a = 1.f + dynamicShape * smooth_abs(biased), b = 1.f + dynamicShape * restAbs;
        const float clipped = (biased * b - rest * a) / (a * b);
        samples[frame] = (clipped + leak * one_pole((spiked - clipped) * lowInputGain, lowA, &low)) * level;
    }
#undef CONTROL
    l->previous = last, l->lowState = low, l->sagState = sagged;
}

static float knob_curve(const lite_player* p, int index, float position)
{
    return curve_at(AT(AT(p->knobCurves, span)[index], float), p->knobCurveSizes[index],
                    p->knobWarp ? sqrtf(clampf(position, 0.f, 1.f)) : position);
}

static uint32_t layout(void)
{
    const size_t values[] = {sizeof(lite_player), sizeof(layer), sizeof(band), sizeof(biquad), offsetof(lite_player, layers),
                             offsetof(lite_player, control), offsetof(lite_player, knobCurves), offsetof(lite_player, arenaBytes),
                             offsetof(layer, taps), offsetof(layer, biquads), offsetof(layer, controlMix), offsetof(layer, folded),
                             offsetof(layer, bands), offsetof(layer, kfirTaps), offsetof(layer, clipCurves), offsetof(band, knobDb)};
    uint32_t hash = 2166136261u;
    for (size_t i = 0; i < sizeof values / sizeof *values; ++i)
        hash = (hash ^ (uint32_t)values[i]) * 16777619u;
    return hash;
}

size_t lite_player_size(const void* blob, size_t bytes)
{
    lite_player_blob_header header;
    if (bytes < sizeof header)
        return 0;
    memcpy(&header, blob, sizeof header);
    return header.magic == LITE_PLAYER_MAGIC && lite_player_supports(header.version) && header.version != LITE_PLAYER_REACTIVE_VERSION && header.layout == layout()
            && header.bytes >= sizeof(lite_player) && bytes == sizeof header + header.bytes
        ? header.bytes : 0;
}

lite_player* lite_player_load(void* memory, const void* blob, size_t bytes)
{
    const size_t size = lite_player_size(blob, bytes);
    if (size == 0)
        return NULL;
    memcpy(memory, (const unsigned char*)blob + sizeof(lite_player_blob_header), size);
    lite_player* player = memory;
    player->envelopeInactive = true;
    layer* layers = AT(player->layers, layer);
    for (int i = 0; i < player->layerCount; ++i) {
        layer* l = layers + i;
        if (l->clip && l->rows == 0)
            layer_fold_table(l);
        if (!l->clip || l->rows == 0)
            continue;
        player->envelopeInactive &= !l->sag && !l->memory && !l->edge && l->textureAmount <= 1e-3f;
        for (int row = 0; row < CONTROLS; ++row)
            player->envelopeInactive &= l->folded[row][0] == 0.f && l->folded[row][1] == 0.f && l->folded[row][2] == 0.f;
    }
    return player;
}

void lite_player_reset(lite_player* p)
{
    p->control.lowState = p->control.fastState = p->control.slowState = 0.f;
    p->bandLimit.ic1 = p->bandLimit.ic2 = 0.f;
    memset(p->skipHistory, 0, sizeof p->skipHistory);
    p->levelPower = 0.f;
    for (int index = 0; index < p->layerCount; ++index)
        layer_reset(AT(p->layers, layer) + index);
}

void lite_player_set_knob(lite_player* p, int index, float position)
{
    if (index < 0 || index >= p->knobCount)
        return;
    if (p->knobPotSizes[index] > 0)
        position = curve_at(AT(AT(p->knobPotCurves, span)[index], float), p->knobPotSizes[index], position);
    const float value = knob_curve(p, index, position) - knob_curve(p, index, p->knobDefaults[index]);
    float* knobs = AT(p->control.knobs, float);
    p->knobsMoved |= position != p->knobPositions[index];
    p->knobPositions[index] = position;
    p->knobsMoved |= value != knobs[index];
    knobs[index] = value;
    for (int i = 0, pair = p->knobCount; p->knobPairs && i < p->knobCount; ++i)
        for (int j = i + 1; j < p->knobCount; ++j)
            knobs[pair++] = knobs[i] * knobs[j];
}

int lite_player_follow_layer(lite_player* p, int index)
{
    layer* layers = AT(p->layers, layer);
    if (index < p->layerCount && layers[index].knobbed)
        layer_follow(layers + index, AT(p->control.knobs, float), p->knobPositions);
    return index < p->layerCount;
}

void lite_player_follow_rest(lite_player* p)
{
    layer* layers = AT(p->layers, layer);
    p->knobsMoved = false;
    for (int index = 0; index < p->layerCount; ++index)
        layer_fold_knobs(layers + index, AT(p->control.knobs, float));
    if (p->skipKnob >= 0)
        p->skipGain = curve_at(p->skipCurve, p->skipPoints, p->knobPositions[p->skipKnob]);
    p->zeroFade = 1.f;
    for (int knob = 0; knob < p->knobCount; ++knob)
        if (p->zeroKnobs[knob])
            p->zeroFade *= clampf(p->knobPositions[knob] * (float)(p->knobCurveSizes[knob] - 1), 0.f, 1.f);
    float levelDb = 0.f;
    const span* levelCurves = AT(p->knobLevelCurves, span);
    for (int knob = 0; knob < p->knobCount; ++knob)
        if (p->knobLevelSizes[knob] > 0)
            levelDb += curve_at(AT(levelCurves[knob], float), p->knobLevelSizes[knob], p->knobPositions[knob]);
    p->zeroFade *= expf(.115129255f * levelDb);
}

void lite_player_process(lite_player* p, float* samples, int frames)
{
    if (!p->loaded || samples == NULL)
        return;
    if (p->knobsMoved) {
        for (int index = 0; lite_player_follow_layer(p, index); ++index) {}
        lite_player_follow_rest(p);
    }
    control* c = &p->control;
    layer* layers = AT(p->layers, layer);
    for (int at = 0; at < frames; at += CHUNK) {
        float* const block = samples + at;
        const int n = frames - at < CHUNK ? frames - at : CHUNK;
        if (p->bandLimited)
            svf_process(&p->bandLimit, 1, block, n, 1.f);
        static float input[CHUNK], signals[3][CHUNK];   /* off the control CPU's 4 KB stack, so not reentrant */
        if (p->skipKnob >= 0 || p->levelPoints > 0)
            memcpy(input, block, (size_t)n * sizeof *input);
        if (!p->envelopeInactive) {
            float low = c->lowState, fast = c->fastState, slow = c->slowState;
            const float lowA = clampf(c->lowAlpha, 0.f, c->maxAlpha), fastA = clampf(c->fastAlpha, 0.f, c->maxAlpha);
            const float slowA = clampf(c->slowAlpha, 0.f, c->maxAlpha), lowInputGain = c->lowInputGain;
            for (int frame = 0; frame < n; ++frame) {
                const float magnitude = smooth_abs(block[frame]);
                signals[0][frame] = one_pole(block[frame] * lowInputGain, lowA, &low);
                signals[1][frame] = one_pole(magnitude, fastA, &fast);
                signals[2][frame] = one_pole(magnitude, slowA, &slow);
            }
            c->lowState = low, c->fastState = fast, c->slowState = slow;
        }
        for (int index = 0; index < p->layerCount; ++index)
            layer_process(layers + index, block, n, (const float (*)[CHUNK])signals, c->lowInputGain, c->lowAlpha, c->maxAlpha);
        if (p->skipKnob >= 0) {
            const int kept = p->skipSize - 1;
            float line[KERNEL - 1 + CHUNK];
            memcpy(line, p->skipHistory, (size_t)kept * sizeof *line);
            memcpy(line + kept, input, (size_t)n * sizeof *line);
            for (int frame = 0; frame < n; ++frame) {
                const float* newest = line + kept + frame;
                float sum = 0.f;
                for (int tap = 0; tap < p->skipSize; ++tap)
                    sum = sum + p->skipTaps[tap] * newest[-tap];
                block[frame] += p->skipGain * sum;
            }
            memcpy(p->skipHistory, line + n, (size_t)kept * sizeof *line);
        }
        if (p->levelPoints == 0) {
            const float gainScale = p->gainScale, zeroFade = p->zeroFade;
            if (gainScale != 1.f || zeroFade != 1.f)
                for (int frame = 0; frame < n; ++frame)
                    block[frame] = block[frame] * gainScale * zeroFade;
            continue;
        }
        float power = 0.f;
        for (int frame = 0; frame < n; ++frame)
            power += input[frame] * input[frame];
        power /= (float)n;
        p->levelPower += (power > p->levelPower ? .05f : .01f) * (power - p->levelPower);
        const float db = curve_at(p->levelCurve, p->levelPoints, (10.f * log10f(p->levelPower + 1e-20f) - p->levelLowDb) / p->levelSpanDb);
        const float target = expf(.115129255f * db), step = (target - p->levelGain) / (float)n;
        for (int frame = 0; frame < n; ++frame)
            block[frame] = block[frame] * p->gainScale * p->zeroFade * (p->levelGain + step * (float)(frame + 1));
        p->levelGain = target;
    }
}
