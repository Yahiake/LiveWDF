/* A LiveWDF Full circuit on the control CPU: the engine's R-type root solved per sample in float.
 *
 * The exporter (export_full.cpp) composes the linear network into rows over [1, input, reactive states] and the root
 * impedance Z, so every port voltage a device law reads is v = open - Z i. All of it runs as deviations from the
 * resting point, so float rounding of bias voltages that cancel does not bury a quiet signal; the laws see v0 + v.
 * Diode series resistance is folded into Z, so the diode law here is the junction's own.
 *
 * Newton runs on one unknown per conducting current, with the engine's device laws. Junctions carry their own
 * voltages, as the engine's and SPICE's Newton do, so each sample starts from where they were and a step is damped
 * per junction; a class-AB output carries its error voltage, which the network fixes directly while its current
 * saturates a few thermal voltages from idle (the engine solves it in volts too); the rest carry their currents.
 * The unknowns stop when no port moves by more than the Preview tolerance, and the output and the states then
 * advance with the same rows the engine uses. */
#ifndef LIVEWDF_GP50_FULL_H
#define LIVEWDF_GP50_FULL_H

#include <math.h>
#include <stdint.h>

/* An exported header fixes the sizes; the host's checks run any circuit up to these. */
#ifdef FULL_EXACT
#define FULL_SIZE(m, field, max) (max)
#else
#define FULL_MAX_STATES 96
#define FULL_MAX_PORTS 64
#define FULL_MAX_CURRENTS 40
#define FULL_MAX_AMPS 16
#define FULL_MAX_DEVICES 64
#define FULL_SIZE(m, field, max) ((m)->field)
#endif
#define FULL_STATES(m) FULL_SIZE(m, states, FULL_MAX_STATES)
#define FULL_PORTS(m) FULL_SIZE(m, ports, FULL_MAX_PORTS)
#define FULL_CURRENTS(m) FULL_SIZE(m, currents, FULL_MAX_CURRENTS)
#define FULL_AMPS(m) FULL_SIZE(m, amps, FULL_MAX_AMPS)
#define FULL_DEVICES(m) FULL_SIZE(m, devices, FULL_MAX_DEVICES)
#define FULL_MAX_ITERATIONS 24

enum { FULL_DIODE, FULL_BJT, FULL_JFET, FULL_TRIODE, FULL_AMP };
enum { FULL_FLIP = 1, FULL_GRID = 2, FULL_CLASS_AB = 4, FULL_SLEW = 8 };

/* Law constants, by kind:
 * diode   is, 1/nvt, 1/rp, breakdown onset and current (junction volts), breakdown is, 1/(nbv vt)
 * bjt     is, bf, br, 1/(nf vt), 1/(nr vt), 1/alphaR, 1/vaf, 1/var, ise, 1/(ne vt), ikf
 * jfet    is0, vp, lambda
 * triode  kp2, kpg, cg, c0, q at rest (from the deviations: a plate's hundreds of volts would round q coarsely)
 * amp     pole, gain, 1/ro, weight, low, high, slew, limit, junction is, amp index, source offset, error at rest;
 *         the pole, its bounds and the source are deviations from the pole at rest */
struct FullDevice {
    unsigned char kind, flags, port[3], col[2];
    float c[12];
};

struct FullModel {
    unsigned short states, ports, currents, devices, amps;
    const float *open;     /* ports x (2 + states), over [1, input, states] */
    const float *z;        /* ports x currents */
    const float *out;      /* 2 + states + currents */
    const float *next;     /* states x (2 + states + currents) */
    const struct FullDevice *device;
    const float *v0, *current0, *unknown0; /* port voltages and currents at rest, and the unknowns they stand for */
    float input_volts, output_volts, tolerance;
};

struct FullState {
    float x[2 + FULL_MAX_STATES + FULL_MAX_CURRENTS]; /* 1, input, states, currents, as deviations: a row's operand */
    float unknown[FULL_MAX_CURRENTS], pole[FULL_MAX_AMPS];
    unsigned char piece[FULL_MAX_AMPS]; /* 0 follows the pole, 1 and 2 sit on the lower and upper slew or rail bound */
    float output;
    unsigned iterations, misses;
    unsigned budget; /* Newton steps left in this block, refilled by the caller: past it a sample keeps its last iterate */
};

static void full_reset(const struct FullModel *m, struct FullState *s)
{
    s->x[0] = 1.0f;
    s->x[1] = 0.0f;
    for (unsigned k = 0; k < FULL_STATES(m) + FULL_CURRENTS(m); ++k) s->x[2 + k] = 0.0f;
    for (unsigned k = 0; k < FULL_CURRENTS(m); ++k) s->unknown[k] = m->unknown0[k];
    for (unsigned k = 0; k < FULL_AMPS(m); ++k) {
        s->pole[k] = 0.0f;
        s->piece[k] = 0;
    }
    s->output = 0.0f;
    s->iterations = s->misses = 0;
    s->budget = ~0u;
}

static inline float full_dot(const float *row, const float *x, unsigned n)
{
    float sum = 0.0f;
    for (unsigned k = 0; k < n; ++k) sum += row[k] * x[k];
    return sum;
}

#define FULL_THERMAL 0.025864917f
#define FULL_STEERING_IS 1e-5f

/* Cephes expf (Moshier): newlib's costs about 60 instructions on the control CPU, this about 20 for the same float
 * accuracy. The exponent is clamped where it would leave the float range. */
static inline float full_exp(float x, float cap)
{
    x = x < cap ? x : cap;
    x = x > -87.0f ? x : -87.0f;
    const float t = 1.44269504f * x + 0.5f;
    int n = (int)t;
    n -= (float)n > t;
    const float r = x - (float)n * 0.693359375f + (float)n * 2.12194440e-4f;
    const float y = (((((1.9875691500e-4f * r + 1.3981999507e-3f) * r + 8.3334519073e-3f) * r + 4.1665795894e-2f) * r +
                      1.6666665459e-1f) * r + 5.0000001201e-1f) * r * r + r + 1.0f;
    union { uint32_t bits; float value; } scale = { (uint32_t)(n + 127) << 23 };
    return y * scale.value;
}

/* The op-amp's internal source (OpAmpEngineLaw::sourceVoltage) on one piece: following its pole, or held on the
 * tighter of the slew and rail bounds. full_piece names the piece a differential input selects. */
static inline float full_bound(const struct FullDevice *d, float pole, unsigned piece)
{
    const float slew = (d->flags & FULL_SLEW) ? d->c[6] : 1e30f;
    return piece == 1 ? (pole - slew > d->c[4] ? pole - slew : d->c[4]) : (pole + slew < d->c[5] ? pole + slew : d->c[5]);
}

static inline unsigned full_piece(const struct FullDevice *d, float pole, float diff)
{
    const float raw = pole * d->c[0] + d->c[1] * diff + d->c[10];
    return raw < full_bound(d, pole, 1) ? 1u : raw > full_bound(d, pole, 2) ? 2u : 0u;
}

static inline float full_source(const struct FullDevice *d, float pole, float diff, unsigned piece, float *slope)
{
    *slope = piece ? 0.0f : d->c[1];
    return piece ? full_bound(d, pole, piece) : pole * d->c[0] + d->c[1] * diff + d->c[10];
}

/* One steering branch of the class-AB output (OpAmpModel::outputCurrent), at its scaled exponential. */
static inline float full_branch(const struct FullDevice *d, float scaled, float *slope)
{
    const float total = d->c[7] + d->c[8] + FULL_STEERING_IS;
    const float fraction = scaled / (1.0f + scaled);
    const float current = fraction * total - d->c[8];
    *slope = current > 0.0f && current < d->c[7] ? fraction * (1.0f - fraction) * total * (1.0f / FULL_THERMAL) : 0.0f;
    return current < 0.0f ? 0.0f : current > d->c[7] ? d->c[7] : current;
}

static inline unsigned full_unknowns(const struct FullDevice *d)
{
    return d->kind == FULL_BJT || (d->kind == FULL_TRIODE && (d->flags & FULL_GRID)) ? 2u : 1u;
}

/* The currents a device's unknowns stand for, and their derivatives by those unknowns (one row per current). */
static void full_device_currents(const struct FullDevice *d, const float *u, float *i, float slope[][2])
{
    const float *c = d->c;
    if (d->kind == FULL_DIODE && u[0] < c[3]) {
        /* DiodeModel::eval's breakdown branch: the forward law mirrored about the onset. */
        const float x = c[3] - u[0], e = full_exp(x * c[6], 80.0f);
        i[0] = c[4] - c[5] * (e - 1.0f) - x * c[2];
        slope[0][0] = c[5] * c[6] * e + c[2];
    } else if (d->kind == FULL_DIODE) {
        const float e = full_exp(u[0] * c[1], 80.0f);
        i[0] = c[0] * (e - 1.0f) + u[0] * c[2];
        slope[0][0] = c[0] * c[1] * e + c[2];
    } else if (d->kind == FULL_BJT) {
        /* BjtModel::evaluateValidatedEM on the device's own junction voltages (vbe, vbc). */
        const float p = (d->flags & FULL_FLIP) ? -1.0f : 1.0f, vbe = u[0], vbc = u[1];
        const float be = vbe * c[3], bc = vbc * c[4];
        const float eBe = full_exp(be, 40.0f), eBc = full_exp(bc, 40.0f);
        const float iBe = c[0] * (eBe - 1.0f), iBc = c[0] * (eBc - 1.0f);
        const float gBe = be < 40.0f ? c[0] * eBe * c[3] : 0.0f, gBc = bc < 40.0f ? c[0] * eBc * c[4] : 0.0f;
        float ib = iBe / c[1] + iBc / c[2], ic = iBe - iBc * c[5];
        float dibBe = gBe / c[1], dibBc = gBc / c[2], dicBe = gBe, dicBc = -gBc * c[5];
        if (c[10] > 0.0f) {
            const float early = 1.0f - vbc * c[6] - vbe * c[7], transport = iBe - iBc;
            const float root = sqrtf(1.0f + 4.0f * (iBe / c[10])), injection = 0.5f * (1.0f + root);
            const float adjusted = transport * early / injection;
            ic = adjusted - iBc / c[2];
            dicBe = (gBe * early - transport * c[7] - adjusted * (gBe / c[10]) / root) / injection;
            dicBc = (-gBc * early - transport * c[6]) / injection - gBc / c[2];
        } else if (c[6] > 0.0f || c[7] > 0.0f) {
            const float early = -vbc * c[6] - vbe * c[7], transport = iBe - iBc;
            ic += transport * early;
            dicBe += gBe * early - transport * c[7];
            dicBc += -gBc * early - transport * c[6];
        }
        if (c[8] > 0.0f) {
            const float leak = vbe * c[9], e = full_exp(leak, 40.0f);
            ib += c[8] * (e - 1.0f);
            if (leak < 40.0f) dibBe += c[8] * e * c[9];
        }
        i[0] = p * ic;
        i[1] = p * ib;
        slope[0][0] = p * dicBe; slope[0][1] = p * dicBc;
        slope[1][0] = p * dibBe; slope[1][1] = p * dibBc;
    } else if (d->flags & FULL_CLASS_AB) {
        const float ratio = c[8] / FULL_STEERING_IS, e = full_exp(u[0] * (1.0f / FULL_THERMAL), 80.0f);
        float in, out;
        i[0] = full_branch(d, ratio * e, &in) - full_branch(d, ratio / e, &out);
        slope[0][0] = in + out;
    } else {
        for (unsigned k = 0; k < full_unknowns(d); ++k) i[k] = u[k];
        slope[0][0] = slope[1][1] = 1.0f;
        slope[0][1] = slope[1][0] = 0.0f;
    }
}

/* Junctions and class-AB outputs carry voltages; the other laws carry their currents' deviations from rest, whose
 * float steps are fine enough for any port behind a large impedance. */
static inline unsigned full_carries_voltage(const struct FullDevice *d)
{
    return d->kind == FULL_DIODE || d->kind == FULL_BJT || (d->flags & FULL_CLASS_AB);
}

static inline unsigned full_reads(const struct FullDevice *d)
{
    return d->kind == FULL_AMP ? 3u : d->kind == FULL_DIODE ? 1u : 2u;
}

/* What the network makes of a device's unknowns at port voltages v (deviations dv): a junction's voltages, a
 * class-AB output's error, or the currents of the other laws; and their derivatives by the ports it reads. */
static void full_law(const struct FullDevice *d, const float *v, const float *dv, const struct FullState *s, float *i,
                     float g[][3])
{
    const float *c = d->c;
    switch (d->kind) {
    case FULL_DIODE:
        i[0] = v[d->port[0]];
        g[0][0] = 1.0f;
        break;
    case FULL_BJT: {
        const float p = (d->flags & FULL_FLIP) ? -1.0f : 1.0f;
        i[0] = p * v[d->port[1]];
        i[1] = p * (v[d->port[1]] - v[d->port[0]]);
        g[0][0] = 0.0f; g[0][1] = p;
        g[1][0] = -p; g[1][1] = p;
        break;
    }
    case FULL_JFET: {
        const float p = (d->flags & FULL_FLIP) ? -1.0f : 1.0f;
        float vgs = p * v[d->port[1]], vds = p * v[d->port[0]], sign = 1.0f;
        if (vds < 0.0f) { vgs -= vds; vds = -vds; sign = -1.0f; }
        const float vov = vgs - c[1], k = 2.0f * c[0] / (c[1] * c[1]), lambda = 1.0f + c[2] * vds;
        float id = 0.0f, dds = 0.0f, dgs = 0.0f;
        if (vov > 0.0f) {
            if (vds < vov) {
                const float u = vov * vds - 0.5f * vds * vds;
                id = k * u * lambda;
                dds = k * ((vov - vds) * lambda + c[2] * u);
                dgs = k * vds * lambda;
            } else {
                const float a = 1.0f - vgs / c[1];
                id = c[0] * a * a * lambda;
                dgs = -2.0f * c[0] * a * lambda / c[1];
                dds = c[0] * a * a * c[2];
            }
        }
        if (sign < 0.0f) { dds += dgs; dgs = -dgs; }
        i[0] = p * sign * id;
        g[0][0] = dds;
        g[0][1] = dgs;
        break;
    }
    case FULL_TRIODE: {
        const float q = c[4] + dv[d->port[0]] + c[2] * dv[d->port[1]];
        i[0] = q > 0.0f ? c[0] * q * q : 0.0f;
        g[0][0] = q > 0.0f ? 2.0f * c[0] * q : 0.0f;
        g[0][1] = q > 0.0f ? c[1] * q : 0.0f;
        if (d->flags & FULL_GRID) {
            static const float on[3] = {-0.0745f, 0.0941f, 0.3f}, r[3] = {3494.0f, 1550.0f, 1100.0f};
            const float vg = v[d->port[1]];
            float ig = 0.0f, slope = 0.0f;
            for (unsigned k = 0; k < 3; ++k)
                if (vg - on[k] > r[k] * ig) { ig = (vg - on[k]) / r[k]; slope = 1.0f / r[k]; }
            i[1] = ig;
            g[1][0] = 0.0f;
            g[1][1] = slope;
        }
        break;
    }
    case FULL_AMP: {
        float slope;
        const unsigned amp = (unsigned)c[9];
        const float source = full_source(d, s->pole[amp], dv[d->port[1]] - dv[d->port[2]], s->piece[amp], &slope);
        const float error = c[11] + c[3] * dv[d->port[0]] - source, gout = (d->flags & FULL_CLASS_AB) ? 1.0f : c[2];
        i[0] = error * gout;
        g[0][0] = c[3] * gout;
        g[0][1] = -slope * gout;
        g[0][2] = slope * gout;
        break;
    }
    }
}

/* SPICE's pnjlim (DiodeModel::limit): a forward step past the knee and over two thermal voltages goes
 * logarithmically, and one from below the knee lands where the law's current matches the step's. */
static inline float full_damp(float v, float change, float nvt, float is)
{
    const float next = v + change;
    if (change <= 2.0f * nvt || next <= nvt * logf(nvt / (1.41421356f * is))) return change;
    return (v > 0.0f ? v + nvt * logf(1.0f + change / nvt) : nvt * logf(next / nvt)) - v;
}

/* Solve a x = b in place by Gaussian elimination with partial pivoting; b becomes x. */
static void full_solve(float a[][FULL_MAX_CURRENTS], float *b, unsigned n)
{
    for (unsigned k = 0; k < n; ++k) {
        unsigned pivot = k;
        for (unsigned r = k + 1; r < n; ++r)
            if (fabsf(a[r][k]) > fabsf(a[pivot][k])) pivot = r;
        if (pivot != k) {
            for (unsigned c = k; c < n; ++c) { const float t = a[k][c]; a[k][c] = a[pivot][c]; a[pivot][c] = t; }
            const float t = b[k]; b[k] = b[pivot]; b[pivot] = t;
        }
        const float inverse = 1.0f / a[k][k];
        for (unsigned r = k + 1; r < n; ++r) {
            const float f = a[r][k] * inverse;
            for (unsigned c = k + 1; c < n; ++c) a[r][c] -= f * a[k][c];
            b[r] -= f * b[k];
        }
    }
    for (unsigned k = n; k-- > 0;) {
        float sum = b[k];
        for (unsigned c = k + 1; c < n; ++c) sum -= a[k][c] * b[c];
        b[k] = sum / a[k][k];
    }
}

/* The currents the unknowns stand for, as deviations from rest, and Z times their derivatives by the unknowns. */
static void full_currents(const struct FullModel *m, const float *unknown, float *current, float slopes[][2][2],
                          float zd[][FULL_MAX_CURRENTS])
{
    const unsigned n = FULL_CURRENTS(m);
    for (unsigned k = 0; k < FULL_DEVICES(m); ++k) {
        const struct FullDevice *d = &m->device[k];
        const unsigned base = d->col[0], count = full_unknowns(d);
        float (*slope)[2] = slopes[k];
        full_device_currents(d, unknown + base, current + base, slope);
        if (full_carries_voltage(d))
            for (unsigned j = 0; j < count; ++j) current[base + j] -= m->current0[base + j];
        for (unsigned p = 0; p < FULL_PORTS(m); ++p)
            for (unsigned j = 0; j < count; ++j) {
                float sum = 0.0f;
                for (unsigned r = 0; r < count; ++r) sum += m->z[p * n + base + r] * slope[r][j];
                zd[p][base + j] = sum;
            }
    }
}

/* How far a change of the unknowns moves the circuit, in volts: through Z at every port, and a junction's own
 * voltage directly, since a junction's current, and so its effect, can be small while its voltage is far off. */
static float full_moved(const struct FullModel *m, float zd[][FULL_MAX_CURRENTS], const float *change)
{
    float moved = 0.0f;
    for (unsigned p = 0; p < FULL_PORTS(m); ++p) {
        const float r = fabsf(full_dot(zd[p], change, FULL_CURRENTS(m)));
        if (r > moved) moved = r;
    }
    for (unsigned k = 0; k < FULL_DEVICES(m); ++k) {
        const struct FullDevice *d = &m->device[k];
        if (d->kind != FULL_DIODE && d->kind != FULL_BJT) continue;
        for (unsigned c = 0; c < full_unknowns(d); ++c)
            if (fabsf(change[d->col[c]]) > moved) moved = fabsf(change[d->col[c]]);
    }
    return moved;
}

/* The linear rows: open-circuit port voltages, Z times the currents, the next states and the output. An exported
 * header brings them as code holding only their nonzero terms. */
static void full_rows(const float *rows, unsigned count, unsigned width, const float *x, float *out)
{
    for (unsigned k = 0; k < count; ++k) out[k] = full_dot(rows + k * width, x, width);
}
#ifdef FULL_EXACT
#define FULL_OPEN(m, x, o) full_open_rows(x, o)
#define FULL_Z(m, i, o) full_z_rows(i, o)
#define FULL_NEXT(m, x, o) full_next_rows(x, o)
#define FULL_OUT(m, x) full_out_row(x)
#else
#define FULL_OPEN(m, x, o) full_rows((m)->open, FULL_PORTS(m), 2u + FULL_STATES(m), x, o)
#define FULL_Z(m, i, o) full_rows((m)->z, FULL_PORTS(m), FULL_CURRENTS(m), i, o)
#define FULL_NEXT(m, x, o) full_rows((m)->next, FULL_STATES(m), 2u + FULL_STATES(m) + FULL_CURRENTS(m), x, o)
#define FULL_OUT(m, x) full_dot((m)->out, x, 2u + FULL_STATES(m) + FULL_CURRENTS(m))
#endif

/* Under 1 kV and a number, read from the bits so -ffast-math cannot drop the test. */
static inline unsigned full_sane(float x)
{
    union { float value; uint32_t bits; } b = { x };
    return (b.bits & 0x7fffffffu) < 0x447a0000u;
}

/* Input and output in volts. */
static float full_step(const struct FullModel *m, struct FullState *s, float input)
{
    const unsigned width = 2u + FULL_STATES(m), n = FULL_CURRENTS(m), ports = FULL_PORTS(m);
    float *current = s->x + width, *unknown = s->unknown;
    float open[FULL_MAX_PORTS], dv[FULL_MAX_PORTS], v[FULL_MAX_PORTS], f[FULL_MAX_CURRENTS], g[FULL_MAX_CURRENTS][3];
    float zd[FULL_MAX_PORTS][FULL_MAX_CURRENTS], jacobian[FULL_MAX_CURRENTS][FULL_MAX_CURRENTS];
    float slopes[FULL_MAX_DEVICES][2][2];
    float saved[FULL_MAX_CURRENTS];
    for (unsigned k = 0; k < n; ++k) saved[k] = unknown[k];
    s->x[1] = input;
    FULL_OPEN(m, s->x, open);

    /* Each op-amp's slew and rail clamps are held fixed while Newton runs, so its law stays smooth; a solution whose
     * unclamped source picks another piece is solved again on that piece (negative feedback makes it the one the
     * engine's clamp lands on). Newton stops when no port moves by more than the tolerance, or, as the engine keeps a
     * near miss and stops at its rounding floor, when a step no longer shrinks under 0.1 mV or a few float steps of the
     * largest port voltage: rounding amplified by an op-amp's gain or a plate's hundreds of volts sits there. */
    unsigned iteration = 0, missed = 0;
    for (unsigned pass = 0;; ++pass) {
        unsigned landed = 0;
        for (float last = 1e30f;;) {
            full_currents(m, unknown, current, slopes, zd);
            FULL_Z(m, current, dv);
            for (unsigned p = 0; p < ports; ++p) {
                dv[p] = open[p] - dv[p];
                v[p] = m->v0[p] + dv[p];
            }
            for (unsigned k = 0; k < FULL_DEVICES(m); ++k) {
                const struct FullDevice *d = &m->device[k];
                float i[2];
                full_law(d, v, dv, s, i, g + d->col[0]);
                for (unsigned c = 0; c < full_unknowns(d); ++c)
                    f[d->col[c]] = (full_carries_voltage(d) ? i[c] : i[c] - m->current0[d->col[c]]) - unknown[d->col[c]];
            }
            if (++iteration >= FULL_MAX_ITERATIONS || !s->budget) { missed = 1; break; }
            --s->budget;
            /* J = I + G Z D over the ports each law reads. */
            for (unsigned k = 0; k < FULL_DEVICES(m); ++k) {
                const struct FullDevice *d = &m->device[k];
                for (unsigned c = 0; c < full_unknowns(d); ++c) {
                    float *row = jacobian[d->col[c]];
                    for (unsigned col = 0; col < n; ++col) {
                        float sum = col == d->col[c] ? 1.0f : 0.0f;
                        for (unsigned r = 0; r < full_reads(d); ++r) sum += g[d->col[c]][r] * zd[d->port[r]][col];
                        row[col] = sum;
                    }
                }
            }
            full_solve(jacobian, f, n);
            for (unsigned k = 0; k < FULL_DEVICES(m); ++k) {
                const struct FullDevice *d = &m->device[k];
                float *u = unknown + d->col[0], *change = f + d->col[0];
                if (d->kind == FULL_DIODE) {
                    change[0] = full_damp(u[0], change[0], 1.0f / d->c[1], d->c[0]);
                    if (d->c[3] > -1e29f) change[0] = -full_damp(d->c[3] - u[0], -change[0], 1.0f / d->c[6], d->c[5]);
                } else if (d->kind == FULL_BJT) {
                    change[0] = full_damp(u[0], change[0], 1.0f / d->c[3], d->c[0]);
                    change[1] = full_damp(u[1], change[1], 1.0f / d->c[4], d->c[0]);
                } else if ((d->flags & FULL_CLASS_AB) && fabsf(u[0] + change[0]) > fabsf(u[0]) &&
                           fabsf(change[0]) > 2.0f * FULL_THERMAL) {
                    /* A class-AB error grows its branch currents exponentially below about five thermal voltages. */
                    const float limited = 2.0f * FULL_THERMAL + FULL_THERMAL * logf(fabsf(change[0]) / FULL_THERMAL - 1.0f);
                    change[0] = copysignf(limited, change[0]);
                }
            }
            for (unsigned k = 0; k < n; ++k) unknown[k] += f[k];
            const float moved = full_moved(m, zd, f);
            float floor = 1e-4f;
            for (unsigned p = 0; p < ports; ++p)
                if (2e-6f * fabsf(v[p]) > floor) floor = 2e-6f * fabsf(v[p]);
            landed = moved <= m->tolerance;
            if (landed || (moved <= floor && moved > 0.25f * last)) break;
            last = moved;
        }
        /* A step under the tolerance moves the currents along their slopes to well under it. */
        if (landed)
            for (unsigned k = 0; k < FULL_DEVICES(m); ++k) {
                const struct FullDevice *d = &m->device[k];
                for (unsigned r = 0; r < full_unknowns(d); ++r)
                    for (unsigned j = 0; j < full_unknowns(d); ++j) current[d->col[r]] += slopes[k][r][j] * f[d->col[j]];
            }
        else
            full_currents(m, unknown, current, slopes, zd);
        FULL_Z(m, current, dv);
        for (unsigned p = 0; p < ports; ++p) dv[p] = open[p] - dv[p];
        unsigned changed = 0;
        for (unsigned k = 0; k < FULL_DEVICES(m); ++k) {
            const struct FullDevice *d = &m->device[k];
            if (d->kind != FULL_AMP) continue;
            const unsigned amp = (unsigned)d->c[9], piece = full_piece(d, s->pole[amp], dv[d->port[1]] - dv[d->port[2]]);
            /* Leaving a bound goes through the free piece: the source moves monotonically with the network. */
            const unsigned next = s->piece[amp] && piece != s->piece[amp] ? 0u : piece;
            changed |= next != s->piece[amp];
            s->piece[amp] = (unsigned char)next;
        }
        if (missed || !changed) break;
        if (pass == 3) { missed = 1; break; }
    }
    s->iterations += iteration;
    const float output = FULL_OUT(m, s->x);
    /* As the engine does, a sample that is not a voltage the circuit can hold is dropped and the last good one kept. */
    unsigned sane = full_sane(output);
    for (unsigned p = 0; p < ports; ++p) sane &= full_sane(dv[p]);
    s->misses += missed || !sane;
    if (!sane) {
        for (unsigned k = 0; k < n; ++k) unknown[k] = saved[k];
        return s->output;
    }
    s->output = output;
    float next[FULL_MAX_STATES];
    FULL_NEXT(m, s->x, next);
    for (unsigned k = 0; k < FULL_STATES(m); ++k) s->x[2 + k] = next[k];
    for (unsigned k = 0; k < FULL_DEVICES(m); ++k) {
        const struct FullDevice *d = &m->device[k];
        if (d->kind != FULL_AMP) continue;
        float slope, *pole = &s->pole[(unsigned)d->c[9]];
        const float diff = dv[d->port[1]] - dv[d->port[2]];
        *pole = full_source(d, *pole, diff, full_piece(d, *pole, diff), &slope);
    }
    return output;
}

#endif
