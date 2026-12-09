/* A LiveWDF Full circuit on the control CPU: the engine's R-type root solved for its conducting port currents.
 *
 * The exporter (export_full.cpp) composes the linear network into rows over [1, input, reactive states] and the root
 * impedance Z, so every port voltage a device law reads is v = open - Z i. Each sample warm-starts from the previous
 * currents and runs Newton on F(i) = i - g(v(i)) with the engine's device laws in float, stops when no port moves by
 * more than the Preview tolerance, and then advances the output and the states with the same rows the engine uses.
 * Diode series resistance is folded into Z, so the diode law here is the junction's own. */
#ifndef LIVEWDF_GP50_FULL_H
#define LIVEWDF_GP50_FULL_H

#include <math.h>

#ifndef FULL_MAX_STATES
#define FULL_MAX_STATES 96
#define FULL_MAX_PORTS 64
#define FULL_MAX_CURRENTS 40
#define FULL_MAX_AMPS 16
#endif
#define FULL_MAX_ITERATIONS 12

enum { FULL_DIODE, FULL_BJT, FULL_JFET, FULL_TRIODE, FULL_AMP };
enum { FULL_FLIP = 1, FULL_GRID = 2, FULL_CLASS_AB = 4, FULL_EMBEDDED = 8, FULL_SLEW = 16 };

/* Law constants, by kind:
 * diode   is, 1/nvt, 1/rp
 * bjt     is, bf, br, 1/(nf vt), 1/(nr vt), 1/alphaR, 1/vaf, 1/var, ise, 1/(ne vt), ikf
 * jfet    is0, vp, lambda
 * triode  kp2, kpg, cg, c0
 * amp     pole, gain, 1/ro, weight, low, high, slew, limit, junction is, amp index */
struct FullDevice {
    unsigned char kind, flags, port[3], col[2];
    float c[11];
};

struct FullModel {
    unsigned short states, ports, currents, devices, amps;
    const float *open;     /* ports x (2 + states) */
    const float *z;        /* ports x currents */
    const float *out;      /* 2 + states + currents */
    const float *next;     /* states x (2 + states + currents) */
    const struct FullDevice *device;
    const float *state0, *current0, *pole0;
    float input_volts, output_volts, tolerance;
};

struct FullState {
    float x[2 + FULL_MAX_STATES + FULL_MAX_CURRENTS]; /* 1, input, states, currents: one row's operand */
    float pole[FULL_MAX_AMPS];
    unsigned iterations, misses;
};

static void full_reset(const struct FullModel *m, struct FullState *s)
{
    s->x[0] = 1.0f;
    s->x[1] = 0.0f;
    for (unsigned k = 0; k < m->states; ++k) s->x[2 + k] = m->state0[k];
    for (unsigned k = 0; k < m->currents; ++k) s->x[2 + m->states + k] = m->current0[k];
    for (unsigned k = 0; k < m->amps; ++k) s->pole[k] = m->pole0[k];
    s->iterations = s->misses = 0;
}

static inline float full_dot(const float *row, const float *x, unsigned n)
{
    float sum = 0.0f;
    for (unsigned k = 0; k < n; ++k) sum += row[k] * x[k];
    return sum;
}

#define FULL_THERMAL 0.025864917f
#define FULL_STEERING_IS 1e-5f

static inline float full_exp(float x, float cap)
{
    return expf(x < cap ? x : cap);
}

/* The op-amp's internal source after its pole, slew and rails (OpAmpEngineLaw::sourceVoltage), and its slope. */
static inline float full_source(const struct FullDevice *d, float pole, float diff, float *slope)
{
    float source = pole * d->c[0] + d->c[1] * diff;
    *slope = d->c[1];
    if (d->flags & FULL_SLEW) {
        if (source > pole + d->c[6]) { source = pole + d->c[6]; *slope = 0.0f; }
        else if (source < pole - d->c[6]) { source = pole - d->c[6]; *slope = 0.0f; }
    }
    if (source > d->c[5]) { source = d->c[5]; *slope = 0.0f; }
    else if (source < d->c[4]) { source = d->c[4]; *slope = 0.0f; }
    return source;
}

/* One steering branch of the class-AB output (OpAmpModel::outputCurrent). */
static inline float full_branch(const struct FullDevice *d, float v, float *slope)
{
    const float total = d->c[7] + d->c[8] + FULL_STEERING_IS;
    const float scaled = d->c[8] / FULL_STEERING_IS * full_exp(v * (1.0f / FULL_THERMAL), 80.0f);
    const float fraction = scaled / (1.0f + scaled);
    const float current = fraction * total - d->c[8];
    *slope = current > 0.0f && current < d->c[7] ? fraction * (1.0f - fraction) * total * (1.0f / FULL_THERMAL) : 0.0f;
    return current < 0.0f ? 0.0f : current > d->c[7] ? d->c[7] : current;
}

/* Currents of one device at port voltages v, and dI/dv into g[col][0..2] for its ports. */
static void full_law(const struct FullDevice *d, const float *v, const float *pole, float *i, float g[][3])
{
    const float *c = d->c;
    switch (d->kind) {
    case FULL_DIODE: {
        const float e = full_exp(v[d->port[0]] * c[1], 80.0f);
        i[0] = c[0] * (e - 1.0f) + v[d->port[0]] * c[2];
        g[0][0] = c[0] * c[1] * e + c[2];
        break;
    }
    case FULL_BJT: {
        const float p = (d->flags & FULL_FLIP) ? -1.0f : 1.0f;
        const float vbe = p * v[d->port[1]], vbc = p * (v[d->port[1]] - v[d->port[0]]);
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
        g[0][0] = -dicBc; g[0][1] = dicBe + dicBc;
        g[1][0] = -dibBc; g[1][1] = dibBe + dibBc;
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
        const float q = v[d->port[0]] + c[2] * v[d->port[1]] + c[3];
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
        float slope, gout;
        const float source = full_source(d, pole[(unsigned)c[9]], v[d->port[1]] - v[d->port[2]], &slope);
        const float error = c[3] * v[d->port[0]] - source;
        if (d->flags & FULL_CLASS_AB) {
            float in, out;
            i[0] = full_branch(d, error, &in) - full_branch(d, -error, &out);
            gout = in + out;
            /* A clamped stage has zero slope; keep the idle conductance so Newton can leave the clamp. */
            if (gout < c[2]) gout = c[2];
        } else {
            gout = c[2];
            i[0] = error * gout;
        }
        const float embedded = (d->flags & FULL_EMBEDDED) ? c[2] : 0.0f;
        i[0] -= embedded * v[d->port[0]];
        g[0][0] = c[3] * gout - embedded;
        g[0][1] = -slope * gout;
        g[0][2] = slope * gout;
        break;
    }
    }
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

/* Input and output in volts. */
static float full_step(const struct FullModel *m, struct FullState *s, float input)
{
    const unsigned width = 2u + m->states, n = m->currents, ports = m->ports;
    float *current = s->x + width;
    float open[FULL_MAX_PORTS], v[FULL_MAX_PORTS], f[FULL_MAX_CURRENTS], g[FULL_MAX_CURRENTS][3];
    float jacobian[FULL_MAX_CURRENTS][FULL_MAX_CURRENTS];
    s->x[1] = input;
    for (unsigned p = 0; p < ports; ++p) open[p] = full_dot(m->open + p * width, s->x, width);

    unsigned iteration = 0;
    for (;;) {
        for (unsigned p = 0; p < ports; ++p) v[p] = open[p] - full_dot(m->z + p * n, current, n);
        for (unsigned k = 0; k < m->devices; ++k) {
            const struct FullDevice *d = &m->device[k];
            float i[2];
            full_law(d, v, s->pole, i, g + d->col[0]);
            const unsigned conducting = d->kind == FULL_BJT || (d->kind == FULL_TRIODE && (d->flags & FULL_GRID)) ? 2u : 1u;
            for (unsigned c = 0; c < conducting; ++c) f[d->col[c]] = i[c] - current[d->col[c]];
        }
        /* J = I + G Z over the ports each current's law reads. */
        for (unsigned k = 0; k < m->devices; ++k) {
            const struct FullDevice *d = &m->device[k];
            const unsigned reads = d->kind == FULL_AMP ? 3u : d->kind == FULL_DIODE ? 1u : 2u;
            const unsigned conducting = d->kind == FULL_BJT || (d->kind == FULL_TRIODE && (d->flags & FULL_GRID)) ? 2u : 1u;
            for (unsigned c = 0; c < conducting; ++c) {
                float *row = jacobian[d->col[c]];
                for (unsigned col = 0; col < n; ++col) {
                    float sum = col == d->col[c] ? 1.0f : 0.0f;
                    for (unsigned r = 0; r < reads; ++r) sum += g[d->col[c]][r] * m->z[d->port[r] * n + col];
                    row[col] = sum;
                }
            }
        }
        full_solve(jacobian, f, n);
        float moved = 0.0f;
        for (unsigned p = 0; p < ports; ++p) {
            const float dv = fabsf(full_dot(m->z + p * n, f, n));
            if (dv > moved) moved = dv;
        }
        for (unsigned k = 0; k < n; ++k) current[k] += f[k];
        ++iteration;
        if (moved <= m->tolerance) break;
        if (iteration == FULL_MAX_ITERATIONS) { ++s->misses; break; }
    }
    s->iterations += iteration;

    const float output = full_dot(m->out, s->x, width + n);
    float next[FULL_MAX_STATES];
    for (unsigned k = 0; k < m->states; ++k) next[k] = full_dot(m->next + k * (width + n), s->x, width + n);
    for (unsigned k = 0; k < m->states; ++k) s->x[2 + k] = next[k];
    for (unsigned k = 0; k < m->devices; ++k) {
        const struct FullDevice *d = &m->device[k];
        if (d->kind != FULL_AMP) continue;
        float slope, *pole = &s->pole[(unsigned)d->c[9]];
        const float pos = open[d->port[1]] - full_dot(m->z + d->port[1] * n, current, n);
        const float neg = open[d->port[2]] - full_dot(m->z + d->port[2] * n, current, n);
        *pole = full_source(d, *pole, pos - neg, &slope);
    }
    return output;
}

#endif
