/* A LiveWDF Full circuit on the GP-50 as the desktop Preview plays it: the engine's loaded-junction plan
 * (EngineLoadedJunction.cpp, tryLoadedJunctionRoot), exported per circuit by export_full.cpp, in float.
 *
 * Op-amps on their linear piece are folded into the network as affine sources; each junction's same-sample load is
 * folded into its law, tabulated in milliamps over its loaded drive, so only the mutual coupling between the laws is
 * solved: a few corrections of an m x m system per sample, m the plan's laws. Everything runs as deviations from the
 * resting point (the laws' tables too), so float rounding of bias voltages does not bury a quiet signal; a law reads
 * its table at its rest argument plus the deviation. The linear rows (states to open-circuit port voltages, port
 * currents to the next states and the output) are full.h's. */
#ifndef LIVEWDF_GP50_PLAN_H
#define LIVEWDF_GP50_PLAN_H

#include "full.h"

#ifndef PLAN_EXACT
#define PLAN_MAX_PORTS 64
#define PLAN_MAX_LAWS 16
#define PLAN_MAX_ENTRIES 128
#endif
#define PLAN_CORRECTIONS 8
#define PLAN_BJT_CORRECTIONS 4

enum { PLAN_TABLE, PLAN_BJT, PLAN_POLE, PLAN_FET };

/* A law senses gain (open[port] - open[negative]); a pole law adds inverse_pole times its amp's source. */
struct PlanLaw {
    unsigned char kind, port, negative, amp, fet_port, diode, opposite; /* opposite: its port, 0xff for none */
    float gain, inverse_pole, resistance, rest; /* rest: the argument at the resting point */
    float q0;                                   /* the unknown at rest: milliamps, or a pole's volts */
    const float *table;                         /* deviations from q0 at rest + (k - base) / 512 V */
    int base, bins;
    float fet[3];                               /* conductance, transconductance, offset (FET laws) */
    float seed[2];                              /* a transistor's 1000 Is and 1 / (n Vt), to start from */
};

struct PlanEntry { unsigned char row, col; float value; };

/* An op-amp folded in on its linear piece: past a rail or its slew it needs the railed plan. */
struct PlanPole { unsigned char port, amp; float source, history; };

/* The linear parts are composed at export, in double, into rows over the operand z = [1, input, states | amp sources |
 * unknowns | opposite diodes' currents] (deviations): no port voltage or current the plan does not read is formed, and
 * the affine op-amp currents, which would cancel large terms in float, are folded in. */
struct PlanModel {
    unsigned short states, ports, laws, amps, opposite, linear_poles, buffers;
    const struct PlanLaw *law;
    const float *mutual;           /* laws x laws */
    const float *gate;             /* laws x laws: what the unknowns add to a FET law's gate */
    void (*sense)(const float *z, float *o); /* each law's drive, then each FET law's gate */
    void (*probe)(const float *z, float *o); /* each folded pole's input difference, each opposite diode's voltage, each
                                              * buffer transistor's base and base-collector voltage */
    void (*next)(const float *z, float *o);  /* the next states, then the output */
    const float *sense_rows, *probe_rows, *next_rows; /* the same, as data, when no function is emitted */
    const float *seed_rows;            /* every port's voltage, then current: what a swap to the railed plan seeds from */
    const struct PlanEntry *reverse;   /* row: opposite port, col: sense port; value unused */
    const struct FullDevice *reverse_law;  /* the opposite diodes' laws (full.h) */
    const float *reverse_v0, *reverse_i0;  /* their junction voltage and current at rest */
    const struct FullDevice *fet;      /* per law: a FET law's JFET (full.h) reading v = {vds, vgs} */
    const float *v0;                   /* port voltages at rest */
    const float *pole0;                /* each amp's source at rest */
    const float *rail;                 /* each amp's low and high rail, absolute */
    const float *gate0;                /* per law: a FET's gate voltage at rest */
    const float *slew;                 /* each amp's largest source step, 0 when none */
    const float *buffer;               /* each buffer transistor's sign and base-collector headroom at rest */
    const struct PlanPole *linear_pole;
    const struct PlanModel *railed;    /* every op-amp a law, clamped: the engine swaps to it for good once one rails */
};

struct PlanState {
    float z[2 + FULL_MAX_STATES + FULL_MAX_AMPS + 2 * PLAN_MAX_LAWS];
    float dq[PLAN_MAX_LAWS], pole[FULL_MAX_AMPS];  /* deviations */
    float output;
    unsigned corrections, misses, budget, railed;
};

#define PLAN_ROWS(m, name, count, width, z, o)                                                                          \
    do {                                                                                                               \
        if ((m)->name) (m)->name(z, o);                                                                                \
        else full_rows((m)->name##_rows, count, width, z, o);                                                          \
    } while (0)

#ifdef PLAN_EXACT
#define PLAN_SIZE(m, field, max) (max)
#else
#define PLAN_SIZE(m, field, max) ((m)->field)
#endif
#ifndef PLAN_PRIMARY_LAWS
#define PLAN_PRIMARY_LAWS m->laws
#define PLAN_RAILED_LAWS m->railed->laws
#endif

static void plan_reset(const struct PlanModel *m, struct PlanState *s)
{
    for (unsigned k = 0; k < sizeof s->z / sizeof s->z[0]; ++k) s->z[k] = 0.0f;
    s->z[0] = 1.0f;
    for (unsigned k = 0; k < PLAN_MAX_LAWS; ++k) s->dq[k] = 0.0f;
    for (unsigned k = 0; k < FULL_MAX_AMPS; ++k) s->pole[k] = 0.0f;
    s->output = 0.0f;
    s->corrections = s->misses = s->railed = 0;
    s->budget = ~0u;
    (void)m;
}

/* The law's table at drive x (volts, absolute), as a deviation from q0, and its slope; out of the exported window
 * it runs on along the edge slope and counts a miss. */
static inline float plan_clamp(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }

#ifdef PLAN_RANGE
PLAN_RANGE
#endif

static inline float plan_table(const struct PlanLaw *l, float x, float *slope, unsigned *outside)
{
#ifdef PLAN_RANGE
    plan_range(l, x);
#endif
    const float index = x * 512.0f + (float)(16384 - l->base); /* x + 32 first would round x to 4 uV */
    int bin = (int)index;
    if (index < 0.0f) bin = -1;
    if (bin < 0 || bin >= l->bins - 1) {
        *outside = 1;
        bin = bin < 0 ? 0 : l->bins - 2;
    }
    const float delta = l->table[bin + 1] - l->table[bin];
    *slope = delta * 512.0f;
    return l->table[bin] + (index - (float)bin) * delta;
}

/* The railed plan's unknowns from the primary's operand, as the engine seeds a plan it swaps in. */
static void plan_seed(const struct PlanModel *from, const struct PlanModel *m, struct PlanState *s)
{
    const unsigned k = from->ports, width = 2u + from->states + from->amps + from->laws + from->opposite;
    float vt[2 * PLAN_MAX_PORTS];
    const float *current = vt + k;
    full_rows(from->seed_rows, 2 * k, width, s->z, vt);
    for (unsigned i = 0; i < m->laws; ++i) {
        const struct PlanLaw *l = &m->law[i];
        if (l->kind == PLAN_POLE) s->dq[i] = s->pole[l->amp];
        else if (l->kind == PLAN_FET)
            s->dq[i] = 1000.0f * (current[l->fet_port] - l->fet[0] * vt[l->fet_port] - l->fet[1] * vt[l->fet_port + 1]);
        else if (l->kind == PLAN_BJT) {
            const float v = l->gain * (m->v0[l->port] + vt[l->port] -
                                       (l->negative != 0xff ? m->v0[l->negative] + vt[l->negative] : 0.0f));
            s->dq[i] = l->seed[0] * (full_exp(v * l->seed[1], 80.0f) - 1.0f) - l->q0;
        } else
            s->dq[i] = 1000.0f * (current[l->port] - (l->opposite != 0xff ? current[l->opposite] : 0.0f));
    }
}

/* One sample on one plan, with n its laws (a constant once inlined, so its loops unroll); 0 when an op-amp folded in
 * on its linear piece leaves it, before anything is committed. */
static inline __attribute__((always_inline)) unsigned plan_solve(const struct PlanModel *m, struct PlanState *s, float input,
                                                                 const unsigned n)
{
    const unsigned states = m->states, at_amps = 2u + states, at_dq = at_amps + m->amps, at_reverse = at_dq + n;
    float *z = s->z, sense[2 * PLAN_MAX_LAWS], probe[FULL_MAX_AMPS + PLAN_MAX_LAWS + PLAN_MAX_PORTS], next[FULL_MAX_STATES + 1];
    float drive[PLAN_MAX_LAWS], raw[PLAN_MAX_LAWS], correction[PLAN_MAX_LAWS], slope[PLAN_MAX_LAWS];
    float low[PLAN_MAX_LAWS], high[PLAN_MAX_LAWS], matrix[PLAN_MAX_LAWS][FULL_MAX_CURRENTS], step[PLAN_MAX_LAWS];
    unsigned missed = 0;
    z[1] = input;
    for (unsigned a = 0; a < m->amps; ++a) z[at_amps + a] = s->pole[a];
    PLAN_ROWS(m, sense, 2 * n, at_dq, z, sense);
    for (unsigned i = 0; i < n; ++i) {
        const struct PlanLaw *l = &m->law[i];
        drive[i] = sense[i];
        if (l->kind != PLAN_POLE) continue;
        const unsigned a = l->amp;
        const float prev = m->pole0[a] + s->pole[a];
        low[i] = m->rail[2 * a];
        high[i] = m->rail[2 * a + 1];
        if (m->slew[a] > 0.0f) {
            low[i] = plan_clamp(prev - m->slew[a], low[i], high[i]);
            high[i] = plan_clamp(prev + m->slew[a], low[i], high[i]);
        }
    }

    /* Corrections as the engine's: stop when no law moves by more than 1e-7 of its unit (or a float step of its
     * value), damp steps to what the remaining corrections can cover, at most 8 (+4 for a contracting transistor). */
    float error = 0.0f;
    for (unsigned it = 0;; ++it) {
        const float previous = error;
        error = 0.0f;
        unsigned converged = 1;
        for (unsigned i = 0; i < n; ++i) {
            const struct PlanLaw *l = &m->law[i];
            const float *row = &m->mutual[i * n];
            float x = full_dot(row, s->dq, n);
            raw[i] = x;
            float y, g;
            if (l->kind == PLAN_POLE) {
                const float q0 = l->q0, gain = 1.0f / (1.0f + l->resistance);
                const float abs_x = l->rest + drive[i] + x, yy = abs_x * gain;
                y = (yy < low[i] ? low[i] : yy > high[i] ? high[i] : yy) - q0;
                g = yy > low[i] && yy < high[i] ? gain : 0.0f;
                raw[i] = abs_x;
            } else if (l->kind == PLAN_FET) {
                const float *gate = &m->gate[i * n];
                const float vds = l->rest + drive[i] + x - l->resistance * (l->q0 + s->dq[i]);
                const float vgs = m->gate0[i] + sense[n + i] + full_dot(gate, s->dq, n);
                float v[3] = {vds, vgs, 0.0f}, id[2], gg[2][3];
                full_law(&m->fet[i], v, v, (const struct FullState *)0, id, gg);
                y = 1000.0f * (id[0] - l->fet[2] - l->fet[0] * vds - l->fet[1] * vgs) - l->q0;
                const float dds = 1000.0f * (gg[0][0] - l->fet[0]), dgs = 1000.0f * (gg[0][1] - l->fet[1]);
                for (unsigned j = 0; j < n; ++j)
                    matrix[i][j] = (i == j ? 1.0f : 0.0f) - dds * (j == i ? -l->resistance : row[j]) - dgs * gate[j];
                correction[i] = y - s->dq[i];
                slope[i] = 1.0f;
                const float c = fabsf(correction[i]);
                error = c > error ? c : error;
                converged &= c <= 1e-7f + 2.4e-7f * fabsf(l->q0 + s->dq[i]);
                continue;
            } else {
                unsigned outside = 0;
                y = plan_table(l, l->rest + drive[i] + x, &g, &outside);
                missed |= outside;
            }
            correction[i] = y - s->dq[i];
            slope[i] = g;
            const float c = fabsf(correction[i]);
            error = c > error ? c : error;
            converged &= c <= 1e-7f + 2.4e-7f * fabsf(l->q0 + s->dq[i]);
        }
        if (converged) break;
        if (!s->budget) { missed = 1; break; }
        --s->budget;
        ++s->corrections;
        if (it >= PLAN_CORRECTIONS) {
            if (it == PLAN_CORRECTIONS + PLAN_BJT_CORRECTIONS || error >= 0.8f * previous) { missed = 1; break; }
            if (it == PLAN_CORRECTIONS) {
                unsigned worst = 0;
                for (unsigned i = 1; i < n; ++i)
                    if (fabsf(correction[i]) > fabsf(correction[worst])) worst = i;
                if (m->law[worst].kind != PLAN_BJT) { missed = 1; break; }
            }
        }
        /* (I - diag(slope) mutual) step = diag(slope) mutual correction; a FET row carries its own Jacobian, and a
         * law with no slope keeps its identity row, so its step is nil, as the engine's packed active set has it. */
        for (unsigned i = 0; i < n; ++i) {
            const struct PlanLaw *l = &m->law[i];
            const float *row = &m->mutual[i * n];
            if (l->kind == PLAN_FET) {
                step[i] = correction[i] - full_dot(matrix[i], correction, n);
                continue;
            }
            step[i] = slope[i] * full_dot(row, correction, n);
            for (unsigned j = 0; j < n; ++j) matrix[i][j] = (i == j ? 1.0f : 0.0f) - slope[i] * row[j];
        }
        full_solve(matrix, step, n);
        for (unsigned i = 0; i < n; ++i) correction[i] += step[i];
        float fraction = 1.0f;
        for (unsigned i = 0; i < n; ++i) {
            const struct PlanLaw *l = &m->law[i];
            if (l->kind != PLAN_POLE) continue;
            const float dz = full_dot(&m->mutual[i * n], correction, n), gain = 1.0f + l->resistance;
            const float lo = low[i] * gain, hi = high[i] * gain, x = raw[i];
            if ((x < lo && x + dz > hi) || (x > hi && x + dz < lo)) {
                const float f = (0.5f * (lo + hi) - x) / dz;
                fraction = f < fraction ? f : fraction;
            }
        }
        const float remaining = it < PLAN_CORRECTIONS - 1 ? (float)(PLAN_CORRECTIONS - it) : 1.0f;
        for (unsigned j = 0; j < n; ++j) {
            const float d = fraction * correction[j];
            float limit = 8.0f;
            if (m->law[j].diode && fabsf(d) > limit * remaining) {
                const float wide = fabsf(d) / remaining;
                limit = wide < 8.0f * PLAN_CORRECTIONS ? wide : 8.0f * PLAN_CORRECTIONS;
            }
            s->dq[j] += d < -limit ? -limit : d > limit ? limit : d;
        }
    }

    for (unsigned j = 0; j < n; ++j) z[at_dq + j] = s->dq[j];
    PLAN_ROWS(m, probe, m->linear_poles + m->opposite + 2u * m->buffers, at_reverse, z, probe);
    float demand[FULL_MAX_AMPS];
    for (unsigned e = 0; e < m->linear_poles; ++e) {
        const struct PlanPole *p = &m->linear_pole[e];
        const float previous = m->pole0[p->amp] + s->pole[p->amp];
        demand[e] = p->source * (m->v0[p->port + 1] - m->v0[p->port + 2] + probe[e]) + p->history * previous;
        const float slew = m->slew[p->amp];
        if ((demand[e] < m->rail[2 * p->amp] || demand[e] > m->rail[2 * p->amp + 1] ||
             (slew > 0.0f && fabsf(demand[e] - previous) > slew)) &&
            m->railed)
            return 0;
    }
    /* A buffer transistor linearised at rest holds while its base stays within 12 mV and it stays out of saturation;
     * past that the engine declines to its full solve, which the pedal does not have: it counts a miss. */
    for (unsigned e = 0; e < m->buffers; ++e) {
        const float *b = &probe[m->linear_poles + m->opposite + 2u * e];
        missed |= fabsf(b[0]) > 0.012f || m->buffer[2 * e] * b[1] > m->buffer[2 * e + 1];
    }
    for (unsigned e = 0; e < m->opposite; ++e) {
        /* The diode opposite a tabulated one, at its own exact law (the engine's DiodeModel::eval). */
        const float u = m->reverse_v0[e] - probe[m->linear_poles + e];
        float i, g[2][2];
        full_device_currents(&m->reverse_law[e], &u, &i, g);
        z[at_reverse + e] = i - m->reverse_i0[e];
    }
    s->misses += missed;
    PLAN_ROWS(m, next, states + 1, at_reverse + m->opposite, z, next);
    s->output = next[states];
    for (unsigned j = 0; j < states; ++j) z[2 + j] = next[j];
    for (unsigned i = 0; i < n; ++i)
        if (m->law[i].kind == PLAN_POLE) s->pole[m->law[i].amp] = m->law[i].q0 + s->dq[i] - m->pole0[m->law[i].amp];
    for (unsigned e = 0; e < m->linear_poles; ++e) s->pole[m->linear_pole[e].amp] = demand[e] - m->pole0[m->linear_pole[e].amp];
    return 1;
}

/* Input and output in volts. As the engine, a plan whose folded op-amp leaves its linear piece swaps to the railed
 * plan for good, started from the last accepted sample. */
static float plan_step(const struct PlanModel *m, struct PlanState *s, float input)
{
    if (!s->railed) {
        if (plan_solve(m, s, input, PLAN_PRIMARY_LAWS)) return s->output;
        s->railed = 1;
        plan_seed(m, m->railed, s);
    }
    plan_solve(m->railed, s, input, PLAN_RAILED_LAWS);
    return s->output;
}

#endif
