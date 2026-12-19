#include "lean_input.h"

static void emit(lean_input *f, unsigned press, unsigned controls)
{
    f->q[f->head++ & 15u] = (uint16_t)(press << 8 | controls);
}

static unsigned one(unsigned c) { return LEAN_IN_EVENT(0u, c, c); }

int lean_in_next(lean_input *f)
{
    while (f->tail != f->head) {
        unsigned e = f->q[f->tail++ & 15u];
        if (!(f->swallow & (1u << (e & 15u) | 1u << (e >> 4 & 15u)))) return (int)e;
    }
    for (unsigned c = 0; c < PEDAL_CONTROLS; c++)
        if (!(f->down & (1u << c | pedal_partners[c]))) f->swallow &= (uint16_t)~(1u << c);
    return LEAN_IN_NONE;
}

void lean_in_swallow(lean_input *f, unsigned control)
{
    f->swallow |= (uint16_t)(1u << control | pedal_partners[control]);
}

static void commit(lean_input *f)
{
    emit(f, PEDAL_ON_SHORT, one(f->pending - 1u));
    f->pending = 0;
}

void lean_in_edge(lean_input *f, unsigned c, int down, uint32_t ms)
{
    unsigned bit = 1u << c, partners = pedal_partners[c], p = f->pending - 1u;
    if (!down == !(f->down & bit)) return;
    f->down ^= (uint16_t)bit;
    if (down) {
        f->t_down[c] = ms;
        f->held &= (uint16_t)~bit;
        if ((f->down & PEDAL_POWER) == PEDAL_POWER) f->swallow |= PEDAL_POWER;
        if (partners && f->chord) return;
        if (f->pending && partners >> p & 1u && f->down >> p & 1u && ms - f->t_down[p] <= LEAN_IN_CHORD_MS) {
            f->pending = 0;
            f->chord = (uint16_t)(p < c ? LEAN_IN_EVENT(0u, p, c) : LEAN_IN_EVENT(0u, c, p));
            f->hinted = f->long_fired = 0;
            f->t_chord = ms;
            emit(f, PEDAL_ON_CANCEL, f->chord);
            return;
        }
        if (partners && f->pending) commit(f);
        if (partners) f->pending = (uint8_t)(c + 1u);
        emit(f, PEDAL_ON_PRESS, one(c));
        return;
    }
    if (partners && f->chord) {
        unsigned other = (f->chord & 15u) == c ? f->chord >> 4 & 15u : f->chord & 15u;
        if (f->down >> other & 1u) {
            if (f->hinted && !f->long_fired) emit(f, PEDAL_ON_HINT_END, f->chord);
            return;
        }
        if (!f->long_fired && ms - f->t_chord < LEAN_IN_SHORT_MS) emit(f, PEDAL_ON_SHORT, f->chord);
        f->chord = 0;
        return;
    }
    if (f->pending == c + 1u) commit(f);
    else if (!partners && !(f->held & bit)) emit(f, PEDAL_ON_SHORT, one(c));
    emit(f, PEDAL_ON_RELEASE, one(c));
}

void lean_in_tick(lean_input *f, uint32_t ms)
{
    unsigned in_chord = f->chord ? 1u << (f->chord & 15u) | 1u << (f->chord >> 4 & 15u) : 0;
    if (f->pending && ms - f->t_down[f->pending - 1u] > LEAN_IN_CHORD_MS) commit(f);
    if (in_chord && (f->down & in_chord) == in_chord) {
        if (!f->hinted && ms - f->t_chord >= LEAN_IN_HINT_MS) { f->hinted = 1; emit(f, PEDAL_ON_HINT, f->chord); }
        if (!f->long_fired && ms - f->t_chord >= LEAN_IN_LONG_MS) { f->long_fired = 1; emit(f, PEDAL_ON_LONG, f->chord); }
    }
    for (unsigned c = 0; c < PEDAL_CONTROLS; c++)
        if ((f->down & ~in_chord) >> c & 1u && pedal_long_ms[c] && !(f->held >> c & 1u) && ms - f->t_down[c] >= pedal_long_ms[c]) {
            f->held |= (uint16_t)(1u << c);
            emit(f, PEDAL_ON_LONG, one(c));
        }
}
