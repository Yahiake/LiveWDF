#include "lean_footswitch.h"

static void emit(lean_fs *f, unsigned press, unsigned controls)
{
    f->q[f->head++ & 15u] = (uint16_t)(press << 8 | controls);
}

static unsigned one(unsigned c) { return LEAN_FS_EVENT(0u, c, c); }

static unsigned chord_of(unsigned a, unsigned b)                     /* a chord row's controls, 0: none */
{
    for (const struct pedal_row *r = pedal_map; r < pedal_map + sizeof pedal_map / sizeof *pedal_map; r++)
        if (r->control != r->control2 && ((r->control == a && r->control2 == b) || (r->control == b && r->control2 == a)))
            return LEAN_FS_EVENT(0u, r->control, r->control2);
    return 0;
}

static unsigned partners(unsigned c)
{
    unsigned m = 0;
    for (unsigned o = 0; o < PEDAL_CONTROLS; o++) m |= (chord_of(c, o) != 0) << o;
    return m;
}

int lean_fs_next(lean_fs *f)
{
    while (f->tail != f->head) {
        unsigned e = f->q[f->tail++ & 15u];
        if (!(f->swallow & (1u << (e & 15u) | 1u << (e >> 4 & 15u)))) return (int)e;
    }
    if (!(f->down & f->swallow)) f->swallow = 0;
    return LEAN_FS_NONE;
}

void lean_fs_swallow(lean_fs *f, unsigned control)
{
    f->swallow |= (uint16_t)(1u << control | partners(control));
}

static void commit(lean_fs *f)
{
    emit(f, PEDAL_ON_SHORT, one(f->pending - 1u));
    f->pending = 0;
}

void lean_fs_edge(lean_fs *f, unsigned c, int down, uint32_t ms)
{
    unsigned bit = 1u << c, partner = partners(c);
    if (!down == !(f->down & bit)) return;
    f->down ^= (uint16_t)bit;
    if (down) {
        f->t_down[c] = ms;
        f->held &= (uint16_t)~bit;
        if ((f->down & PEDAL_POWER) == PEDAL_POWER) f->swallow |= PEDAL_POWER;
        if (partner && f->chord) return;
        unsigned p = f->pending ? chord_of(f->pending - 1u, c) : 0;
        if (p && f->down >> (f->pending - 1u) & 1u && ms - f->t_down[f->pending - 1u] <= LEAN_FS_CHORD_MS) {
            f->pending = 0;
            f->chord = (uint16_t)p;
            f->hinted = f->long_fired = 0;
            f->t_chord = ms;
            emit(f, PEDAL_ON_CANCEL, p);
            return;
        }
        if (partner && f->pending) commit(f);
        if (partner) f->pending = (uint8_t)(c + 1u);
        emit(f, PEDAL_ON_PRESS, one(c));
        return;
    }
    if (partner && f->chord) {
        unsigned other = (f->chord & 15u) == c ? f->chord >> 4 & 15u : f->chord & 15u;
        if (f->down >> other & 1u) {
            if (f->hinted && !f->long_fired) emit(f, PEDAL_ON_RELEASE, f->chord);   /* the hint goes */
            return;
        }
        if (!f->long_fired && ms - f->t_chord < LEAN_FS_SHORT_MS) emit(f, PEDAL_ON_SHORT, f->chord);
        f->chord = 0;
        return;
    }
    if (f->pending == c + 1u) commit(f);
    else if (!partner && !(f->held & bit)) emit(f, PEDAL_ON_SHORT, one(c));
    emit(f, PEDAL_ON_RELEASE, one(c));
}

void lean_fs_tick(lean_fs *f, uint32_t ms)
{
    unsigned in_chord = f->chord ? 1u << (f->chord & 15u) | 1u << (f->chord >> 4 & 15u) : 0;
    if (f->pending && ms - f->t_down[f->pending - 1u] > LEAN_FS_CHORD_MS) commit(f);
    if (in_chord && (f->down & in_chord) == in_chord) {
        if (!f->hinted && ms - f->t_chord >= LEAN_FS_HINT_MS) { f->hinted = 1; emit(f, PEDAL_ON_HINT, f->chord); }
        if (!f->long_fired && ms - f->t_chord >= LEAN_FS_LONG_MS) { f->long_fired = 1; emit(f, PEDAL_ON_LONG, f->chord); }
    }
    for (unsigned c = 0; c < PEDAL_CONTROLS; c++)
        if ((f->down & ~in_chord) >> c & 1u && pedal_long_ms[c] && !(f->held >> c & 1u) && ms - f->t_down[c] >= pedal_long_ms[c]) {
            f->held |= (uint16_t)(1u << c);
            emit(f, PEDAL_ON_LONG, one(c));
        }
}
