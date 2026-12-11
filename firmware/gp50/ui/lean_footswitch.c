#include "lean_footswitch.h"

static void emit(lean_fs *f, int e)
{
    f->q[f->head++ & 15u] = (uint8_t)e;
}

int lean_fs_next(lean_fs *f)
{
    return f->tail == f->head ? LEAN_FS_NONE : f->q[f->tail++ & 15u];
}

static void commit(lean_fs *f)
{
    emit(f, f->pending == 1 ? LEAN_FS_A_COMMIT : LEAN_FS_B_COMMIT);
    f->pending = 0;
}

void lean_fs_edge(lean_fs *f, unsigned sw, int down, uint32_t ms)
{
    unsigned other = sw ^ 1u;
    if (!down == !f->down[sw]) return;
    f->down[sw] = (uint8_t)!!down;
    if (down) {
        f->t_down[sw] = ms;
        f->held[sw] = 0;
        if (f->chord) return;
        if (f->down[other] && f->pending == other + 1u && ms - f->t_down[other] <= LEAN_FS_CHORD_MS) {
            f->pending = 0;
            f->chord = 1;
            f->hinted = f->long_fired = 0;
            f->t_chord = ms;
            emit(f, LEAN_FS_CANCEL);
            return;
        }
        if (f->pending) commit(f);
        f->pending = (uint8_t)(sw + 1u);
        emit(f, sw ? LEAN_FS_B_PRESS : LEAN_FS_A_PRESS);
        return;
    }
    if (f->chord) {
        if (f->down[other]) return;
        if (!f->long_fired && ms - f->t_chord < LEAN_FS_SHORT_MS) emit(f, LEAN_FS_CHORD_SHORT);
        f->chord = 0;
        return;
    }
    if (f->pending == sw + 1u) commit(f);
    emit(f, sw ? LEAN_FS_B_RELEASE : LEAN_FS_A_RELEASE);
}

void lean_fs_tick(lean_fs *f, uint32_t ms)
{
    if (f->pending && ms - f->t_down[f->pending - 1u] > LEAN_FS_CHORD_MS) commit(f);
    if (f->chord) {
        if (!f->down[0] || !f->down[1]) return;
        if (!f->hinted && ms - f->t_chord >= LEAN_FS_HINT_MS) { f->hinted = 1; emit(f, LEAN_FS_CHORD_HINT); }
        if (!f->long_fired && ms - f->t_chord >= LEAN_FS_LONG_MS) { f->long_fired = 1; emit(f, LEAN_FS_CHORD_LONG); }
        return;
    }
    for (unsigned sw = 0; sw < 2; sw++)
        if (f->down[sw] && !f->held[sw] && ms - f->t_down[sw] >= (sw ? LEAN_FS_HOLD_B_MS : LEAN_FS_HOLD_A_MS)) {
            f->held[sw] = 1;
            emit(f, sw ? LEAN_FS_B_HOLD : LEAN_FS_A_HOLD);
        }
}
