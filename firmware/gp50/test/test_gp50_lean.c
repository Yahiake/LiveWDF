#include "../audio/lean_looper.h"
#include "../audio/lean_tuner.h"
#include "../ui/lean_input.h"
#include "../ui/lean_models.h"
#include "../audio/lean_metronome.c"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

static uint32_t loop_words[882048 / 4];
#define loop_mem ((uint8_t *)loop_words)
#define PI 3.14159265358979
static lean_looper L;

static void run(unsigned blocks, float f, float amp, float *capture)
{
    static double phase;
    float io[64];
    for (unsigned b = 0; b < blocks; b++) {
        for (unsigned n = 0; n < 64; n++) { io[n] = amp * (float)sin(phase); phase += 2.0 * PI * f / 44100.0; }
        lean_looper_process(&L, io);
        if (capture) memcpy(capture + 64u * b, io, sizeof io);
    }
}

static double rms_diff(const float *a, const float *b, unsigned n)
{
    double e = 0.0, s = 0.0;
    for (unsigned i = 0; i < n; i++) { e += (a[i] - b[i]) * (a[i] - b[i]); s += b[i] * b[i]; }
    return 10.0 * log10(e / (s > 0.0 ? s : 1e-30) + 1e-30);
}

static void press(int cmd) { lean_looper_command(&L, cmd); lean_looper_command(&L, LEAN_LOOP_COMMIT); }

static void test_looper_transitions(void)
{
    lean_looper_init(&L, loop_mem, sizeof loop_words);
    CHECK(lean_looper_seconds(L.cap) > 20.0f);                  /* longer than stock */
    lean_looper_command(&L, LEAN_LOOP_A_PRESS);
    CHECK(L.state == LEAN_LOOP_RECORDING);
    lean_looper_command(&L, LEAN_LOOP_CANCEL);
    CHECK(L.state == LEAN_LOOP_EMPTY);
    press(LEAN_LOOP_A_PRESS);
    run(100, 220.0f, 0.5f, 0);
    lean_looper_command(&L, LEAN_LOOP_A_PRESS);
    CHECK(L.state == LEAN_LOOP_PLAYING && L.len == 25);
    lean_looper_command(&L, LEAN_LOOP_CANCEL);
    CHECK(L.state == LEAN_LOOP_RECORDING && L.len == 0);
    run(100, 220.0f, 0.5f, 0);
    press(LEAN_LOOP_A_PRESS);
    CHECK(L.state == LEAN_LOOP_PLAYING && L.len == 50);
    run(4, 0, 0, 0);
    CHECK(!L.closing && L.layered);
    lean_looper_command(&L, LEAN_LOOP_A_PRESS);
    CHECK(L.state == LEAN_LOOP_OVERDUB && L.pending);
    lean_looper_command(&L, LEAN_LOOP_CANCEL);
    CHECK(L.state == LEAN_LOOP_PLAYING && L.ring_head == L.ring_tail);
    press(LEAN_LOOP_A_PRESS);
    lean_looper_command(&L, LEAN_LOOP_A_RELEASE);
    CHECK(L.state == LEAN_LOOP_OVERDUB && !L.pending);
    lean_looper_command(&L, LEAN_LOOP_A_PRESS);
    CHECK(L.state == LEAN_LOOP_PLAYING);
    lean_looper_command(&L, LEAN_LOOP_CANCEL);
    CHECK(L.state == LEAN_LOOP_OVERDUB);
    lean_looper_command(&L, LEAN_LOOP_B_PRESS);
    CHECK(L.state == LEAN_LOOP_PLAYING);
    lean_looper_command(&L, LEAN_LOOP_CANCEL);
    CHECK(L.state == LEAN_LOOP_OVERDUB);
    lean_looper_command(&L, LEAN_LOOP_A_HOLD);
    CHECK(L.state == LEAN_LOOP_STOPPED);
    run(10, 0, 0, 0);
    lean_looper_command(&L, LEAN_LOOP_A_PRESS);
    CHECK(L.state == LEAN_LOOP_PLAYING && L.pos == 0);
    lean_looper_command(&L, LEAN_LOOP_CANCEL);
    CHECK(L.state == LEAN_LOOP_STOPPED);
    press(LEAN_LOOP_A_PRESS);
    lean_looper_command(&L, LEAN_LOOP_B_HOLD);
    CHECK(L.state == LEAN_LOOP_EMPTY && L.len == 0 && !L.has_layer);

    press(LEAN_LOOP_A_PRESS);
    run(48, 220.0f, 0.5f, 0);
    lean_looper_command(&L, LEAN_LOOP_A_HOLD);                   /* stop while recording keeps the loop */
    CHECK(L.state == LEAN_LOOP_STOPPED && L.len == 12 && L.seam_due);
}

static void test_looper_audio(void)
{
    enum { LEN = 3448 };                                        /* 5 s */
    static float base[64 * LEN], both[64 * LEN], undone[64 * LEN], redone[64 * LEN], clip[64 * LEN];
    lean_looper_init(&L, loop_mem, sizeof loop_words);
    press(LEAN_LOOP_A_PRESS);
    run(LEN, 220.0f, 0.4f, 0);
    press(LEAN_LOOP_A_PRESS);
    run(LEN - 1, 0, 0, 0);
    run(LEN, 0, 0, base);                                        /* the loop alone, from block 1 */

    float d, worst = 0.0f;
    for (unsigned i = 64u * (LEN - 2u); i < 64u * LEN + 128u; i++) {   /* across the seam, wrapped */
        float a = base[i % (64u * LEN)], b = base[(i + 1u) % (64u * LEN)];
        d = fabsf(a - b);
        if (d > worst) worst = d;
    }
    CHECK(worst < 0.03f);                                        /* a sine step is 0.0125 here; a click is ~0.5 */

    lean_looper_command(&L, LEAN_LOOP_A_PRESS);                  /* overdub a fifth over one lap */
    lean_looper_command(&L, LEAN_LOOP_COMMIT);
    run(20, 330.0f, 0.4f, 0);
    lean_looper_command(&L, LEAN_LOOP_A_RELEASE);
    run(LEN - 20, 330.0f, 0.4f, 0);
    press(LEAN_LOOP_A_PRESS);
    CHECK(L.state == LEAN_LOOP_PLAYING && lean_looper_can_undo(&L));
    run(LEN, 0, 0, both);
    CHECK(rms_diff(both, base, 64u * LEN) > -3.0);
    press(LEAN_LOOP_B_PRESS);                                    /* undo */
    run(LEN, 0, 0, undone);
    CHECK(!memcmp(undone + 1280, base + 1280, sizeof(float) * (64u * LEN - 1280u)));
    press(LEAN_LOOP_B_PRESS);                                    /* redo */
    run(LEN, 0, 0, redone);
    CHECK(!memcmp(redone + 1280, both + 1280, sizeof(float) * (64u * LEN - 1280u)));

    lean_looper_command(&L, LEAN_LOOP_A_PRESS);                  /* held: the new overdub is dropped, the loop stops */
    lean_looper_command(&L, LEAN_LOOP_COMMIT);
    run(690, 440.0f, 0.4f, 0);
    lean_looper_command(&L, LEAN_LOOP_A_HOLD);
    lean_looper_command(&L, LEAN_LOOP_A_RELEASE);
    CHECK(L.state == LEAN_LOOP_STOPPED && L.ring_head == L.ring_tail && !L.dub_open);
    press(LEAN_LOOP_A_PRESS);
    run(LEN - 1, 0, 0, 0);
    run(LEN, 0, 0, clip);
    CHECK(!memcmp(clip + 1280, both + 1280, sizeof(float) * (64u * LEN - 1280u)));
    press(LEAN_LOOP_B_PRESS);

    lean_looper_command(&L, LEAN_LOOP_A_PRESS);                  /* overdub after undo: the undone layer is gone */
    lean_looper_command(&L, LEAN_LOOP_COMMIT);
    lean_looper_command(&L, LEAN_LOOP_A_RELEASE);
    run(LEN, 0, 0, 0);
    press(LEAN_LOOP_A_PRESS);
    run(LEN, 0, 0, 0);
    press(LEAN_LOOP_B_PRESS);
    run(LEN, 0, 0, clip);
    CHECK(rms_diff(clip + 128, base + 128, 64u * (LEN - 2u)) < -40.0);

    lean_looper_command(&L, LEAN_LOOP_B_PRESS);                  /* a press that becomes the clear hold */
    lean_looper_command(&L, LEAN_LOOP_COMMIT);
    lean_looper_command(&L, LEAN_LOOP_B_HOLD);
    run(LEN, 0, 0, clip);
    float peak = 0.0f;
    for (unsigned i = 64u * 10u; i < 64u * LEN; i++) peak = fmaxf(peak, fabsf(clip[i]));
    CHECK(L.state == LEAN_LOOP_EMPTY && !L.undone && peak == 0.0f);
}

static double best_null(const float *loop, const float *in, unsigned n)   /* over the looper's delay */
{
    double best = 0.0;
    for (unsigned d = 0; d < 200u; d++) { double v = rms_diff(loop + d, in, n); best = v < best ? v : best; }
    return best;
}

static void test_looper_codec_round_trip(void)
{
    enum { LEN = 344 };
    static float in[64 * LEN], lap[64 * LEN];
    lean_looper_init(&L, loop_mem, sizeof loop_words);
    press(LEAN_LOOP_A_PRESS);
    run(LEN, 2500.0f, 0.3f, in);
    press(LEAN_LOOP_A_PRESS);
    run(LEN, 0, 0, lap);
    double once = best_null(lap + 640, in + 640, 64u * (LEN - 20u));
    CHECK(once < -25.0);                                         /* 4-bit DPCM: 27 dB on this tone */
    for (int d = 0; d < 10; d++) {                               /* ten overdubs of nothing: decode, mix, re-encode */
        press(LEAN_LOOP_A_PRESS);
        lean_looper_command(&L, LEAN_LOOP_A_RELEASE);
        run(LEN, 0, 0, 0);
        press(LEAN_LOOP_A_PRESS);
    }
    run(LEN, 0, 0, 0);
    run(LEN, 0, 0, lap);
    CHECK(best_null(lap + 640, in + 640, 64u * (LEN - 20u)) < once + 1.0);
}

static void test_looper_long_loop_has_no_undo(void)
{
    lean_looper_init(&L, loop_mem, sizeof loop_words);
    press(LEAN_LOOP_A_PRESS);
    run(4u * (L.half + 10u), 220.0f, 0.3f, 0);
    press(LEAN_LOOP_A_PRESS);
    run(4, 0, 0, 0);
    CHECK(!L.layered);
    press(LEAN_LOOP_A_PRESS);
    lean_looper_command(&L, LEAN_LOOP_A_RELEASE);
    run(100, 330.0f, 0.3f, 0);
    press(LEAN_LOOP_A_PRESS);
    press(LEAN_LOOP_B_PRESS);
    CHECK(!L.undone && !lean_looper_can_undo(&L));
}

const uint8_t lean_pack_data[1];                 /* the model data is not needed here (lean_pack.c points into it) */

static unsigned model(const char *name)
{
    for (unsigned m = 0; m < lean_model_count; m++) if (!strcmp(lean_model_table[m].name, name)) return m;
    return LEAN_NO_MODEL;
}

static void test_budget_refusal(void)
{
    int fits;
    for (unsigned n = 0; n < lean_factory_count; n++) CHECK((lean_budget_try(&lean_factory[n], LEAN_SLOTS, 0, &fits), fits));
    unsigned n = 0;
    while (n + 1u < lean_factory_count && strcmp(lean_factory[n].name, "JCM800")) n++;
    lean_patch p = lean_factory[n];                 /* JCM800 preamp, 4x12, delay */
    CHECK(model("JCM800") == p.slot[LEAN_AMP].model);
    CHECK(lean_patch_place(&p) >> LEAN_DELAY & 1u);  /* the plain Delay is placed like any device: in the run */
    lean_budget_try(&p, LEAN_AMP, model("Champ 5F1"), &fits);
    CHECK(fits);
}

/* a device switch's throws are one model on the picker, each throw resolving to its own Lite with an equal level */
static void test_switch_throws_are_one_model(void)
{
    CHECK(lean_switch_count >= 1);
    for (unsigned i = 0; i < lean_switch_count; i++) {
        const lean_switch *sw = &lean_switch_table[i];
        CHECK(sw->model < lean_model_count && sw->throws >= 2 && sw->throws < LEAN_KNOBS + 1u);
        CHECK(sw->knob < lean_model_table[sw->model].knobs);        /* the stepped knob is one of the row's knobs */
        for (unsigned t = 0; t < sw->throws; t++) {
            unsigned m = lean_throw_member(sw->model, t);
            CHECK(m < lean_model_count && (m == sw->model || lean_throw_of(m) != 0xFFu));
            CHECK(lean_model_table[m].kind == lean_model_table[sw->model].kind);
            CHECK(lean_switch_of(m) == sw);
        }
        CHECK(lean_throw_member(sw->model, sw->throws - 1u) == sw->member[sw->throws - 1u]);
    }
    const lean_switch *sw = 0;
    for (unsigned i = 0; i < lean_switch_count && !sw; i++)
        if (!strcmp(lean_model_table[lean_switch_table[i].model].name, "Neve 1073")) sw = &lean_switch_table[i];
    CHECK(sw && sw->throws == 7);
    unsigned first = lean_throw_member(sw->model, 0), last = lean_throw_member(sw->model, sw->throws - 1u);
    CHECK(first != last && lean_throw_of(first) == 0 && lean_throw_of(last) == 6);
    CHECK(lean_model_table[first].data != lean_model_table[last].data);   /* each throw plays its own blob */
    CHECK(fabsf(20.0f * log10f(lean_model_table[first].gain / lean_model_table[last].gain)) > 1.0f);
}

static void test_rectifier_red_treble_is_not_a_switch(void)
{
    unsigned red = model("Dual Rectifier Red 1");
    lean_slot s;
    lean_slot_set(&s, red);
    s.knob[1] = 153;
    const lean_switch *sw = lean_switch_of(red);
    CHECK(sw && sw->knob == 2);
    if (!sw) return;
    CHECK(!strcmp(lean_model_table[red].knob_name[2], "Red Treble"));
    CHECK(!lean_turn_switch(&s, 2, 1));
    CHECK(lean_turn_switch(&s, lean_switch_knob_of(sw, red), -1));
    CHECK(s.model != red && s.knob[1] == 153);
}

#define EV(press, a, b) LEAN_IN_EVENT(PEDAL_ON_##press, PEDAL_CTL_##a, PEDAL_CTL_##b)
enum {
    LEAN_FS_A_PRESS = EV(PRESS, FS_A, FS_A), LEAN_FS_B_PRESS = EV(PRESS, FS_B, FS_B),
    LEAN_FS_A_COMMIT = EV(SHORT, FS_A, FS_A), LEAN_FS_B_COMMIT = EV(SHORT, FS_B, FS_B),
    LEAN_FS_B_RELEASE = EV(RELEASE, FS_B, FS_B), LEAN_FS_B_HOLD = EV(LONG, FS_B, FS_B),
    LEAN_FS_CANCEL = EV(CANCEL, FS_A, FS_B), LEAN_FS_CHORD_HINT = EV(HINT, FS_A, FS_B),
    LEAN_FS_CHORD_SHORT = EV(SHORT, FS_A, FS_B), LEAN_FS_CHORD_LONG = EV(LONG, FS_A, FS_B)
};

static void test_footswitch_chords(void)
{
    lean_input f;
    int seq[16], n;
#define DRAIN() do { n = 0; for (int e; (e = lean_in_next(&f)) != LEAN_IN_NONE && n < 16;) seq[n++] = e; } while (0)
    memset(&f, 0, sizeof f);
    lean_in_edge(&f, 0, 1, 1000); lean_in_tick(&f, 1040); lean_in_edge(&f, 1, 1, 1045);
    lean_in_tick(&f, 1300); lean_in_edge(&f, 0, 0, 1350); lean_in_edge(&f, 1, 0, 1360);
    DRAIN();
    CHECK(n == 3 && seq[0] == LEAN_FS_A_PRESS && seq[1] == LEAN_FS_CANCEL && seq[2] == LEAN_FS_CHORD_SHORT);
    lean_in_edge(&f, 1, 1, 2000); lean_in_tick(&f, 2051); lean_in_edge(&f, 1, 0, 2120);
    DRAIN();
    CHECK(n == 3 && seq[0] == LEAN_FS_B_PRESS && seq[1] == LEAN_FS_B_COMMIT && seq[2] == LEAN_FS_B_RELEASE);
    lean_in_edge(&f, 0, 1, 3000); lean_in_tick(&f, 3060); lean_in_edge(&f, 1, 1, 3060);   /* too late: no chord */
    lean_in_edge(&f, 1, 0, 3100); lean_in_edge(&f, 0, 0, 3120);
    DRAIN();
    CHECK(n == 6 && seq[1] == LEAN_FS_A_COMMIT && seq[2] == LEAN_FS_B_PRESS);
    lean_in_edge(&f, 1, 1, 4000); lean_in_edge(&f, 0, 1, 4020);
    for (uint32_t t = 4030; t < 5200; t += 10) lean_in_tick(&f, t);
    lean_in_edge(&f, 0, 0, 5300); lean_in_edge(&f, 1, 0, 5310);
    DRAIN();
    CHECK(n == 4 && seq[1] == LEAN_FS_CANCEL && seq[2] == LEAN_FS_CHORD_HINT && seq[3] == LEAN_FS_CHORD_LONG);
    lean_in_edge(&f, 1, 1, 6000);
    for (uint32_t t = 6010; t < 7600; t += 10) lean_in_tick(&f, t);
    DRAIN();
    CHECK(n == 3 && seq[2] == LEAN_FS_B_HOLD);
    lean_in_edge(&f, PEDAL_CTL_GLOBAL, 1, 8000); lean_in_tick(&f, 8590); lean_in_edge(&f, PEDAL_CTL_GLOBAL, 0, 8599); DRAIN();
    CHECK(n == 3 && seq[1] == EV(SHORT, GLOBAL, GLOBAL));
    lean_in_edge(&f, PEDAL_CTL_GLOBAL, 1, 9000); lean_in_tick(&f, 9600); lean_in_edge(&f, PEDAL_CTL_GLOBAL, 0, 9600); DRAIN();
    CHECK(n == 3 && seq[1] == EV(LONG, GLOBAL, GLOBAL));
    lean_in_edge(&f, PEDAL_CTL_GLOBAL, 1, 10000); lean_in_edge(&f, PEDAL_CTL_SAVE, 1, 10010); lean_in_tick(&f, 10700);
    lean_in_edge(&f, PEDAL_CTL_SAVE, 0, 10800); lean_in_edge(&f, PEDAL_CTL_GLOBAL, 0, 10810); DRAIN(); CHECK(n == 0);
    lean_in_edge(&f, 0, 1, 11000); DRAIN(); lean_in_swallow(&f, 0); lean_in_edge(&f, 0, 0, 11020); DRAIN(); CHECK(n == 0);
}

/* hz after `seconds` of x: one more estimate than the smoother needs to settle */
static float tune(const float *x, unsigned samples)
{
    lean_tuner t;
    lean_tuner_init(&t);
    for (unsigned i = 0; i + 64u <= samples; i += 64u) lean_tuner_process(&t, x + i, 64u);
    return t.hz;
}

static float cents_off(float hz, float want) { return 1200.0f * log2f(hz / want); }

static void test_tuner_synthetic(void)
{
    static float x[44100];
    const float notes[] = { 30.87f, 41.20f, 55.0f, 82.41f, 110.0f, 146.83f, 196.0f, 246.94f, 329.63f, 659.26f, 1318.5f };
    float worst = 0.0f;
    for (unsigned k = 0; k < sizeof notes / sizeof *notes; k++)
        for (int detune = -7; detune <= 7; detune += 7)
            for (int pluck = 0; pluck < 2; pluck++) {
                float f = notes[k] * exp2f((float)detune / 1200.0f);
                for (unsigned i = 0; i < 44100u; i++) {
                    double ph = 2.0 * PI * f * i / 44100.0, v = 0.0;
                    if (pluck) for (int h = 1; h <= 12; h++) v += sin(h * ph + h) * exp(-0.3 * h - i * h / 44100.0) / h;
                    else v = sin(ph);
                    x[i] = (float)(0.3 * v);
                }
                float c = fabsf(cents_off(tune(x, 44100u), f));
                if (!(c <= worst)) worst = c;
                if (!(c <= 1.0f)) printf("  tuner %.2f Hz %s: %.2f cents off\n", f, pluck ? "pluck" : "sine", c);
            }
    printf("tuner synthetic: worst %.3f cents\n", worst);
    CHECK(worst <= 1.0f);
    memset(x, 0, sizeof x);
    CHECK(tune(x, 44100u) == 0.0f);
}

static float *read_wav16(const char *path, unsigned *frames)
{
    FILE *f = fopen(path, "rb");
    uint8_t h[12], c[8];
    float *x = 0;
    if (!f || fread(h, 1, 12, f) != 12) { if (f) fclose(f); return 0; }
    while (fread(c, 1, 8, f) == 8) {
        uint32_t n = c[4] | c[5] << 8 | c[6] << 16 | (uint32_t)c[7] << 24;
        if (memcmp(c, "data", 4)) { fseek(f, (long)(n + (n & 1u)), SEEK_CUR); continue; }
        int16_t *s = malloc(n);
        *frames = (unsigned)fread(s, 2, n / 2u, f);
        x = malloc(*frames * sizeof *x);
        for (unsigned i = 0; i < *frames; i++) x[i] = s[i] / 32768.0f;
        free(s);
        break;
    }
    fclose(f);
    return x;
}

static void test_tuner_di(const char *path)
{
    /* held notes in the Strat DI: the tuner's estimate number, and the median of the 1st..3rd harmonics' peaks in a
     * zero-padded FFT of the three frames that estimate is smoothed over (numpy, offline) */
    static const struct { uint32_t estimate; float hz; } notes[] = { { 98, 593.47f }, { 126, 593.21f }, { 176, 295.34f },
                                                                     { 196, 293.63f } };
    static lean_tuner t;
    unsigned frames = 0, k = 0;
    float *x = read_wav16(path, &frames);
    CHECK(x != 0);
    if (!x) return;
    lean_tuner_init(&t);
    for (unsigned i = 0; i + 64u <= frames && k < sizeof notes / sizeof *notes; i += 64u) {
        lean_tuner_process(&t, x + i, 64u);
        if (t.estimates != notes[k].estimate) continue;
        float c = cents_off(t.hz, notes[k].hz);
        printf("tuner DI estimate %u: %.2f Hz, reference %.2f Hz, %.2f cents\n", (unsigned)t.estimates, t.hz, notes[k].hz, c);
        CHECK(fabsf(c) <= 3.0f);
        k++;
    }
    CHECK(k == sizeof notes / sizeof *notes);
    free(x);
}

static void test_metronome_onsets_exact(void)
{
    static float l[32], r[32];
    lean_metro m = { .bpm10 = 1333u };
    unsigned k = 0, quiet = 1;
    lean_metro_set(&m, 1u | 3u << 1 | 100u << 8);
    for (uint64_t at = 0; k < 200u; at += 32u) {
        memset(l, 0, sizeof l);
        lean_metro_process(&m, l, r, 32u);
        for (unsigned n = 0; n < 32u; n++, quiet = l[n - 1u] == 0.0f)
            if (l[n] != 0.0f && quiet) {
                CHECK(at + n == ((uint64_t)k * METRO_BEAT + 1332u) / 1333u);
                CHECK(fabsf(l[n]) > (k % 3u ? 0.04f : 0.14f) && fabsf(l[n]) < (k % 3u ? 0.05f : 0.15f));
                k++;
            }
    }
}

int main(int argc, char **argv)
{
    test_looper_transitions();
    test_looper_audio();
    test_looper_codec_round_trip();
    test_looper_long_loop_has_no_undo();
    test_budget_refusal();
    test_switch_throws_are_one_model();
    test_rectifier_red_treble_is_not_a_switch();
    test_footswitch_chords();
    test_tuner_synthetic();
    test_metronome_onsets_exact();
    if (argc > 1) test_tuner_di(argv[1]);
    printf(failures ? "%d failures\n" : "all passed\n", failures);
    return failures != 0;
}
