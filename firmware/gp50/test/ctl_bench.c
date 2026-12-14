/* Control-CPU cost bench (build.py --bench ctl): each kernel with interrupts off, timed with the cycle counter (PFMC0)
 * and counted in completed instructions (PFMC1, SEL1 = 1), logged and served at 0x3A0 + 4k (hw.py ctl): the cycles per
 * instruction of the Lite player there are what the packer's control-CPU costs assume. In the Andes simulator
 * (-DCTL_BENCH_MAIN) the counters count instructions: any model in the DSP's rig code on a DI (test/rig_emu.py --ctl). */
#include <stdint.h>
#include <string.h>
#include <nds32_intrinsic.h>
#include <nds32_transform_math.h>
#include "../embedded/lite_player.h"

#define CB_TAPS 1024
#define CB_PART 64u                     /* cab: 4096 taps, uniform partitions of a 64-sample block (Wefers 2015) */
static float cb_fx[CB_TAPS + 64], cb_fh[CB_TAPS], cb_fy[64];
static int32_t cb_qx[CB_TAPS + 64], cb_qy[64];
static int16_t cb_qh[CB_TAPS];
static double cb_dx[128], cb_dh[64], cb_dy[64];
static float cb_spec[4096 / CB_PART][2 * CB_PART], cb_fdl[4096 / CB_PART][2 * CB_PART] __attribute__((aligned(8))), cb_acc[2 * CB_PART], cb_tl[2 * CB_PART];

static void cb_fir_f(void)
{
    for (int n = 0; n < 64; n++) {
        const float *x = cb_fx + n;
        float s0 = 0, s1 = 0;
        for (int i = 0; i < CB_TAPS; i += 2) s0 += cb_fh[i] * x[i], s1 += cb_fh[i + 1] * x[i + 1];
        cb_fy[n] = s0 + s1;
    }
}

static void cb_fir_q(void)
{
    for (int n = 0; n < 64; n++) {
        const int32_t *x = cb_qx + n;
        int32_t s = 0;
        for (int i = 0; i < CB_TAPS; i++) s = __nds32__kmmawb(s, x[i], cb_qh[i]);
        cb_qy[n] = s;
    }
}

static void cb_fir_d(void)
{
    for (int n = 0; n < 64; n++) {
        const double *x = cb_dx + n;
        double s = 0;
        for (int i = 0; i < 64; i++) s += cb_dh[i] * x[i];
        cb_dy[n] = s;
    }
}

static void cb_cab(unsigned parts)
{
    static unsigned head;
    memmove(cb_tl, cb_tl + CB_PART, CB_PART * sizeof *cb_tl);
    memcpy(cb_tl + CB_PART, cb_fx, CB_PART * sizeof *cb_tl);
    head = head ? head - 1u : parts - 1u;
    memcpy(cb_fdl[head], cb_tl, sizeof cb_tl);
    nds32_rfft_f32(cb_fdl[head], 7);
    memset(cb_acc, 0, sizeof cb_acc);
    for (unsigned p = 0; p < parts; p++) {
        const float *x = cb_fdl[(head + p) % parts], *h = cb_spec[p];
        cb_acc[0] += x[0] * h[0], cb_acc[1] += x[1] * h[1];
        for (unsigned b = 2; b < 2u * CB_PART; b += 2) {
            cb_acc[b] += x[b] * h[b] - x[b + 1] * h[b + 1];
            cb_acc[b + 1] += x[b] * h[b + 1] + x[b + 1] * h[b];
        }
    }
    nds32_rifft_f32(cb_acc, 7);
}
static void cb_cab_full(void) { cb_cab(4096u / CB_PART); }

static float cb_block[GP5_BLOCK];
static lite_player *cb_lite;
static void cb_player(void) { lite_player_process(cb_lite, cb_block, (int)GP5_BLOCK); }

static const struct { const char *name; void (*run)(void); unsigned macs; } cb_kernels[] = {
    { "float FIR 1024 taps x 64", cb_fir_f, 65536u }, { "fixed FIR (kmmawb) 1024 taps x 64", cb_fir_q, 65536u },
    { "double FIR 64 taps x 64", cb_fir_d, 4096u }, { "cab FFT 4096 taps, 64-sample partitions, one block", cb_cab_full, 0u },
    { "Lite player, one block", cb_player, 0u },
};
#define CB_N (sizeof cb_kernels / sizeof *cb_kernels)

#ifdef CTL_BENCH_MAIN
/* The DSP's rig (rig/lean_rig.c) built for this CPU, any engine in its slot as rig_emu.py's frames load it, on the DI at
 * the ADC's level; its slot counters count instructions here. Prints the worst slot instructions per block playing,
 * those of the block after the knob frames, and the wet's worst (rig/lean_wet.c) in thirds of the DI: delay and hall on, the delay only, neither. */
#include <stdio.h>
#define GP5_CYCLE_COUNT() ((uint32_t)__nds32__mfsr(NDS32_SR_PFMC0))
#define GP5_LATE_BLOCKS 0u
#define GP5_LARGE
static void gp5_yield(void) {}
static void gp5_hold(void) {}
static void gp5_release(void) {}
static void gp5_log(const char *fmt, ...) { (void)fmt; }
#include "../rig/lean_rig.c"
#include "../rig/lean_wet.c"
#undef expf
float lite_expf(float x) { return expf(x); }
extern const uint8_t ctl_frames[], ctl_frames_end[], ctl_knobs[], ctl_knobs_end[];
extern const float ctl_di[], ctl_di_end[];

static void cb_send(const uint8_t *p, const uint8_t *end)
{
    for (unsigned n; p + 4 <= end; p += n) n = p[2] | p[3] << 8u, rig_command(p[0] | p[1] << 8u, p, n);
}

int main(void)
{
    static float in[GP5_BLOCK], out[GP5_BLOCK], left[GP5_BLOCK], right[GP5_BLOCK];
    const float *half = ctl_di + (ctl_di_end - ctl_di) / GP5_BLOCK / 2 * GP5_BLOCK;
    const lean_wet wets[3] = { { 1, { 60, 70 } }, { 0, { 0 } }, { 0, { 0 } } };
    static const uint8_t delay[5] = { 70, 90, 150, 255, 255 };
    uint32_t worst = 0, knob = 0, wet_worst[3] = { 0 }, moved = 0;
    __nds32__mtsr(1u, NDS32_SR_PFM_CTL);
    rig_reset();
    cb_send(ctl_frames, ctl_frames_end);
    for (const float *x = ctl_di; x + GP5_BLOCK <= ctl_di_end; x += GP5_BLOCK) {
        if (x == half) cb_send(ctl_knobs, ctl_knobs_end), moved = 1;
        for (unsigned n = 0; n < GP5_BLOCK; n++) in[n] = x[n] * (0.8706f / 1.26f);
        rig_front(in);
        rig_back(0, out);
        unsigned w = (unsigned)((x - ctl_di) * 3 / (ctl_di_end - ctl_di));
        uint32_t t = GP5_CYCLE_COUNT();
        if (w < 2u) lean_delay_block(delay, out);
        lean_wet_block(&wets[w], out, left, right);
        t = GP5_CYCLE_COUNT() - t;
        wet_worst[w] = t > wet_worst[w] ? t : wet_worst[w];
        if (run.quiet) continue;
        t = 0;
        for (unsigned s = 0; s < LEAN_SLOTS; s++) t += rig[s].last;
        if (moved == 1) knob = t, moved = 2;
        else worst = t > worst ? t : worst;
    }
    printf("%u %u %u %u %u\n", (unsigned)worst, (unsigned)knob, (unsigned)wet_worst[0], (unsigned)wet_worst[1], (unsigned)wet_worst[2]);
    return 0;
}
#else
static uint32_t cb_result[2u * CB_N];       /* cycles, instructions per kernel */
static void ctl_bench_run(void)
{
    static unsigned order[256];
    unsigned n = 0;
    for (unsigned m = 0; m < lean_model_count; m++)
        if (lean_model_table[m].engine == LEAN_ENGINE_LITE && n < 256u) order[n++] = m;
    for (unsigned i = 1; i < n; i++)          /* the Lite of median cost */
        for (unsigned j = i; j && lean_model_table[order[j]].slots < lean_model_table[order[j - 1]].slots; j--) {
            unsigned x = order[j]; order[j] = order[j - 1]; order[j - 1] = x;
        }
    const lean_model *lite = &lean_model_table[order[n / 2u]];
    __nds32__mtsr(__nds32__mfsr(NDS32_SR_PFM_CTL) | 2u | 1u << 16, NDS32_SR_PFM_CTL);
    for (unsigned k = 0; k < CB_N; k++) {
        uint32_t best = ~0u, insns = 0;
        if (k == CB_N - 1u) cb_lite = lite_player_load(cb_fdl, lite->data, lite->bytes);   /* the cab kernel's, done */
        for (unsigned r = 0; r < 3u && (k < CB_N - 1u || cb_lite); r++) {
            __nds32__setgie_dis();
            uint32_t t0 = __nds32__mfsr(NDS32_SR_PFMC0), i0 = __nds32__mfsr(NDS32_SR_PFMC1);
            cb_kernels[k].run();
            uint32_t t = __nds32__mfsr(NDS32_SR_PFMC0) - t0, i = __nds32__mfsr(NDS32_SR_PFMC1) - i0;
            __nds32__setgie_en();
            if (t < best) best = t, insns = i;
        }
        cb_result[2u * k] = best, cb_result[2u * k + 1u] = insns;
        gp5_log("ctl bench: %s: %u cycles, %u instructions", k == CB_N - 1u ? lite->name : cb_kernels[k].name,
                (unsigned)best, (unsigned)insns);
    }
}

void ctl_bench_tick(uint32_t now)
{
    static uint32_t at;
    if (!at) at = now + 2000u;                /* after start-up, once */
    else if (at != 1u && (int32_t)(now - at) >= 0) at = 1u, ctl_bench_run();
}

int ctl_bench_param(uint32_t id, uint32_t *value)
{
    if (id < 0x3A0u || id >= 0x3A0u + 4u * CB_N) return 0;
    *value = cb_result[(id - 0x3A0u) / 2u] >> (16u * (id & 1u)) & 0xFFFFu;
    return 1;
}
#endif
