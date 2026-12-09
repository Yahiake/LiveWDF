/* Control-CPU cost bench (build.py --bench pipe16): each kernel once with interrupts off, timed with the cycle counter,
 * logged. On the computer (-DCTL_BENCH_MAIN, the Andes simulator) the same kernels give instruction counts. */
#include <stdint.h>
#include <string.h>
#include <nds32_intrinsic.h>
#include <nds32_transform_math.h>

#define CB_TAPS 1024
#define CB_PART 64u                     /* cab: 4096 taps, uniform partitions of a 64-sample block (Wefers 2015) */
static float cb_fx[CB_TAPS + 64], cb_fh[CB_TAPS], cb_fy[64];
static int32_t cb_qx[CB_TAPS + 64], cb_qy[64];
static int16_t cb_qh[CB_TAPS];
static double cb_dx[128], cb_dh[64], cb_dy[64];
static float cb_spec[4096 / CB_PART][2 * CB_PART], cb_fdl[4096 / CB_PART][2 * CB_PART], cb_acc[2 * CB_PART], cb_tl[2 * CB_PART];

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

static const struct { const char *name; void (*run)(void); unsigned macs; } cb_kernels[] = {
    { "float FIR 1024 taps x 64", cb_fir_f, 65536u }, { "fixed FIR (kmmawb) 1024 taps x 64", cb_fir_q, 65536u },
    { "double FIR 64 taps x 64", cb_fir_d, 4096u }, { "cab FFT 4096 taps, 64-sample partitions, one block", cb_cab_full, 0u },
};

#ifdef CTL_BENCH_MAIN
int main(void) { for (unsigned k = 0; k < sizeof cb_kernels / sizeof *cb_kernels; k++) if (k == CTL_BENCH_MAIN) cb_kernels[k].run(); return 0; }
#else
static void ctl_bench_run(void)
{
    for (unsigned k = 0; k < sizeof cb_kernels / sizeof *cb_kernels; k++) {
        uint32_t best = ~0u;
        for (unsigned r = 0; r < 3u; r++) {
            __nds32__setgie_dis();
            uint32_t t0 = __nds32__mfsr(NDS32_SR_PFMC0);
            cb_kernels[k].run();
            uint32_t t = __nds32__mfsr(NDS32_SR_PFMC0) - t0;
            __nds32__setgie_en();
            best = t < best ? t : best;
        }
        gp5_log("ctl bench: %s: %u cycles (%u per MAC x100)", cb_kernels[k].name, (unsigned)best,
                cb_kernels[k].macs ? (unsigned)((uint64_t)best * 100u / cb_kernels[k].macs) : 0u);
    }
}
#endif
