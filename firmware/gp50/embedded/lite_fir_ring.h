/* A plain FIR of 4, 8, 12 or 15 taps (4, 8, 12 and 16 fitted taps at the pedal's 44.1 kHz) with its window in a ring of
 * registers (the ring a power of two that divides the block), so a layer needs no line, no block copy and no history
 * copy. C99 for lite_player.c, included by device_lite_player.h too. Each output is summed in tap order as the players'
 * loop does; with a zero bias the first product starts the sum, which can only change the sign of a zero sum, and the
 * final 0 + sum * gain clears that. */
#ifndef LITE_FIR_RING_H
#define LITE_FIR_RING_H

#define LITE_FIR_16(m, u) m(u, 0) m(u, 1) m(u, 2) m(u, 3) m(u, 4) m(u, 5) m(u, 6) m(u, 7) m(u, 8) m(u, 9) m(u, 10) \
    m(u, 11) m(u, 12) m(u, 13) m(u, 14) m(u, 15)
#define LITE_FIR_EACH(m) m(0, 0) m(1, 0) m(2, 0) m(3, 0) m(4, 0) m(5, 0) m(6, 0) m(7, 0) m(8, 0) m(9, 0) m(10, 0) m(11, 0) \
    m(12, 0) m(13, 0) m(14, 0) m(15, 0)
#define LITE_FIR_SLOT(i) (((i) - (K - 1)) & (R - 1))
#define LITE_FIR_LOAD(j, _) if ((j) < K) c[j] = taps[j]; if ((j) < K - 1) w[LITE_FIR_SLOT(j)] = history[j];
#define LITE_FIR_SAVE(j, _) if ((j) < K - 1) history[j] = w[LITE_FIR_SLOT(j)];
/* GCC contracts across statements and would fuse the first product instead of the second, so the fused order is spelled
 * out wherever an fmaf instruction exists. */
#ifdef __FP_FAST_FMAF
#define LITE_FIR_MAC(s, c, x) s = __builtin_fmaf(c, x, s)
#else
#define LITE_FIR_MAC(s, c, x) s += (c) * (x)
#endif
#define LITE_FIR_TAP(u, k) if ((k) > 0 && (k) < K) LITE_FIR_MAC(s, c[k], w[((u) - (k)) & (R - 1)]);
#define LITE_FIR_OUT(u, _) if ((u) < R) { float s = c[0] * (w[u] = x[u]); LITE_FIR_16(LITE_FIR_TAP, u) x[u] = 0.f + s * gain; }
/* Inlined into the player, the long kernels spill on the Andes core and the rest of the block loop allocates worse.
 * The Andes gcc's first scheduling pass hoists every product of a block and spills them (2x the instructions). */
#ifdef __nds32__
#define LITE_FIR_NOINLINE __attribute__((noinline, unused, optimize("no-schedule-insns")))
#elif defined(__GNUC__)
#define LITE_FIR_NOINLINE __attribute__((noinline, unused))
#else
#define LITE_FIR_NOINLINE
#endif
#define LITE_FIR_RING(taps_, ring_) \
    static LITE_FIR_NOINLINE void lite_fir_ring##taps_(const float* taps, float* history, float* x, int frames, float gain) \
    { \
        enum { K = taps_, R = ring_ }; \
        float c[16], w[16]; \
        LITE_FIR_EACH(LITE_FIR_LOAD) \
        for (const float* end = x + frames; x != end; x += R) { LITE_FIR_EACH(LITE_FIR_OUT) } \
        LITE_FIR_EACH(LITE_FIR_SAVE) \
    }
LITE_FIR_RING(4, 4)
LITE_FIR_RING(8, 8)
LITE_FIR_RING(15, 16)
#ifdef __arm__
/* The GP-50 DSP image has no room for a 12-tap ring: 12 taps play on the 15-tap one with three zero taps, which add
 * zero products at the end of each sum. */
static void lite_fir_ring12(const float* taps, float* history, float* x, int frames, float gain)
{
    float padded[15] = {0}, window[14] = {0};
    for (int i = 0; i < 12; ++i) padded[i] = taps[i];
    for (int i = 0; i < 11; ++i) window[3 + i] = history[i];
    lite_fir_ring15(padded, window, x, frames, gain);
    for (int i = 0; i < 11; ++i) history[i] = window[3 + i];
}
#else
LITE_FIR_RING(12, 16)
#endif

/* Plays the block and returns 1, or returns 0 for the caller's general loop. */
static inline int lite_fir_ring(int taps_, float bias, const float* taps, float* history, float* x, int frames, float gain)
{
    if (bias != 0.f)
        return 0;
    if (taps_ == 4 && frames % 4 == 0)
        lite_fir_ring4(taps, history, x, frames, gain);
    else if (taps_ == 8 && frames % 8 == 0)
        lite_fir_ring8(taps, history, x, frames, gain);
    else if (taps_ == 12 && frames % 16 == 0)
        lite_fir_ring12(taps, history, x, frames, gain);
    else if (taps_ == 15 && frames % 16 == 0)
        lite_fir_ring15(taps, history, x, frames, gain);
    else
        return 0;
    return 1;
}

#endif
