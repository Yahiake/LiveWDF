#include "rig_link.h"

#include <stdio.h>

/* Split across the 3-block link, the cab matches the unsplit convolution and the delay and reverb land on time. */
enum { BLOCKS = 120, TAPS = 1024, DELAY = 300, PREDELAY = 260 };
static float ir[TAPS], input[BLOCKS * RIG_LINK_BLOCK], line[1024], pre[1024];
static uint32_t answers[BLOCKS][RIG_LINK_BACK_WORDS];
static unsigned pre_at;

/* a reverb stand-in with a pre-delay: the split one is set up RIG_LINK_HEAD samples shorter */
static void reverb(void* predelay, const float* in, float* left, float* right)
{
    unsigned i, p = *(const unsigned*)predelay;
    for (i = 0; i < RIG_LINK_BLOCK; ++i, pre_at = (pre_at + 1u) % 1024u) {
        pre[pre_at] = in[i];
        left[i] = .5f * pre[(pre_at + 1024u - p) % 1024u];
        right[i] = -.25f * pre[(pre_at + 1024u - p) % 1024u];
    }
}

static rig_link_dsp dsp;
static rig_link_cpu cpu;

static void play(unsigned taps, float* left)
{
    static uint32_t send[RIG_LINK_OUT_WORDS], none[RIG_LINK_BACK_WORDS] = {0xffffffffu};
    unsigned n;
    rig_link_dsp_init(&dsp, ir, taps);
    for (n = 0; n < BLOCKS; ++n) {
        float right[RIG_LINK_BLOCK];
        rig_link_dsp_block(&dsp, input + n * RIG_LINK_BLOCK, send, n >= RIG_LINK_LAG ? answers[n - RIG_LINK_LAG] : none,
                           left + n * RIG_LINK_BLOCK, right);
        rig_link_cpu_block(&cpu, send, answers[n]);
    }
}

int main(void)
{
    static float left[BLOCKS * RIG_LINK_BLOCK], cab[BLOCKS * RIG_LINK_BLOCK], w[BLOCKS * RIG_LINK_BLOCK];
    double error = 0, power = 0;
    unsigned i, k, seed = 1, cut = PREDELAY - RIG_LINK_HEAD, mismatches = 0;
    for (i = 0; i < TAPS; ++i)
        ir[i] = (float)exp(-(double)i / 150.) * ((seed = seed * 1664525u + 1013904223u) / 4294967296.f - .5f);
    for (i = 0; i < BLOCKS * RIG_LINK_BLOCK; ++i)
        input[i] = (float)sin(.03 * i) * .5f + ((seed = seed * 1664525u + 1013904223u) / 4294967296.f - .5f) * .1f;

    rig_link_cpu_init(&cpu, ir, TAPS, line, 1024);
    play(TAPS, left);
    for (i = 0; i < BLOCKS * RIG_LINK_BLOCK; ++i) {
        double y = 0;
        for (k = 0; k < TAPS && k <= i; ++k)
            y += (double)ir[k] * input[i - k];
        error += (left[i] - y) * (left[i] - y);
        power += y * y;
    }
    printf("cab split vs unsplit double: %.1f dB\n", 10 * log10(error / power));

    /* a 150-tap IR has no tail, so what comes back is the wet alone, made from the control CPU's own cab */
    rig_link_cpu_init(&cpu, ir, 150, line, 1024);
    rig_link_cpu_delay(&cpu, DELAY, .4f, .5f);
    cpu.reverb = reverb;
    cpu.reverb_context = &cut;
    cpu.reverb_mix = .3f;
    play(150, left);
    {
        rig_link_fft f;
        rig_link_bin spectra[3][RIG_LINK_BINS], history[3][RIG_LINK_BINS];
        unsigned at = 0;
        rig_link_fft_init(&f);
        memset(history, 0, sizeof history);
        rig_link_partitions(&f, ir, 150, 3, spectra);
        for (k = 0; k < BLOCKS; ++k) {
            rig_link_push(&f, input + k * RIG_LINK_BLOCK, history, 3, &at);
            rig_link_sum(&f, spectra, history, 3, at, 0, cab + k * RIG_LINK_BLOCK);
        }
    }
    for (i = 0; i < BLOCKS * RIG_LINK_BLOCK; ++i) {
        float echo, rev, wet, got;
        w[i] = cab[i] + (i >= DELAY ? .4f * w[i - DELAY] : 0.f);
        echo = i >= DELAY ? w[i - DELAY] : 0.f;
        rev = i >= PREDELAY ? .5f * cab[i - PREDELAY] : 0.f;
        wet = 0.f + (.5f * echo + .3f * rev);
        if (i < (BLOCKS - RIG_LINK_LAG) * RIG_LINK_BLOCK && i >= RIG_LINK_HEAD) {
            memcpy(&got, answers[i / RIG_LINK_BLOCK - RIG_LINK_LAG] + 1u + i % RIG_LINK_BLOCK, sizeof got);
            mismatches += got != wet;
        }
    }
    printf("wet samples not bit-identical to the unsplit delay and reverb: %u\n", mismatches);
    return 10 * log10(error / power) > -120. || mismatches != 0;
}
