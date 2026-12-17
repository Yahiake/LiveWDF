// live_di <app jack client or ""> <di.wav|di.f32> <out.f32> [seconds to wait]: waits for the app's ports, then for the given
// time, plays a mono DI clip into every input of the app in real time and records its first two outputs, then prints "rms peak bad xruns" and octave band levels (dB) of the recording,
// then the seconds from the clip's first note to the app's (-1 for none), exact-zero gaps, clicks and the side level against the mid (dB).
// A .wav is 16-bit PCM at any rate, a .f32 raw floats at the server's rate; the clip is resampled linearly.
// LIVE_DI_NAME names our client ("system" stands in for a sound card), LIVE_DI_SECONDS shortens the clip and
// LIVE_DI_STEREO plays the other inputs a quarter second late, so a stereo app's sides differ, and LIVE_DI_NO_INPUT records
// an instrument, which has none.
#include <jack/jack.h>
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static jack_port_t *play[2], *rec[2];
static float *clip, *out;
static double pos = -1e18, lead, step, spread;  // silent until the app is found and main sets start
static atomic_int start;
static long length, frames, total;
static volatile int xruns;

static float at(double p) {
    long k = (long)p;
    return p >= 0 && k + 1 < length ? clip[k] + (float)(p - k) * (clip[k + 1] - clip[k]) : 0.f;
}
static int process(jack_nframes_t n, void *) {
    if (atomic_exchange(&start, 0)) pos = lead;
    float *o[2] = {jack_port_get_buffer(play[0], n), jack_port_get_buffer(play[1], n)}, *in[2] = {jack_port_get_buffer(rec[0], n), jack_port_get_buffer(rec[1], n)};
    for (jack_nframes_t i = 0; i < n; ++i, pos += step) {
        o[0][i] = at(pos), o[1][i] = at(pos - spread);
        if (pos >= 0 && frames < total) out[2 * frames] = in[0][i], out[2 * frames++ + 1] = in[1][i];
    }
    return 0;
}
static int xrun(void *) { return ++xruns, 0; }

// The app's ports: the named client's, or with an empty name any client's but the server's and ours.
static const char *name = "live_di";
static int ports(jack_client_t *c, const char *app, unsigned long flags, const char **found) {
    const char **all = jack_get_ports(c, NULL, JACK_DEFAULT_AUDIO_TYPE, flags);
    int n = 0;
    for (int i = 0; all && all[i] && n < 8; ++i)
        if (*app ? !strncmp(all[i], app, strlen(app)) && all[i][strlen(app)] == ':'
                 : strncmp(all[i], "system:", 7) && strncmp(all[i], name, strlen(name)))
            found[n++] = all[i];
    return found[n] = NULL, n;
}

int main(int argc, char **argv) {
    if (argc < 4) return fprintf(stderr, "usage: live_di <app client or \"\"> <di.wav|di.f32> <out.f32> [seconds to wait]\n"), 2;
    if (getenv("LIVE_DI_NAME")) name = getenv("LIVE_DI_NAME");
    jack_client_t *c = jack_client_open(name, JackNoStartServer, NULL);
    if (!c) return fprintf(stderr, "live_di: no JACK server\n"), 2;
    const double rate = jack_get_sample_rate(c);
    FILE *f = fopen(argv[2], "rb");
    if (!f) return perror(argv[2]), 2;
    fseek(f, 0, SEEK_END); long bytes = ftell(f); rewind(f);
    unsigned char *raw = malloc(bytes);
    if (fread(raw, 1, bytes, f) != (size_t)bytes) return 2;
    step = 1.;
    if (strstr(argv[2], ".wav")) {  // canonical RIFF: rate at 24, data after the "data" tag
        unsigned char *d = memmem(raw, bytes, "data", 4);
        step = *(int *)(raw + 24) / rate, length = *(int *)(d + 4) / 2, clip = malloc(length * sizeof(float));
        for (long i = 0; i < length; ++i) clip[i] = ((short *)(d + 8))[i] / 32768.f;
    } else clip = (float *)raw, length = bytes / sizeof(float);
    if (getenv("LIVE_DI_SECONDS")) length = fmin(length, atof(getenv("LIVE_DI_SECONDS")) * rate * step);
    spread = getenv("LIVE_DI_STEREO") ? rate * step / 4 : 0;
    total = (long)((length - 1) / step + rate), out = calloc(2 * total, sizeof(float));
    play[0] = jack_port_register(c, "play", JACK_DEFAULT_AUDIO_TYPE, JackPortIsOutput, 0);
    play[1] = jack_port_register(c, "play_late", JACK_DEFAULT_AUDIO_TYPE, JackPortIsOutput, 0);
    rec[0] = jack_port_register(c, "rec_1", JACK_DEFAULT_AUDIO_TYPE, JackPortIsInput, 0);
    rec[1] = jack_port_register(c, "rec_2", JACK_DEFAULT_AUDIO_TYPE, JackPortIsInput, 0);
    // Active from the start: PipeWire shows an app only the ports of active clients.
    jack_set_process_callback(c, process, NULL);
    jack_set_xrun_callback(c, xrun, NULL);
    jack_activate(c);
    const char *ins[9], *outs[9];
    for (int tries = 0; !((ports(c, argv[1], JackPortIsInput, ins) || getenv("LIVE_DI_NO_INPUT")) && ports(c, argv[1], JackPortIsOutput, outs)); ++tries, usleep(100000))
        if (tries == 300) return fprintf(stderr, "live_di: no app with audio ports\n"), 1;
    const double wait = argc > 4 ? atof(argv[4]) : .5;
    lead = -rate * step * wait;  // silence first, so the app is settled and the connections are in place
    atomic_store(&start, 1);
    for (int ticks = 0; frames < total; ++ticks) {
        // A device reopen drops the links the app did not make, so ours are made again; standing in for its sound card,
        // we leave the links to the app.
        const int relink = !ticks || !getenv("LIVE_DI_NAME");
        for (int i = 0; relink && ins[i]; ++i)
            if (!jack_port_connected_to(play[i > 0 && spread > 0], ins[i])) jack_connect(c, jack_port_name(play[i > 0 && spread > 0]), ins[i]);
        for (int i = 0; relink && i < 2; ++i)
            if (!jack_port_connected_to(rec[i], outs[outs[1] ? i : 0])) jack_connect(c, outs[outs[1] ? i : 0], jack_port_name(rec[i]));
        usleep(100000);
        if (ticks > 10 * (total / rate + wait + 30)) return fprintf(stderr, "live_di: no recording after %d s\n", ticks / 10), 1;
        if (!ports(c, argv[1], JackPortIsOutput, outs)) return fprintf(stderr, "live_di: the app left the graph after %.1f s\n", frames / rate), 1;
    }
    jack_client_close(c);
    f = fopen(argv[3], "wb"); fwrite(out, sizeof(float), 2 * total, f); fclose(f);
    double sum = 0., peak = 0., band[8] = {0}; long bad = 0;
    for (int b = 0; b < 8; ++b) {  // octave bandpass biquads, 63 Hz to 8 kHz, on the first output
        const double w = 2 * M_PI * 62.5 * (1 << b) / rate, a = sin(w) / 1.414, a0 = 1 + a;
        double x1 = 0, x2 = 0, y1 = 0, y2 = 0;
        for (long i = 0; i < total; ++i) {
            const double x = isfinite(out[2 * i]) ? out[2 * i] : 0., y = (a * x - a * x2 + 2 * cos(w) * y1 - (1 - a) * y2) / a0;
            x2 = x1, x1 = x, y2 = y1, y1 = y, band[b] += y * y;
        }
    }
    for (long i = 0; i < 2 * total; ++i)
        if (!isfinite(out[i])) ++bad;
        else sum += out[i] * out[i], peak = fmax(peak, fabs(out[i]));
    printf("%.1f %.1f %ld %d", 10 * log10(sum / (2 * total) + 1e-30), 20 * log10(peak + 1e-30), bad, xruns);
    for (int b = 0; b < 8; ++b) printf(" %.1f", 10 * log10(band[b] / total + 1e-30));
    long first = 0, heard = -1, last = 0, gaps = 0, run = 0, clicks = 0;
    while (first < length && fabsf(clip[first]) < 1e-3f) ++first;
    double side = 0., mid = 0., jump = 0.;
    for (long i = 0; i < total; ++i) {
        const float l = isfinite(out[2 * i]) ? out[2 * i] : 0.f, r = isfinite(out[2 * i + 1]) ? out[2 * i + 1] : 0.f;
        if (fabsf(l) + fabsf(r) > 1e-3f) last = i, heard = heard < 0 ? i : heard;
        side += (l - r) * (l - r), mid += (l + r) * (l + r) / 4;
    }
    for (long i = heard < 0 ? total : heard + 1; i < last; ++i) {
        run = out[2 * i] == 0.f && out[2 * i + 1] == 0.f ? run + 1 : (gaps += run >= 48, 0);
        // A click: a step far above the steps of the 2 ms around it.
        const double d = fabs(out[2 * i] - out[2 * i - 2]);
        jump += d - (i - 96 > heard ? fabs(out[2 * i - 192] - out[2 * i - 194]) : 0.);
        clicks += d > .05 && d > 20 * jump / 96;
    }
    printf(" %.2f %ld %ld %.1f\n", heard < 0 ? -1. : (heard - first / step) / rate, gaps, clicks, 10 * log10(side / (mid + 1e-30) + 1e-30));
    return 0;
}
