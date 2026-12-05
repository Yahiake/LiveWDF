// live_di <app jack client or ""> <di.wav|di.f32> <out.f32> [seconds to wait]: waits for the app's ports, then for the given
// time, plays a mono DI clip into every input of the app in real time and records its first two outputs, then prints "rms peak bad xruns" and octave band levels (dB) of the recording.
// A .wav is 16-bit PCM at any rate, a .f32 raw floats at the server's rate; the clip is resampled linearly.
#include <jack/jack.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static jack_port_t *play, *rec[2];
static float *clip, *out;
static double pos, step;
static long length, frames, total;
static volatile int xruns;

static int process(jack_nframes_t n, void *) {
    float *o = jack_port_get_buffer(play, n), *in[2] = {jack_port_get_buffer(rec[0], n), jack_port_get_buffer(rec[1], n)};
    for (jack_nframes_t i = 0; i < n; ++i, pos += step) {
        long k = (long)pos;
        o[i] = pos >= 0 && k + 1 < length ? clip[k] + (float)(pos - k) * (clip[k + 1] - clip[k]) : 0.f;
        if (pos >= 0 && frames < total) out[2 * frames] = in[0][i], out[2 * frames++ + 1] = in[1][i];
    }
    return 0;
}
static int xrun(void *) { return ++xruns, 0; }

// The app's ports: the named client's, or with an empty name any client's but the server's and ours.
static int ports(jack_client_t *c, const char *app, unsigned long flags, const char **found) {
    const char **all = jack_get_ports(c, NULL, JACK_DEFAULT_AUDIO_TYPE, flags);
    int n = 0;
    for (int i = 0; all && all[i] && n < 8; ++i)
        if (*app ? !strncmp(all[i], app, strlen(app)) && all[i][strlen(app)] == ':'
                 : strncmp(all[i], "system:", 7) && strncmp(all[i], "live_di:", 8))
            found[n++] = all[i];
    return found[n] = NULL, n;
}

int main(int argc, char **argv) {
    if (argc < 4) return fprintf(stderr, "usage: live_di <app client or \"\"> <di.wav|di.f32> <out.f32> [seconds to wait]\n"), 2;
    jack_client_t *c = jack_client_open("live_di", JackNoStartServer, NULL);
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
    total = (long)((length - 1) / step + rate), out = calloc(2 * total, sizeof(float));
    play = jack_port_register(c, "play", JACK_DEFAULT_AUDIO_TYPE, JackPortIsOutput, 0);
    rec[0] = jack_port_register(c, "rec_1", JACK_DEFAULT_AUDIO_TYPE, JackPortIsInput, 0);
    rec[1] = jack_port_register(c, "rec_2", JACK_DEFAULT_AUDIO_TYPE, JackPortIsInput, 0);
    const char *ins[9], *outs[9];
    for (int tries = 0; !(ports(c, argv[1], JackPortIsInput, ins) && ports(c, argv[1], JackPortIsOutput, outs)); ++tries, usleep(100000))
        if (tries == 300) return fprintf(stderr, "live_di: no app with audio ports\n"), 1;
    pos = -rate * step * (argc > 4 ? atof(argv[4]) : .5);  // silence first, so the app is settled and the connections are in place
    jack_set_process_callback(c, process, NULL);
    jack_set_xrun_callback(c, xrun, NULL);
    jack_activate(c);
    for (int i = 0; ins[i]; ++i) jack_connect(c, jack_port_name(play), ins[i]);
    for (int i = 0; i < 2; ++i) jack_connect(c, outs[outs[1] ? i : 0], jack_port_name(rec[i]));
    while (frames < total) {
        usleep(100000);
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
    printf("\n");
    return 0;
}
