/* gp50_link_sim: a simulated GP-50 on 127.0.0.1:<port> or on a pseudo-terminal, for the Rig app's "Link device"
 * without a pedal. stdin takes pedal-side actions: "knob <slot> <knob> <0..10000>", "load <patch>", and "show" prints the knobs.
 * --rate <bytes/s> throttles what the pedal reads, --drop-after <bytes> cuts the link once, --cycles-per-slot (default 2.0) turns the
 * simulated models' emulated slot counts into cycles. */
#define _XOPEN_SOURCE 700
#define _DEFAULT_SOURCE

#include "gp50_sim.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static gp50_sim sim;
static int link_fd = -1;

static uint32_t now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint32_t)(t.tv_sec * 1000 + t.tv_nsec / 1000000);
}

static void emit(void* user, const uint8_t* bytes, size_t count) {
    (void)user;
    if (link_fd >= 0 && write(link_fd, bytes, count) != (ssize_t)count)
        fprintf(stderr, "sim: short write\n");
}

static void command(char* line) {
    int a, b, c;
    if (sscanf(line, "knob %d %d %d", &a, &b, &c) == 3)
        gp50_sim_turn(&sim, a, b, c);
    else if (!strncmp(line, "show", 4))
        for (a = 0; a < sim.edit.slots; ++a)
            for (b = 0; b < sim.edit.slot[a].knobs; ++b)
                fprintf(stderr, "sim: slot %d knob %d = %d\n", a, b, sim.edit.slot[a].knob[b]);
    else if (sscanf(line, "load %d", &a) == 1)
        fprintf(stderr, "sim: load %d -> status %d\n", a, gp50_sim_load(&sim, a));
}

int main(int argc, char** argv) {
    int port = 7650, pty = 0, listen_fd = -1, i, dropped = 0, stdin_open = 1;
    double rate = 0, cycles_per_slot = 2, allowance = 0;
    long drop_after = -1, received = 0;
    uint32_t last = now_ms(), down_until = 0;
    char line[128];
    size_t line_length = 0;
    for (i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--pty"))
            pty = 1;
        else if (i + 1 < argc && !strcmp(argv[i], "--port"))
            port = atoi(argv[++i]);
        else if (i + 1 < argc && !strcmp(argv[i], "--rate"))
            rate = atof(argv[++i]);
        else if (i + 1 < argc && !strcmp(argv[i], "--drop-after"))
            drop_after = atol(argv[++i]);
        else if (i + 1 < argc && !strcmp(argv[i], "--cycles-per-slot"))
            cycles_per_slot = atof(argv[++i]);
        else {
            fprintf(stderr, "usage: %s [--port N | --pty] [--rate B/s] [--drop-after B] [--cycles-per-slot X]\n", argv[0]);
            return 2;
        }
    }
    signal(SIGPIPE, SIG_IGN);
    gp50_sim_init(&sim, (uint32_t)(cycles_per_slot * 1000));
    sim.emit = emit;
    if (pty) {
        struct termios mode;
        link_fd = posix_openpt(O_RDWR | O_NOCTTY);
        if (link_fd < 0 || grantpt(link_fd) || unlockpt(link_fd) || tcgetattr(link_fd, &mode))
            return perror("pty"), 1;
        cfmakeraw(&mode);
        tcsetattr(link_fd, TCSANOW, &mode);
        /* Holding the other end open keeps the master readable between app connections. */
        if (open(ptsname(link_fd), O_RDWR | O_NOCTTY) < 0)
            return perror("pty"), 1;
        printf("%s\n", ptsname(link_fd));
    } else {
        struct sockaddr_in address;
        const int on = 1;
        memset(&address, 0, sizeof address);
        address.sin_family = AF_INET;
        address.sin_port = htons((uint16_t)port);
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        listen_fd = socket(AF_INET, SOCK_STREAM, 0);
        setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);
        if (bind(listen_fd, (struct sockaddr*)&address, sizeof address) || listen(listen_fd, 1))
            return perror("listen"), 1;
        printf("127.0.0.1:%d\n", port);
    }
    fflush(stdout);
    for (;;) {
        const uint32_t now = now_ms();
        struct pollfd p[3] = {{stdin_open ? STDIN_FILENO : -1, POLLIN, 0}, {link_fd, POLLIN, 0},
                              {(int32_t)(now - down_until) < 0 ? -1 : listen_fd, POLLIN, 0}};
        uint8_t buffer[512];
        allowance = rate > 0 ? allowance + rate * (now - last) / 1000.0 : sizeof buffer;
        if (allowance > sizeof buffer)
            allowance = sizeof buffer;
        last = now;
        gp50_sim_tick(&sim, now);
        if (poll(p, 3, rate > 0 && allowance < 1 ? 1 : 5) <= 0)
            continue;
        if (p[0].revents & POLLIN) {
            const ssize_t n = read(STDIN_FILENO, line + line_length, 1);
            if (n <= 0) {
                stdin_open = 0;
            } else if (line[line_length] == '\n' || ++line_length == sizeof line - 1) {
                line[line_length] = 0;
                command(line);
                line_length = 0;
            }
        }
        if (p[2].revents & POLLIN) {
            /* The newest connection wins: an app that reconnects supersedes the link it gave up on. */
            if (link_fd >= 0)
                close(link_fd);
            link_fd = accept(listen_fd, NULL, NULL);
            fprintf(stderr, "sim: app linked\n");
        } else if ((p[1].revents & (POLLIN | POLLHUP)) && allowance >= 1) {
            const ssize_t n = read(link_fd, buffer, (size_t)allowance);
            if (n <= 0 || (drop_after >= 0 && !dropped && received + n > drop_after && !pty)) {
                dropped |= n > 0;
                down_until = now + 3000; /* the pedal stays away a while, as a link out of range does */
                close(link_fd);
                link_fd = -1;
                fprintf(stderr, "sim: link %s after %ld bytes\n", n > 0 ? "cut" : "closed", received);
                continue;
            }
            received += n;
            allowance -= (double)n;
            gp50_sim_input(&sim, buffer, (size_t)n);
        }
    }
}
