/* The lean firmware's DSP half as a probe for test/rig_emu.py: built for the Cortex-M4F (run in Unicorn, which counts
 * the instruction slots the firmware's own cycle counters then read) and for the computer (the reference). */
#include <stdint.h>
#include <string.h>
#include "gp5_dsp.h"

uint8_t probe_frame[512], probe_reply[256];
uint32_t probe_frame_len, probe_reply_len;
int32_t probe_in[GP5_BLOCK], probe_left[GP5_BLOCK], probe_right[GP5_BLOCK];

#ifndef GP5_HOST                               /* the platform's own, as responder.c has them */
void *memset(void *d, int c, unsigned int n)
{
    if (!(((uintptr_t)d | n) & 3u)) {
        volatile uint32_t *w = d; uint32_t v = (uint8_t)c * 0x01010101u;
        for (n /= 4u; n--;) *w++ = v;
        return d;
    }
    volatile uint8_t *p = d;
    while (n--) *p++ = (uint8_t)c;
    return d;
}
void *memcpy(void *d, const void *s, unsigned int n)
{
    if (!(((uintptr_t)d | (uintptr_t)s | n) & 3u)) {
        volatile uint32_t *w = d; const volatile uint32_t *r = s;
        for (n /= 4u; n--;) *w++ = *r++;
        return d;
    }
    volatile uint8_t *p = d; const volatile uint8_t *q = s;
    while (n--) *p++ = *q++;
    return d;
}
void *memmove(void *d, const void *s, unsigned int n)
{
    if (d <= s && !(((uintptr_t)d | (uintptr_t)s | n) & 3u)) return memcpy(d, s, n);
    volatile uint8_t *p = d; const volatile uint8_t *q = s;
    if (p <= q) while (n--) *p++ = *q++;
    else { p += n; q += n; while (n--) *--p = *--q; }
    return d;
}
#endif
static void gp5_reply(const uint8_t *p, uint32_t n) { memcpy(probe_reply, p, n); probe_reply_len = n; }
static void gp5_ack(void) {}
static void gp5_yield(void) {}
static void gp5_log(const char *fmt, ...) { (void)fmt; }
static uint32_t gp5_get32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
#ifndef GP5_HOST                               /* the audio link: nothing comes back (the wet is the control CPU's) */
static int32_t probe_link[2][256];
static const int32_t *gp5_link_in(void) { return probe_link[0]; }
static int32_t *gp5_link_out(void) { return probe_link[1]; }
static const int32_t *gp5_link_head(uint32_t at, uint32_t tag) { return (uint32_t)probe_link[0][at] == tag ? probe_link[0] : 0; }
static void gp5_link_go(void) {}
static int gp5_link_tx_open(uint32_t at, uint32_t margin) { (void)at; (void)margin; return 1; }
#endif
#ifndef GP5_HOST                               /* rig_emu.py keeps the emulated slot count here (Unicorn has no DWT) */
#undef GP5_CYCLE_COUNT
#define GP5_CYCLE_COUNT() (*(volatile uint32_t *)0x20007F00u)
#endif
#include "firmware.h"

void probe_init(void) { fw_init(); }
uint32_t probe_command(void)
{
    probe_reply_len = 0;
    fw_command((uint32_t)(probe_frame[0] | probe_frame[1] << 8), probe_frame, probe_frame_len);
    return probe_reply_len;
}
void probe_block(void) { fw_link_early(probe_in, gp5_link_out()); fw_process(probe_in, probe_left, probe_right); }
int32_t *probe_words(int out) { return out ? gp5_link_out() : (int32_t *)(uintptr_t)gp5_link_in(); }   /* the audio link's words */
