/* mod_host BLOB IN.f32 OUT.f32 [knob 0..1 ...]: the device's modulation/delay player on the computer, 44.1 kHz */
#define MOD_DYNAMICS_REFERENCE
#include "../embedded/mod_player.h"
#include <stdio.h>
#include <stdlib.h>

int main(int argc, char **argv)
{
    static uint8_t blob[1 << 16], arena[1 << 16] __attribute__((aligned(8)));
    static float sig[MOD_SIGNALS][MOD_BLOCK], x[MOD_BLOCK];
    if (argc < 4) return 2;
    FILE *f = fopen(argv[1], "rb"), *in = fopen(argv[2], "rb"), *out = fopen(argv[3], "wb");
    if (!f || !in || !out) return 2;
    uint32_t bytes = (uint32_t)fread(blob, 1, sizeof blob, f);
    if (!mod_player_fits(blob, bytes, sizeof arena)) return fprintf(stderr, "refused\n"), 1;
    mod_player *p = memcpy(arena, blob + sizeof(mod_blob_header), bytes - sizeof(mod_blob_header));
    mod_player_reset(p);
    for (int k = 4; k < argc; k++) mod_player_set_knob(p, k - 4, (float)atof(argv[k]));
    while (fread(x, 4, MOD_BLOCK, in) == MOD_BLOCK) {
        mod_player_process(p, x, MOD_BLOCK, sig);
        fwrite(x, 4, MOD_BLOCK, out);
    }
    return 0;
}
