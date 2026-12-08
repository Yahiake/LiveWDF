#ifndef LIVEWDF_LITE_PLAYER_H
#define LIVEWDF_LITE_PLAYER_H

/* The Lite player for C99 firmware: a profile exported on the host (lite_export.h) plays from caller-owned memory,
 * lite_player_size() bytes aligned to 8. No heap, no exceptions. */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LITE_PLAYER_MAGIC 0x504c574cu /* "LWLP" */
#define LITE_PLAYER_VERSION 1u

typedef struct {
    uint32_t magic, version, bytes;
} lite_player_blob_header;

typedef struct lite_player lite_player;

size_t lite_player_size(void);
/* NULL when the blob was exported for another player layout. */
lite_player* lite_player_load(void* memory, const void* blob, size_t bytes);
void lite_player_reset(lite_player* player);
/* position 0..1 on the pot the profile was fitted with */
void lite_player_set_knob(lite_player* player, int knob, float position);
void lite_player_process(lite_player* player, float* samples, int frames);

#ifdef __cplusplus
}
#endif

#endif
