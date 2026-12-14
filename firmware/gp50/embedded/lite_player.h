#ifndef LIVEWDF_LITE_PLAYER_H
#define LIVEWDF_LITE_PLAYER_H

/* The Lite player for C99 firmware: a profile exported on the host (lite_export.h) plays from caller-owned memory,
 * lite_player_size(blob) bytes aligned to 8. No heap, no exceptions. */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LITE_PLAYER_MAGIC 0x504c574cu /* "LWLP" */
#define LITE_PLAYER_VERSION 2u
#define LITE_PLAYER_TABLE_VERSION 3u
/* reactive sections, bass curves, level maps and the power drive: lite_player.cpp only */
#define LITE_PLAYER_REACTIVE_VERSION 4u
/* modulation parts: gain cells */
#define LITE_PLAYER_MOD_VERSION 5u

static inline int lite_player_supports(uint32_t version) {
    return version >= LITE_PLAYER_VERSION && version <= LITE_PLAYER_MOD_VERSION;
}

/* layout: sizes and field offsets of the player image; bytes: the image after this header (player and its tables) */
typedef struct {
    uint32_t magic, version, layout, bytes;
} lite_player_blob_header;

typedef struct lite_player lite_player;

/* 0 when the blob was exported for another player layout. */
size_t lite_player_size(const void* blob, size_t bytes);
lite_player* lite_player_load(void* memory, const void* blob, size_t bytes);
void lite_player_reset(lite_player* player);
/* position 0..1 on the pot the profile was fitted with */
void lite_player_set_knob(lite_player* player, int knob, float position);
void lite_player_process(lite_player* player, float* samples, int frames);
/* a knob move spread over blocks: the rest first, then one layer a call; 0 past the last layer (lite_player.cpp only) */
void lite_player_follow_rest(lite_player* player);
int lite_player_follow_layer(lite_player* player, int layer);

#ifdef __cplusplus
}
#endif

#endif
