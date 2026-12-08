#include "lite_player.h"

#include "LitePlayer.h"

#include <cstring>
#include <type_traits>

struct lite_player : livewdf::LitePlayer<float, livewdf::deviceLiteLimits> {};
static_assert(std::is_trivially_copyable_v<lite_player>);

size_t lite_player_size(void) {
    return sizeof(lite_player);
}

lite_player* lite_player_load(void* memory, const void* blob, size_t bytes) {
    lite_player_blob_header header;
    if (bytes != sizeof header + sizeof(lite_player))
        return nullptr;
    std::memcpy(&header, blob, sizeof header);
    if (header.magic != LITE_PLAYER_MAGIC || header.version != LITE_PLAYER_VERSION || header.bytes != sizeof(lite_player))
        return nullptr;
    std::memcpy(memory, static_cast<const unsigned char*>(blob) + sizeof header, sizeof(lite_player));
    return static_cast<lite_player*>(memory);
}

void lite_player_reset(lite_player* player) {
    player->reset();
}

void lite_player_set_knob(lite_player* player, int knob, float position) {
    if (knob >= 0 && knob < player->knobCount_)
        player->setKnob(knob, position);
}

void lite_player_process(lite_player* player, float* samples, int frames) {
    player->process(samples, frames);
}
