#include "lite_player.h"

#include "device_lite_player.h"

#include <cstring>
#include <type_traits>

struct lite_player : livewdf::gp50::LitePlayer<float, livewdf::gp50::deviceLiteLimits> {};
static_assert(std::is_trivially_copyable_v<lite_player>);

size_t lite_player_size(const void* blob, size_t bytes) {
    lite_player_blob_header header;
    if (bytes < sizeof header)
        return 0;
    std::memcpy(&header, blob, sizeof header);
    return header.magic == LITE_PLAYER_MAGIC && lite_player_supports(header.version)
            && (LITE_PLAYER_REACTIVE || header.version != LITE_PLAYER_REACTIVE_VERSION) && header.layout == lite_player::layout()
            && header.bytes >= sizeof(lite_player) && bytes == sizeof header + header.bytes
        ? header.bytes : 0;
}

lite_player* lite_player_load(void* memory, const void* blob, size_t bytes) {
    const size_t size = lite_player_size(blob, bytes);
    if (size == 0)
        return nullptr;
    std::memcpy(memory, static_cast<const unsigned char*>(blob) + sizeof(lite_player_blob_header), size);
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

void lite_player_follow_rest(lite_player* player) {
    player->followRest();
}

int lite_player_follow_layer(lite_player* player, int layer) {
    return player->followLayer(layer);
}
