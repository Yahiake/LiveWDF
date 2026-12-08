#pragma once

#include "lite_player.h"

#include "SuperSimplePowerAmp.h"
#include "format/Json.h"

#include <cstddef>
#include <cstring>
#include <new>
#include <string>
#include <vector>

namespace livewdf {

/// A Lite profile as the device's player at `rate`, or empty when it needs more than the device holds. Knobs whose
/// pot changed after the fit are refused: the device plays positions on the fitted pot.
inline std::vector<unsigned char> exportLite(const std::string& json, double rate) {
    using Device = LitePlayer<float, deviceLiteLimits>;
    wdf::json::Value root;
    std::string error;
    // The player, then its tables as large as the profile needs: built in place and sent as one block.
    constexpr size_t capacity = 1 << 16;
    std::vector<std::max_align_t> memory((sizeof(Device) + capacity) / sizeof(std::max_align_t) + 1);
    auto& player = *new (memory.data()) Device;
    player.arenaCapacity_ = capacity;
    if (!wdf::json::Value::parse(json, root, error) || !root.isObject() || !loadLite(player, root, rate))
        return {};
    for (const auto& knob : root["knobs"].arrVal)
        if (knob["pot_change"].isObject())
            return {};
    for (auto& layer : player.layers_) {
        if (layer.knobbed)
            layer.template follow<true>(player.control_.knobs, player.knobPositions_);
        layer.foldKnobs(player.control_.knobs);
    }
    const lite_player_blob_header header{LITE_PLAYER_MAGIC, LITE_PLAYER_VERSION, Device::layout(),
                                         static_cast<uint32_t>(sizeof(Device) + player.arenaBytes_)};
    std::vector<unsigned char> blob(sizeof header + header.bytes);
    std::memcpy(blob.data(), &header, sizeof header);
    std::memcpy(blob.data() + sizeof header, &player, header.bytes);
    return blob;
}

} // namespace livewdf
