#pragma once

#include "lite_player.h"

#include "SuperSimplePowerAmp.h"
#include "format/Json.h"

#include <cstring>
#include <string>
#include <vector>

namespace livewdf {

/// A Lite profile as the device's player at `rate`, or empty when it needs more than the device holds. Knobs whose
/// pot changed after the fit are refused: the device plays positions on the fitted pot.
inline std::vector<unsigned char> exportLite(const std::string& json, double rate) {
    using Device = LitePlayer<float, deviceLiteLimits>;
    wdf::json::Value root;
    std::string error;
    Device player;
    if (!wdf::json::Value::parse(json, root, error) || !root.isObject() || !loadLite(player, root, rate))
        return {};
    for (const auto& knob : root["knobs"].arrVal)
        if (knob["pot_change"].isObject())
            return {};
    const lite_player_blob_header header{LITE_PLAYER_MAGIC, LITE_PLAYER_VERSION, sizeof player};
    std::vector<unsigned char> blob(sizeof header + sizeof player);
    std::memcpy(blob.data(), &header, sizeof header);
    std::memcpy(blob.data() + sizeof header, &player, sizeof player);
    return blob;
}

} // namespace livewdf
