#pragma once

#include "lite_player.h"

#include "SuperSimplePowerAmp.h"
#include "device_lite_load.h"

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <new>
#include <string>
#include <vector>

namespace livewdf {

/// A Lite profile as the device's player at `rate`, or empty when it needs more than the device holds. A knob whose pot
/// changed after the fit takes the panel's position and maps it to the fitted pot's through a table.
inline std::vector<unsigned char> exportLite(const std::string& json, double rate) {
    using Device = gp50::LitePlayer<float, gp50::deviceLiteLimits>;
    wdf::json::Value root;
    std::string error;
    // The player, then its tables as large as the profile needs: built in place and sent as one block.
    constexpr size_t capacity = 1 << 16;
    std::vector<std::max_align_t> memory((sizeof(Device) + capacity) / sizeof(std::max_align_t) + 1);
    auto& player = *new (memory.data()) Device;
    player.arenaCapacity_ = capacity;
    if (!wdf::json::Value::parse(json, root, error) || !root.isObject() || !gp50::loadLite(player, root, rate))
        return {};
    for (size_t index = 0; index < root["knobs"].arrVal.size(); ++index) {
        if (!root["knobs"][index]["pot_change"].isObject())
            continue;
        auto change = PotChange::read(root["knobs"][index]);
        auto& curve = player.knobPotCurves_[index];
        if (!player.size(curve, Device::maxCurvePoints))
            return {};
        for (size_t point = 0; point < curve.size(); ++point)
            curve[point] = change.fittedPosition(static_cast<float>(point) / static_cast<float>(curve.size() - 1));
        player.knobPotSizes_[index] = static_cast<int>(curve.size());
    }
    unsigned version = LITE_PLAYER_VERSION;
    for (auto& layer : player.layers_) {
        if (layer.rows == 0)
            version = LITE_PLAYER_TABLE_VERSION;
        if (layer.knobbed)
            layer.template follow<true>(player.control_.knobs, player.knobPositions_);
        layer.foldKnobs(player.control_.knobs);
    }
    if (player.reactive_ || player.powerInputKnobs_ > 0 || player.knobLevelCurves_.size() > static_cast<size_t>(player.knobCount_))
        version = LITE_PLAYER_REACTIVE_VERSION;
    const lite_player_blob_header header{LITE_PLAYER_MAGIC, version, Device::layout(),
                                         static_cast<uint32_t>(sizeof(Device) + player.arenaBytes_)};
    std::vector<unsigned char> blob(sizeof header + header.bytes);
    std::memcpy(blob.data(), &header, sizeof header);
    std::memcpy(blob.data() + sizeof header, &player, header.bytes);
    return blob;
}

} // namespace livewdf
