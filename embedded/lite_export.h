#pragma once

#include "lite_player.h"

#include "SuperSimplePowerAmp.h"
#include "format/Json.h"

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <new>
#include <string>
#include <vector>

namespace livewdf {

/// A Lite profile as the device's player at `rate`, or empty when it needs more than the device holds. The device plays
/// positions on the fitted pot, so most knobs whose pot changed after the fit are refused.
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
    for (size_t index = 0; index < root["knobs"].arrVal.size(); ++index) {
        const auto& pot = root["knobs"][index]["pot_change"];
        if (!pot.isObject())
            continue;
        // A linear pot wired the other way round plays its curve backwards; any other pot change needs the taper maths
        // on the device, as does a knob whose position also drives an FIR, a clip or the skip.
        const bool positionUsed = std::ranges::any_of(player.layers_, [&](const auto& layer) {
            return layer.clipKnob == static_cast<int>(index)
                || std::ranges::count(std::span(layer.kfirKnobs).first(static_cast<size_t>(layer.kfirKnobCount)), static_cast<int>(index)) > 0;
        }) || player.skipKnob_ == static_cast<int>(index) || player.zeroKnobs_[index];
        if (pot["taper"].asString("") != "Linear" || pot["fitted_taper"].asString("") != "Linear" || !pot["reversed"].asBool(false)
            || player.knobWarp_ || positionUsed)
            return {};
        auto& curve = player.knobCurves_[index];
        std::reverse(curve.begin(), curve.end());
        auto& level = player.knobLevelCurves_[index];
        std::reverse(level.begin(), level.begin() + player.knobLevelSizes_[index]);
        player.knobDefaults_[index] = player.knobPositions_[index] = 1.f - player.knobDefaults_[index];
    }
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
