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
        if (layer.part != Device::Layer::Part::none)
            version = LITE_PLAYER_MOD_VERSION;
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

/// A blob of the layout before the knob controls were sized (21 inline floats) as the current player, or empty: some
/// collection blobs came from exporters whose sound their JSON does not reproduce.
inline std::vector<unsigned char> upgradeLite(const std::vector<unsigned char>& old) {
    using Device = gp50::LitePlayer<float, gp50::deviceLiteLimits>;
    constexpr size_t cut = offsetof(Device, control_) + offsetof(Device::Control, knobs), inlined = 21 * sizeof(float);
    constexpr size_t gone = inlined - sizeof(Device::Control::knobs), capacity = 1 << 16;
    lite_player_blob_header header;
    if (old.size() < sizeof header)
        return {};
    std::memcpy(&header, old.data(), sizeof header);
    const unsigned char* from = old.data() + sizeof header;
    std::vector<std::max_align_t> memory((sizeof(Device) + capacity) / sizeof(std::max_align_t) + 1);
    auto& player = *reinterpret_cast<Device*>(memory.data());
    if (header.magic != LITE_PLAYER_MAGIC || header.layout != 0xc1726fe5u || old.size() != sizeof header + header.bytes)
        return {};
    std::memcpy(memory.data(), from, cut);
    std::memcpy(reinterpret_cast<unsigned char*>(&player) + cut + sizeof(Device::Control::knobs), from + cut + inlined, header.bytes - cut - inlined);
    const size_t knobs = static_cast<size_t>(player.knobCount_), controls = knobs + (player.knobPairs_ ? knobs * (knobs - 1) / 2 : 0);
    player.layers_.offset -= static_cast<int32_t>(gone);
    player.arenaCapacity_ = capacity;
    if (sizeof(Device) + gone + player.arenaBytes_ != header.bytes || !player.size(player.control_.knobs, controls))
        return {};
    std::memcpy(player.control_.knobs.data(), from + cut, std::min(controls * sizeof(float), inlined));
    for (auto& layer : player.layers_) {
        layer.knobLevelDb.count = std::min<uint32_t>(layer.knobLevelDb.count, static_cast<uint32_t>(controls));
        for (auto& band : layer.bands)
            if (band.type != Device::Band::Type::table)
                band.knobDb.count = band.knobOctaves.count = std::min<uint32_t>(band.knobDb.count, static_cast<uint32_t>(controls));
    }
    header.layout = Device::layout(), header.bytes = static_cast<uint32_t>(sizeof(Device) + player.arenaBytes_);
    std::vector<unsigned char> blob(sizeof header + header.bytes);
    std::memcpy(blob.data(), &header, sizeof header);
    std::memcpy(blob.data() + sizeof header, &player, header.bytes);
    return blob;
}

} // namespace livewdf
