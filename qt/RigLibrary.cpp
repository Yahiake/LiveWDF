#include "RigLibrary.h"

#include "ChainSlots.h"
#include "qt/FileDevice.h"
#include "qt/Fronts.h"

#include <algorithm>
#include <fstream>
#include <iterator>

namespace livewdf::app {
namespace {

std::string read(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(file), {}};
}

}  // namespace

RigLibrary::RigLibrary(std::filesystem::path root, std::filesystem::path fronts) : root_(std::move(root)), fronts_(std::move(fronts)) {
    looks_ = view::loadLooks(read(root_ / "schematics/device-looks.json"));
    jacks_ = view::loadJacks(read(root_ / "view/jacks.json"));
    constexpr const char* names[] = {"Compressor", "Drive", "Distortion", "Gate", "Amp", "Modulation", "EQ", "Wah", "Delay"};
    constexpr double blockUs = 128 / 48000. * 1e6;
    for (std::size_t slot = 0; slot < chain::circuitSlots.size(); ++slot) {
        Type& type = types_.emplace_back(names[slot]);
        for (const chain::Option& option : chain::circuitSlots[slot].options) {
            const std::string id = view::slug(std::string(option.name));
            const double full = (option.worstUs + option.powerUs) / blockUs;
            costs_[id] = {full, option.liteUs > 0 ? option.liteUs / blockUs : full};
            if (looks_.contains(id))
                type.looks.push_back(id);
        }
    }
    for (const auto& [name, prefix] : {std::pair("Cabinet", "cabinet-"), std::pair("Reverb", "reverb-")}) {
        Type& type = types_.emplace_back(name);
        for (const auto& [id, look] : looks_)
            if (id.starts_with(prefix))
                type.looks.push_back(id);
    }
    for (Type& type : types_)
        std::ranges::sort(type.looks);
}

QString RigLibrary::name(const std::string& look) const {
    const QString full = QString::fromStdString(looks_.at(look).name);
    return full.startsWith("Cabinet: ") ? full.mid(9) : full;
}

double RigLibrary::cost(const std::string& look, Mode mode) const {
    const auto known = costs_.find(look);
    if (known == costs_.end())
        return 0.01;  // cabinets and reverbs: one convolution, a guess
    const auto [full, lite] = known->second;
    return mode == Mode::Lite || (mode == Mode::Auto && full > 0.1) ? lite : full;
}

const view::RigDevice& RigLibrary::device(const std::string& look) {
    const auto known = devices_.find(look);
    if (known != devices_.end())
        return known->second;
    const auto file = view::loadDevice(root_ / "schematics/device-looks.json", look).value();
    const view::RigKind kind = view::rigKindOf(file.look);
    const auto jacks = jacks_.find(look);
    view::RigDevice device{file.look, file.controls, kind, jacks == jacks_.end() ? view::jacksOf(file.look, kind) : jacks->second, {}};
    if (!fronts_.empty())
        device.front = view::loadFront(fronts_, look);
    return devices_.emplace(look, std::move(device)).first->second;
}

}  // namespace livewdf::app
