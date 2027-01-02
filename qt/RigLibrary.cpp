#include "RigLibrary.h"

#include "ChainSlots.h"
#include "format/Json.h"
#include "qt/FileDevice.h"
#include "qt/Fronts.h"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <sstream>

namespace livewdf::app {
namespace {

std::string read(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(file), {}};
}

/// Which control a part of the front is, for looks that don't say so themselves yet.
void bind(view::FileDevice& device, const std::filesystem::path& file) {
    wdf::json::Value bindings;
    std::string error;
    if (!wdf::json::Value::parse(read(file), bindings, error))
        throw std::runtime_error(file.string() + ": " + error);
    const wdf::json::Value& own = std::as_const(bindings)[device.look.id];
    for (const auto& [index, to] : own.objVal) {
        view::Item& item = device.look.items.at(std::stoul(index));
        const std::string control = to["control"].asString();
        item.label = to["label"].asString();
        to["step"].isString() ? void(item.sets[control] = to["step"].asString()) : item.controls.push_back(control);
        auto known = std::ranges::find(device.controls, control, &view::ControlInfo::name);
        if (known == device.controls.end())
            known = device.controls.insert(known, {.name = control, .rest = 0.5});
        std::istringstream steps(to["steps"].asString());
        for (std::string step; std::getline(steps, step, '|'); known->rest = 0)
            known->steps.push_back(step);
    }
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
    auto file = view::loadDevice(root_ / "schematics/device-looks.json", look).value();
    bind(file, root_ / "qt/control-bindings.json");
    const view::RigKind kind = view::rigKindOf(file.look);
    const auto jacks = jacks_.find(look);
    view::RigDevice device{file.look, file.controls, kind, jacks == jacks_.end() ? view::jacksOf(file.look, kind) : jacks->second, {}};
    if (!fronts_.empty())
        device.front = view::loadFront(fronts_, look);
    return devices_.emplace(look, std::move(device)).first->second;
}

}  // namespace livewdf::app
