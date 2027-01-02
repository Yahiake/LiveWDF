#include "FileDevice.h"

#include <format/Json.h>

#include <algorithm>
#include <clocale>
#include <fstream>
#include <iterator>
#include <sstream>

namespace livewdf::view {
namespace {

std::string read(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(file), {}};
}

/// The switch positions of a device's sheet, by label; the look file lies above the sheets.
std::map<std::string, std::vector<std::string>> switchesOf(const std::string& device, const std::filesystem::path& sheets) {
    std::map<std::string, std::vector<std::string>> steps;
    for (const auto& file : std::filesystem::recursive_directory_iterator(sheets)) {
        wdf::json::Value sheet;
        std::string error;
        if (file.path().filename() != device + ".livewdf" || !wdf::json::Value::parse(read(file.path()), sheet, error))
            continue;
        for (const auto& part : sheet["components"].arrVal) {
            std::istringstream names(part["properties"]["steps"].asString());
            auto& own = steps[part["properties"]["label"].asString()];
            if (own.empty())
                for (std::string name; std::getline(names, name, '|');)
                    own.push_back(name);
        }
    }
    return steps;
}

}  // namespace

std::optional<FileDevice> loadDevice(const std::filesystem::path& path, const std::string& id) {
    std::setlocale(LC_NUMERIC, "C");  // Qt took the user's, in which the engine's JSON reader may want decimal commas
    const auto looks = loadLooks(read(path));
    const auto found = looks.find(id);
    if (found == looks.end())
        return {};
    FileDevice device{found->second, {}};
    const auto switches = switchesOf(device.look.name, path.parent_path());
    const auto add = [&](const std::string& name) {
        if (std::ranges::find(device.controls, name, &ControlInfo::name) != device.controls.end())
            return;
        const auto steps = switches.find(name);
        ControlInfo control{.name = name, .steps = steps == switches.end() ? std::vector<std::string>{} : steps->second};
        control.rest = name == "@bypass" ? 1 : control.steps.empty() ? 0.5 : 0;
        device.controls.push_back(std::move(control));
    };
    for (const Item& item : device.look.items) {
        std::ranges::for_each(item.controls, add);
        for (const auto& [name, step] : item.sets)
            add(name);
    }
    return device;
}

}  // namespace livewdf::view
