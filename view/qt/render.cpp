// Draws one device of a look file to a PNG: every control at mid-travel, switches at their first throw, no note held.

#include "QtPainter.h"
#include "core/Draw.h"

#include <format/Json.h>

#include <QGuiApplication>
#include <QImage>
#include <QPainter>

#include <algorithm>
#include <clocale>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>

using namespace livewdf::view;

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

int main(int argc, char** argv) {
    QGuiApplication app(argc, argv);
    std::setlocale(LC_NUMERIC, "C");  // Qt took the user's, in which the engine's JSON reader may want decimal commas
    if (argc != 5)
        return std::fprintf(stderr, "usage: %s <device-looks.json> <look id> <width px, 0 for the smallest readable> <out.png>\n", argv[0]), 2;
    const auto looks = loadLooks(read(argv[1]));
    const auto found = looks.find(argv[2]);
    if (found == looks.end())
        return std::fprintf(stderr, "no look %s\n", argv[2]), 1;
    const Look& look = found->second;

    const auto switches = switchesOf(look.name, std::filesystem::path(argv[1]).parent_path());
    std::vector<ControlInfo> controls;
    State state;
    const auto add = [&](const std::string& name) {
        if (std::ranges::find(controls, name, &ControlInfo::name) != controls.end())
            return;
        const auto steps = switches.find(name);
        controls.push_back({.name = name, .steps = steps == switches.end() ? std::vector<std::string>{} : steps->second});
        state.position.push_back(name == "@bypass" ? 1 : controls.back().steps.empty() ? 0.5 : 0);
    };
    for (const Item& item : look.items) {
        std::ranges::for_each(item.controls, add);
        for (const auto& [name, step] : item.sets)
            add(name);
    }
    state.meters["gain-reduction"] = 0;  // where a compressor's needle rests

    const Crop crop = look.amp() ? Crop::Panel : Crop::Whole;
    const Size natural = naturalSize(look, crop);
    const Size least = readableSize(look, controls, measureText, crop);
    const double asked = std::stod(argv[3]), width = asked > 0 ? asked : std::clamp(least.w, 600., 1600.);
    const Size view{width, std::round(width * natural.h / natural.w)};
    QImage image(int(view.w), int(view.h), QImage::Format_ARGB32_Premultiplied);
    image.fill(Qt::transparent);
    Layout layout = place(look, controls, view, measureText, crop);
    std::printf("%s %.0f %.0f", argv[2], least.w, width);
    for (const std::string& name : layout.crowded)
        std::printf(" [%s]", name.c_str());
    std::puts("");
    pose(layout, look, state);
    tick(layout, look, 60);
    QPainter g(&image);
    QtPainter painter(g);
    draw(painter, look, layout, {});
    g.end();
    return image.save(argv[4]) ? 0 : 1;
}
