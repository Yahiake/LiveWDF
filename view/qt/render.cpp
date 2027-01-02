// Draws one device of a look file to a PNG: every control at mid-travel, switches at their first throw, no note held, unless `name=position`
// says otherwise. --fronts takes its pictures from a directory.

#include "FileDevice.h"
#include "Fronts.h"
#include "QtPainter.h"
#include "core/Draw.h"

#include <QGuiApplication>
#include <QImage>
#include <QPainter>

#include <algorithm>
#include <cstdio>

using namespace livewdf::view;

int main(int argc, char** argv) {
    QGuiApplication app(argc, argv);
    QStringList given = app.arguments();
    Front front;
    if (const auto at = given.indexOf("--fronts"); at > 0 && at + 1 < given.size()) {
        front = loadFront(given[at + 1].toStdString(), argv[2]);
        given.remove(at, 2);
    }
    if (given.size() < 5)
        return std::fprintf(stderr, "usage: %s <device-looks.json> <look id> <width px, 0 for the smallest readable> <out.png> [name=position ...] [--fronts <directory>]\n", argv[0]), 2;
    const auto device = loadDevice(argv[1], argv[2]);
    if (!device)
        return std::fprintf(stderr, "no look %s\n", argv[2]), 1;
    const auto& controls = device->controls;
    const Look look = front.record ? front.record->apply(device->look) : device->look;
    State state;
    for (const ControlInfo& control : controls)
        state.position.push_back(control.rest);
    for (const QString& set : given.mid(5)) {
        const auto control = std::ranges::find(controls, set.section('=', 0, 0).toStdString(), &ControlInfo::name);
        if (control == controls.end())
            return std::fprintf(stderr, "no control for %s\n", qPrintable(set)), 1;
        state.position[std::size_t(control - controls.begin())] = set.section('=', 1).toDouble();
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
    draw(painter, look, layout, {}, front);
    g.end();
    return image.save(argv[4]) ? 0 : 1;
}
