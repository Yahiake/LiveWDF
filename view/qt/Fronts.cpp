#include "Fronts.h"

#include <QDir>
#include <QImage>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <set>
#include <stdexcept>

namespace livewdf::view {
namespace {

/// How far off the colours of a file are: a part comes in name.png, name-<rrggbb>.png and name-<rrggbb>-<rrggbb>.png.
double offBy(QString file, const QString& name, const std::vector<Colour>& colours) {
    constexpr double none = std::numeric_limits<double>::infinity();
    if (!file.startsWith(name))
        return none;
    file = file.mid(name.size());
    double off = 0;
    for (const Colour& colour : colours) {
        bool hex = false;
        const uint rgb = file.mid(1, 6).toUInt(&hex, 16);
        if (!file.startsWith('-') || !hex)
            return none;
        off = std::max(off, gap(argb(0xFF000000 | rgb), colour));
        file = file.mid(7);
    }
    return file == ".png" && off <= alike ? off : none;
}

}  // namespace

Front loadFront(const std::filesystem::path& directory, const std::string& look) {
    const QDir root(QString::fromStdString(directory.string())), parts(root.filePath("parts"));
    const QString plate = root.filePath("plates/" + QString::fromStdString(look) + ".png"), pushed = plate.chopped(4) + ".down.png";
    const QImage picture(plate);
    if (picture.isNull())
        return {};
    Front front{.plate = plate.toStdString()};
    if (QFile record(plate.chopped(4) + ".json"); record.open(QIODevice::ReadOnly))
        try {
            front.record = readFit(record.readAll().toStdString(), root.path().toStdString());
        } catch (const std::exception& error) {
            static std::set<std::string> told;
            if (told.insert(look).second)
                std::fprintf(stderr, "device view: %s is drawn, not photographed: %s\n", look.c_str(), error.what());
            return {};
        }
    if (QFile::exists(pushed))
        front.pushed = pushed.toStdString();
    front.part = [parts, files = parts.entryList({"*.png"})](const std::string& name, const std::vector<Colour>& colours, const std::string& layer) {
        const auto off = [&](const QString& file) { return offBy(file, QString::fromStdString(name), colours); };
        const auto best = std::ranges::min_element(files, {}, off);
        if (best == files.end() || std::isinf(off(*best)))
            return ImageId();
        // A layer is that very picture's.
        const QString file = layer.empty() ? *best : best->chopped(4) + '-' + QString::fromStdString(layer) + ".png";
        return files.contains(file) ? parts.filePath(file).toStdString() : ImageId();
    };
    front.ground = [picture](const Rect& share) {
        const QRectF area(share.x * picture.width(), share.y * picture.height(), share.w * picture.width(), share.h * picture.height());
        const QColor mean = picture.copy(area.toAlignedRect()).scaled(1, 1, Qt::IgnoreAspectRatio, Qt::SmoothTransformation).pixelColor(0, 0);
        return Colour{mean.redF(), mean.greenF(), mean.blueF(), 1};
    };
    return front;
}

}  // namespace livewdf::view
