// Opens a chain of devices of a look file to try the rig by hand. Behind it is no engine.

#include "FileDevice.h"
#include "Fronts.h"
#include "RigView.h"

#include <QApplication>

#include <cstdio>
#include <fstream>
#include <iterator>

using namespace livewdf::view;

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    QStringList given = app.arguments();
    const auto option = [&](const char* name) {
        const auto at = given.indexOf(name);
        if (at < 0 || at + 1 >= given.size())
            return std::string();
        const std::string value = given[at + 1].toStdString();
        given.remove(at, 2);
        return value;
    };
    const std::string fronts = option("--fronts"), jacksFile = option("--jacks"), picture = option("--save");
    if (given.size() < 3)
        return std::fprintf(stderr, "usage: %s <device-looks.json> <look id ...> [--fronts <directory>] [--jacks <jacks.json>] [--save <out.png>]\n", argv[0]), 2;
    std::map<std::string, Jacks> jacks;
    std::vector<RigDevice> chain;
    for (const QString& each : given.mid(2)) {
        const std::string id = each.toStdString();
        const auto device = loadDevice(given[1].toStdString(), id);
        if (!device)
            return std::fprintf(stderr, "no look %s\n", id.c_str()), 1;
        // After the first look: loading that set the locale the JSON reader needs.
        if (std::ifstream file(jacksFile); chain.empty() && file)
            jacks = loadJacks({std::istreambuf_iterator<char>(file), {}});
        const RigKind kind = rigKindOf(device->look);
        const auto own = jacks.find(id);
        chain.push_back({device->look, device->controls, kind, own == jacks.end() ? jacksOf(device->look, kind) : own->second, fronts.empty() ? Front{} : loadFront(fronts, id)});
    }
    RigView view;
    view.resize(view.sizeHint());
    view.setChain(std::move(chain));
    view.select(0);
    view.show();
    return picture.empty() ? app.exec() : view.grab().save(QString::fromStdString(picture)) ? 0 : 1;
}
