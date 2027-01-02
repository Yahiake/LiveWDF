// The rig window over an in-memory chain. No engine plays behind it yet.

#include "RigWindow.h"
#include "ShellWindow.h"
#include "theme.h"
#include "theme/skin.h"

#include <QApplication>
#include <QCommandLineParser>
#include <QScreen>
#include <QTimer>

using namespace livewdf;

int main(int argc, char* argv[]) {
    QApplication qt(argc, argv);
    QCommandLineParser parser;
    parser.addHelpOption();
    parser.addOptions({{"shot", "Save a picture of the window and end.", "file"}, {"picker", "Open the list of devices at a place in the chain.", "place"}});
    parser.process(qt);
    Skin::choose("flat");
    theme().apply(qt);

    app::RigLibrary library(LIVEWDF_ROOT, qEnvironmentVariable("LIVEWDF_SKIN_DIR").toStdString());
    app::MemoryRig rig({[&](const std::string& look) { return library.name(look); }, [&](const std::string& look, app::Mode mode) { return library.cost(look, mode); }});
    app::MemoryPresets presets;
    app::RigWindow window(rig, presets, library, [] { return new ShellWindow(io::backendNames().front(), {}); });
    window.loadPreset(0);
    window.resize(parser.isSet("shot") ? window.sizeHint() : window.sizeHint().boundedTo(window.screen()->availableSize()));
    window.show();
    if (parser.isSet("picker"))
        window.openPicker(parser.value("picker").toInt());
    if (parser.isSet("shot"))
        QTimer::singleShot(500, &qt, [&] { qt.exit(window.grab().save(parser.value("shot")) ? 0 : 1); });
    return qt.exec();
}
