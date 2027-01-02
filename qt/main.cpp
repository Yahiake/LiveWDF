#include <QApplication>
#include <QCommandLineParser>
#include <QTimer>

#include <clocale>
#include <cmath>
#include <cstdio>
#include <thread>

#include "ShellWindow.h"
#include "NullDevice.h"
#include "theme.h"
#include "theme/skin.h"

using namespace livewdf;

namespace {

int selfCheck(const io::StreamConfig& request) {
    constexpr auto seconds = 2;
    ThroughProcessor processor;
    io::NullDevice device({{request.sampleRate / 2, {0x90, 60, 100}}});
    device.open(request, processor);
    device.start();
    std::this_thread::sleep_for(std::chrono::seconds(seconds));
    device.stop();

    const double expected = double(request.sampleRate) * seconds / request.blockSize;
    const double blocks = double(processor.blocks);
    const double periodNs = 1e9 * request.blockSize / request.sampleRate;
    const double slack = 1 + expected * 0.05;
    const bool ok = std::abs(blocks - expected) <= slack && double(device.xruns()) <= slack && double(device.backendXruns()) <= slack &&
                    processor.midiEvents == 1 && processor.averageNs > 0 && double(processor.averageNs) < periodNs;
    std::printf("selfcheck %s: %.0f of %.0f blocks, %llu xruns, %llu late, %llu MIDI events, callback %.2f us average, %.2f us worst\n",
                ok ? "ok" : "FAILED", blocks, expected, static_cast<unsigned long long>(device.xruns()),
                static_cast<unsigned long long>(device.backendXruns()),
                static_cast<unsigned long long>(processor.midiEvents.load()), double(processor.averageNs) / 1e3,
                double(processor.worstNs) / 1e3);
    return ok ? 0 : 1;
}

}  // namespace

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);
    std::setlocale(LC_NUMERIC, "C");  // Qt took the user's, and our files write numbers with a point
    QStringList backends;
    for (const auto& name : io::backendNames())
        backends << QString::fromStdString(name);

    QCommandLineParser parser;
    parser.addHelpOption();
    parser.addOptions({
        {"backend", "Audio backend: " + backends.join(" or ") + ".", "name", backends.first()},
        {"rate", "Requested sample rate.", "hz", "48000"},
        {"block", "Requested block size.", "samples", "128"},
        {"shot", "Save a picture of the window and end.", "file"},
        {"selfcheck", "Run the null backend for two seconds without a window."},
    });
    parser.process(app);

    io::StreamConfig request;
    request.sampleRate = parser.value("rate").toUInt();
    request.blockSize = parser.value("block").toUInt();
    if (request.sampleRate == 0 || request.blockSize == 0 || !backends.contains(parser.value("backend")))
        parser.showHelp(2);

    if (parser.isSet("selfcheck"))
        return selfCheck(request);

    Skin::choose("flat");
    theme().apply(app);
    ShellWindow window(parser.value("backend").toStdString(), request);
    window.show();
    if (parser.isSet("shot"))
        QTimer::singleShot(1500, &app, [&] { app.exit(window.grab().save(parser.value("shot")) ? 0 : 1); });
    return app.exec();
}
