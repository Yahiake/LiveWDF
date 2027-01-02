// Opens one device of a look file to try it by hand. Behind it is no engine: values are stored and come back a moment later.

#include "DeviceWidget.h"
#include "FileDevice.h"
#include "Fronts.h"

#include <QApplication>

#include <cmath>
#include <cstdio>

using namespace livewdf::view;

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    if (argc != 3 && argc != 4)
        return std::fprintf(stderr, "usage: %s <device-looks.json> <look id> [directory of fronts]\n", argv[0]), 2;
    const auto device = loadDevice(argv[1], argv[2]);
    if (!device)
        return std::fprintf(stderr, "no look %s\n", argv[2]), 1;

    auto* view = new DeviceWidget(device->look, device->controls);
    if (argc == 4)
        view->setFront(loadFront(argv[3], argv[2]));
    DeviceScroll window(view);
    const QString title = QString::fromStdString(device->look.name);
    window.setWindowTitle(title);
    QObject::connect(view, &DeviceWidget::edited, view, [view](int control, double position) { QTimer::singleShot(30, view, [=] { view->setValue(control, position); }); });
    QObject::connect(view, &DeviceWidget::hovered, &window, [&](int control, const QString& reading) {
        window.setWindowTitle(control < 0 ? title : title + " - " + QString::fromStdString(view->controls()[std::size_t(control)].name) + ' ' + reading);
    });
    QTimer signal;
    QObject::connect(&signal, &QTimer::timeout, view, [view, beat = 0.]() mutable {
        beat += 0.05;
        const double reduction = -6 * std::pow(std::sin(beat), 2);
        view->change([&](State& state) { state.meters["gain-reduction"] = reduction, state.meters["output"] = reduction - 18; });
    });
    signal.start(50);
    window.resize(view->sizeHint().boundedTo({1400, 900}));
    window.show();
    return app.exec();
}
