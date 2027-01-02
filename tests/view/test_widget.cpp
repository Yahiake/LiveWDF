#include "qt/DeviceWidget.h"

#include <QApplication>
#include <QScrollBar>
#include <QSignalSpy>
#include <QtTest>

using namespace livewdf::view;

/// Real Qt events into the widget, and its signals in the order they come.
class DeviceWidgetTest : public QObject {
    Q_OBJECT

    enum { Gain, Range, Power };
    std::unique_ptr<DeviceWidget> view;
    QStringList log;

    static Look look() {
        Look look;
        look.id = "bench", look.form = "synth", look.size = {1200, 400};
        const auto part = [&](Kind kind, Point at, const char* control) -> Item& {
            Item& item = look.items.emplace_back();
            item.kind = kind, item.at = at, item.d = 40, item.length = 120, item.width = 20, item.height = 20, item.controls = {control};
            return item;
        };
        part(Kind::Knob, {100, 200}, "gain");
        part(Kind::Slider, {300, 200}, "range");
        part(Kind::Lamp, {500, 200}, "power");
        return look;
    }
    QPoint at(double x, double y) const {
        const Point to = view->layout().toView.map(Point{x, y});
        return {qRound(to.x), qRound(to.y)};
    }
    void move(QPoint to, Qt::KeyboardModifiers keys = {}) {
        QMouseEvent event(QEvent::MouseMove, to, view->mapToGlobal(to), Qt::NoButton, Qt::LeftButton, keys);
        QApplication::sendEvent(view.get(), &event);
    }
    /// By way of the window: Qt hands on to the parent only what came from outside.
    static void notch(QWidget& on, QPoint where, int notches) { QTest::wheelEvent(on.window()->windowHandle(), on.mapTo(on.window(), where), {0, 120 * notches}); }
    double gain() const { return view->state().position[Gain]; }
    QString played() { return std::exchange(log, {}).join(' '); }

private Q_SLOTS:
    void init() {
        view = std::make_unique<DeviceWidget>(look(), std::vector<ControlInfo>{{.name = "gain", .rest = 0.25}, {.name = "range", .steps = {"low", "mid", "high"}}, {.name = "power", .steps = {"off", "on"}}});
        connect(view.get(), &DeviceWidget::started, this, [this](int control) { log << QString("start%1").arg(control); });
        connect(view.get(), &DeviceWidget::edited, this, [this](int control, double to) { log << QString("%1=%2").arg(control).arg(to); });
        connect(view.get(), &DeviceWidget::finished, this, [this](int control) { log << QString("finish%1").arg(control); });
        view->show();
        log.clear();
    }

    void dragTurnsByDistance() {
        const QPoint knob = at(100, 200);
        QTest::mousePress(view.get(), Qt::LeftButton, {}, knob);
        move(knob - QPoint(0, 50));
        move(knob - QPoint(0, 100));
        QTest::mouseRelease(view.get(), Qt::LeftButton, {}, knob - QPoint(0, 100));
        QCOMPARE(played(), "start0 0=0.5 0=0.75 finish0");
    }

    void shiftDragsFinely() {
        const QPoint knob = at(100, 200);
        QTest::mousePress(view.get(), Qt::LeftButton, Qt::ShiftModifier, knob);
        move(knob - QPoint(0, 100), Qt::ShiftModifier);
        QTest::mouseRelease(view.get(), Qt::LeftButton, Qt::ShiftModifier, knob);
        QCOMPARE(played(), "start0 0=0.3 finish0");
    }

    void doubleClickResets() {
        view->setValue(Gain, 0.9);
        QTest::mouseDClick(view.get(), Qt::LeftButton, {}, at(100, 200));
        QVERIFY(played().endsWith("start0 0=0.25 finish0"));
    }

    void wheelRunEndsAfterARest() {
        notch(*view, at(100, 200), 1);
        view->advance(0.3);
        notch(*view, at(100, 200), 1);
        view->advance(0.3);
        QCOMPARE(played(), "start0 0=0.26 0=0.27");
        view->advance(0.3);
        QCOMPARE(played(), "finish0");
    }

    void slideSwitchGoesToThePointer() {
        QTest::mouseClick(view.get(), Qt::LeftButton, {}, at(300, 150));
        QCOMPARE(played(), "start1 1=1 finish1");
    }

    void lampTakesNoClick() {
        QTest::mouseClick(view.get(), Qt::LeftButton, {}, at(500, 200));
        QCOMPARE(played(), "");
    }

    void engineDoesNotFightTheHand() {
        const QPoint knob = at(100, 200);
        QTest::mousePress(view.get(), Qt::LeftButton, {}, knob);
        move(knob - QPoint(0, 50));
        view->setValue(Gain, 0.1);
        QCOMPARE(gain(), 0.5);
        move(knob - QPoint(0, 100));
        view->setValue(Gain, 0.5);  // the engine repeating the first edit, late
        QTest::mouseRelease(view.get(), Qt::LeftButton, {}, knob);
        QCOMPARE(gain(), 0.75);
        QCOMPARE(played(), "start0 0=0.5 0=0.75 finish0");

        QTest::mousePress(view.get(), Qt::LeftButton, {}, knob);
        view->setValue(Gain, 0.1);
        QTest::mouseRelease(view.get(), Qt::LeftButton, {}, knob);
        QCOMPARE(gain(), 0.1);
    }

    void wheelBesideAControlScrolls() {
        DeviceWidget* device = view.release();
        DeviceScroll scroll(device);
        scroll.resize(device->minimumSizeHint().width() / 2, device->minimumSizeHint().height() + 40);
        scroll.show();
        const Point bare = device->layout().toView.map(Point{200, 50}), knob = device->layout().toView.map(Point{100, 200});
        notch(*device, {qRound(knob.x), qRound(knob.y)}, -1);
        QCOMPARE(scroll.horizontalScrollBar()->value(), 0);
        notch(*device, {qRound(bare.x), qRound(bare.y)}, -1);
        QVERIFY(scroll.horizontalScrollBar()->value() > 0);
    }
};

int main(int argc, char** argv) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);
    DeviceWidgetTest test;
    return QTest::qExec(&test, argc, argv);
}

#include "test_widget.moc"
