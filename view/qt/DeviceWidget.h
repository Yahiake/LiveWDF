#pragma once

// One device to be worked with the mouse. What the hand does comes out as signals; what the engine says goes in through setValue()
// and change(). Undo, tips, menus and a field to type in are the app's.

#include "core/Draw.h"
#include "core/Gestures.h"

#include <QElapsedTimer>
#include <QScrollArea>
#include <QTimer>
#include <QWidget>

namespace livewdf::view {

class DeviceWidget final : public QWidget {
    Q_OBJECT

public:
    DeviceWidget(Look look, std::vector<ControlInfo> controls, QWidget* parent = nullptr);

    /// From the engine. While the hand is on the control it waits: the last one is shown on letting go, unless it only repeats
    /// what the hand had sent or the hand moved on after it.
    void setValue(int control, double position);
    /// Everything else that shows: meters, notes, cords, idle controls, the display.
    void change(const std::function<void(State&)>& to);

    void setFront(Front front);

    const std::vector<ControlInfo>& controls() const { return controls_; }
    const State& state() const { return state_; }
    const Layout& layout() const { return layout_; }

    QSize sizeHint() const override;
    /// The smallest readable size.
    QSize minimumSizeHint() const override { return least_; }
    /// Of the face at that size, the smallest share its names still have room at, down to what is asked.
    double tightest(double share) const;

    /// Moves the needles and ends a run of the wheel: what the widget's own timer calls, and a test with a clock of its own.
    void advance(double seconds);

Q_SIGNALS:
    void started(int control);  // -1: cords
    void edited(int control, double position);
    void finished(int control);
    void noteOn(int note);
    void noteOff(int note);
    void menuRequested(int control, const QPoint& global);
    void plugged(const QString& output, const QString& input);
    void unplugged(const QString& output, const QString& input);
    /// The control under the pointer and what it reads, also as it changes; -1 when there is none.
    void hovered(int control, const QString& reading);

protected:
    bool event(QEvent* event) override;
    void paintEvent(QPaintEvent* event) override;
    void resizeEvent(QResizeEvent*) override { fit(); }
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

private:
    void feed(const Event& event);
    void mouse(Event::Type type, const QMouseEvent& event);
    void act(const Action& action);
    void release();
    void fit();
    void refresh();
    void tell();

    void adopt(const Look& look);

    Look drawn_, look_;  // as its file has it, and as its front does
    std::vector<ControlInfo> controls_;
    Crop crop_;
    QSize least_;
    Layout layout_;
    State state_;
    Gestures gestures_;
    Front front_;
    std::map<int, std::vector<double>> sent_;  // by the controls in the hand
    std::map<int, double> waiting_;
    std::pair<int, QString> told_{-1, {}};
    QTimer timer_;
    QElapsedTimer clock_;
};

/// Scrolls a device that has more readable size than there is room. The wheel scrolls where no control takes it, and
/// sideways when that is the longer way.
class DeviceScroll final : public QScrollArea {
public:
    explicit DeviceScroll(DeviceWidget* device, QWidget* parent = nullptr);

protected:
    void wheelEvent(QWheelEvent* event) override;
};

}  // namespace livewdf::view
