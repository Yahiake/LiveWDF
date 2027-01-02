#pragma once

#include "parameter.h"
#include "wheelgesture.h"

#include <QPointer>
#include <QWidget>

#include <optional>
#include <utility>

class QContextMenuEvent;
class QMenu;

// A knob for one parameter: a dial of a fixed size by role, its name in
// capitals above and its value in the mono face below. Drag up or down (along a faceless wide one) or turn the wheel, with
// Shift or Ctrl for fine moves; double-click returns it to its default; a stepped knob lands only
// on its marks. A run of wheel notches is one gesture, as a drag is. While dragging the value shows in a tip over the dial and in the hint bar.
class ParameterKnob : public QWidget {
    Q_OBJECT
public:
    // Dial sizes by role.
    enum Dial { Inspector = 16, Rack = 20, Strip = 24, Device = 36 };

    ParameterKnob(devices::Parameter parameter, QWidget* parent = nullptr);

    const devices::Parameter& parameter() const { return parameter_; }
    double value() const { return value_; }
    bool isDragging() const { return dragging_ || wheel_.isActive(); }
    void setValue(double value);
    // 0 draws nothing, for a knob whose face a picture behind it draws.
    void setDial(int side);
    // The front's knob turns the other way: its value falls clockwise.
    void setReversed(bool reversed) { reversed_ = reversed; }
    // A slide switch the front draws: its handle is where the mouse is along the widget, from the press on.
    void setSlide(Qt::Orientation along) { slide_ = along; }
    // An empty label leaves out the caption; the value still shows when the widget has room for it.
    void setLabel(const QString& label);
    // A small dial with its value to the right, under a column caption the panel draws.
    void showInline() { inline_ = true; setMinimumSize(sizeHint()); }
    // A modulator moves it: a dot in the accent colour.
    void setModulated(bool modulated)
    {
        if (std::exchange(modulated_, modulated) != modulated)
            update();
    }
    // Where that dot is on the dial's rim, 0 to 1 of the travel; beside the dial without one.
    void setModulatedAt(std::optional<double> position)
    {
        if (std::exchange(modulatedAt_, position) != position)
            update();
    }
    void turnBy(double positions);
    // "440", "1.5k", "-6 dB" or a position's printed name, as turned to by hand; anything else is left alone.
    void turnToText(const QString& text);
    void showMenu(QPoint at);
    // Of the two knobs held last in any open window, the one of this parameter.
    static ParameterKnob* lastTurned(const QString& parameter);
    QSize sizeHint() const override;

Q_SIGNALS:
    void gestureStarted();
    void moved(double value);
    void gestureFinished();
    // Offered in the menu only where a slot listens.
    void automationRequested();
    void linkRequested(double value);
    void modulatorLinkRequested(QPoint at);
    // A listener adds what it offers.
    void menuOpening(QMenu& menu);

protected:
    void paintEvent(QPaintEvent* event) override;
    void enterEvent(QEnterEvent* event) override;
    void leaveEvent(QEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void contextMenuEvent(QContextMenuEvent* event) override;

private:
    // Where the knob stands, 0 to 1 clockwise.
    double turnOf(double value) const;
    void turnTo(double turn);
    void noteHeld();
    void slideTo(QPointF at);
    void reset();
    void showHint();
    int valueSize() const;
    int textHeight() const;

    devices::Parameter parameter_;
    QString label_;
    int dial_ = Device;
    double value_ = 0;
    double dragPosition_ = 0;
    QPoint lastAt_;
    bool dragging_ = false, resets_ = false; // a Ctrl+click resets, a Ctrl+drag is fine
    WheelGesture wheel_{*this, [this] { Q_EMIT gestureFinished(); }};
    bool modulated_ = false;
    std::optional<double> modulatedAt_;
    bool inline_ = false;
    bool reversed_ = false;
    std::optional<Qt::Orientation> slide_;
};
