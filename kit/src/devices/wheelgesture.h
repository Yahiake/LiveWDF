#pragma once

#include <QApplication>
#include <QEvent>
#include <QPointer>
#include <QTimer>
#include <QWidget>

#include <functional>

// Makes a run of wheel notches over one control of `widget` one gesture, as a drag is. It ends when the wheel has been
// still for half a second, or before any other input acts.
class WheelGesture : public QObject {
public:
    WheelGesture(QWidget& widget, std::function<void()> finished)
        : widget_(widget)
        , finished_(std::move(finished))
    {
        still_.setInterval(500);
        still_.setSingleShot(true);
        connect(&still_, &QTimer::timeout, this, &WheelGesture::finish);
    }

    bool isActive() const { return still_.isActive(); }
    // Whether the wheel is what turns a control now.
    static bool running() { return running_ && running_->isActive(); }
    // To call on every notch, before it acts; true when it begins a run.
    bool notch(int control = 0)
    {
        if (isActive() && control != control_)
            finish();
        const bool begins = !isActive();
        if (begins)
            qApp->installEventFilter(this);
        control_ = control;
        running_ = this;
        still_.start();
        return begins;
    }

protected:
    bool eventFilter(QObject* watched, QEvent* event) override
    {
        const auto type = event->type();
        if (type == QEvent::MouseButtonPress || type == QEvent::ShortcutOverride
            || (type == QEvent::Wheel && watched != &widget_ && watched->isWidgetType())
            || (type == QEvent::Hide && (watched == &widget_ || watched == widget_.window())))
            finish();
        return false;
    }

private:
    void finish()
    {
        still_.stop();
        qApp->removeEventFilter(this);
        finished_();
    }

    static inline QPointer<WheelGesture> running_;
    QWidget& widget_;
    std::function<void()> finished_;
    QTimer still_;
    int control_ = 0;
};
