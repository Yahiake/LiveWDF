#include "DeviceWidget.h"

#include "QtPainter.h"

#include <QApplication>
#include <QMouseEvent>
#include <QPainter>
#include <QPixmapCache>
#include <QScrollBar>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace livewdf::view {
namespace {

constexpr int frame = 16;  // ms

/// Shift turns finely, Alt resets, Ctrl does either.
Event eventOf(Event::Type type, QPointF at, Qt::KeyboardModifiers keys) {
    const bool control = keys & Qt::ControlModifier;
    return {.type = type, .at = {at.x(), at.y()}, .fine = control || keys & Qt::ShiftModifier, .reset = control || keys & Qt::AltModifier};
}

}  // namespace

DeviceWidget::DeviceWidget(Look look, std::vector<ControlInfo> controls, QWidget* parent)
    : QWidget(parent), drawn_(std::move(look)), controls_(std::move(controls)), crop_(drawn_.amp() ? Crop::Panel : Crop::Whole) {
    // A control without a law of its own reads what is printed round it.
    for (const Item& item : drawn_.items)
        for (ControlInfo& control : controls_)
            if (control.law.empty() && item.scale.size() > 1 && std::ranges::find(item.controls, control.name) != item.controls.end())
                control.law = item.scale, control.unit = item.unit;
    for (const ControlInfo& control : controls_)
        state_.position.push_back(control.rest);
    // The still layers of one big synth on a fine screen are more than Qt's whole default.
    QPixmapCache::setCacheLimit(std::max(QPixmapCache::cacheLimit(), 128 * 1024));
    setMouseTracking(true);
    connect(&timer_, &QTimer::timeout, this, [this] { advance(double(clock_.restart()) / 1000); });
    adopt(drawn_);
    resize(sizeHint());
    fit();  // Qt tells a hidden widget of its size only once it shows
}

void DeviceWidget::adopt(const Look& look) {
    look_ = look;
    const Size least = readableSize(look_, controls_, measureText, crop_);
    least_ = {int(std::ceil(least.w)), int(std::ceil(least.h))};
    updateGeometry();
}

double DeviceWidget::tightest(double share) const {
    return (readableSize(look_, controls_, measureText, crop_, share).w - 2 * margin) / (least_.width() - 2 * margin);
}

void DeviceWidget::setFront(Front front) {
    feed({.type = Event::Type::Cancel});
    std::optional<Look> fitted;
    try {
        if (front.record)
            fitted = front.record->apply(drawn_);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "device view: %s is drawn, not photographed: %s\n", drawn_.id.c_str(), error.what());
        front = {};
    }
    if (fitted || look_.photographed) {
        adopt(fitted.value_or(drawn_));
        fit();
    }
    front_ = std::move(front);
    update();
}

QSize DeviceWidget::sizeHint() const {
    const Size natural = naturalSize(look_, crop_);
    return QSize(int(natural.w), int(natural.h)).expandedTo(least_);
}

void DeviceWidget::setValue(int control, double position) {
    if (const auto held = sent_.find(control); held != sent_.end()) {
        if (std::ranges::none_of(held->second, [&](double sent) { return std::abs(sent - position) < 1e-4; }))
            waiting_[control] = position;
        return;
    }
    state_.position[std::size_t(control)] = position;
    refresh();
}

void DeviceWidget::change(const std::function<void(State&)>& to) {
    to(state_);
    refresh();
}

void DeviceWidget::advance(double seconds) {
    feed({.type = Event::Type::Tick, .amount = seconds});
    const auto stale = tick(layout_, look_, seconds);
    for (const Rect& r : stale)
        update(QRectF(r.x, r.y, r.w, r.h).toAlignedRect());
    if (stale.empty() && !gestures_.scrolling())
        timer_.stop();
}

void DeviceWidget::feed(const Event& event) {
    const auto actions = gestures_.handle(event, {layout_, look_, controls_, state_});
    for (const Action& action : actions)
        act(action);
    if (!actions.empty())
        refresh();
}

void DeviceWidget::act(const Action& action) {
    const auto itemAt = [&](int item) -> const Item& { return look_.items[std::size_t(item)]; };
    switch (action.type) {
    case Action::Type::Started:
        if (action.target >= 0)
            sent_[action.target];
        return Q_EMIT started(action.target);
    case Action::Type::Edited:
        state_.position[std::size_t(action.target)] = action.position;
        sent_[action.target].push_back(action.position);
        waiting_.erase(action.target);
        return Q_EMIT edited(action.target, action.position);
    case Action::Type::Finished:
        release();
        return Q_EMIT finished(action.target);
    case Action::Type::NoteOn:
        state_.notes.push_back(action.target);
        return Q_EMIT noteOn(action.target);
    case Action::Type::NoteOff:
        std::erase(state_.notes, action.target);
        return Q_EMIT noteOff(action.target);
    case Action::Type::Menu:
        return Q_EMIT menuRequested(action.target, mapToGlobal(QPointF(action.at.x, action.at.y)).toPoint());
    case Action::Type::Plugged:
        state_.cords.push_back(action.cord);
        return Q_EMIT plugged(QString::fromStdString(itemAt(action.cord.out).output), QString::fromStdString(itemAt(action.cord.in).input));
    case Action::Type::Unplugged:
        std::erase(state_.cords, action.cord);
        return Q_EMIT unplugged(QString::fromStdString(itemAt(action.cord.out).output), QString::fromStdString(itemAt(action.cord.in).input));
    case Action::Type::Hover:
        state_.hovered = action.target;
        if (action.target < 0)
            return unsetCursor();
        const Cursor cursor = layout_.hits[std::size_t(action.target)].cursor;
        return setCursor(cursor == Cursor::Vertical ? Qt::SizeVerCursor : cursor == Cursor::Horizontal ? Qt::SizeHorCursor : Qt::PointingHandCursor);
    }
}

void DeviceWidget::release() {
    for (const auto& [control, position] : waiting_)
        state_.position[std::size_t(control)] = position;
    waiting_.clear();
    sent_.clear();
}

void DeviceWidget::refresh() {
    for (const Rect& r : pose(layout_, look_, state_))
        update(QRectF(r.x, r.y, r.w, r.h).toAlignedRect());
    if (!timer_.isActive()) {
        clock_.start();
        timer_.start(frame);
    }
    tell();
}

void DeviceWidget::tell() {
    const int control = state_.hovered < 0 ? -1 : layout_.hits[std::size_t(state_.hovered)].control;
    std::pair<int, QString> now{control, {}};
    if (control >= 0)
        now.second = QString::fromStdString(readingOf(controls_[std::size_t(control)], state_.position[std::size_t(control)]));
    if (now != std::exchange(told_, now))
        Q_EMIT hovered(now.first, now.second);
}

bool DeviceWidget::event(QEvent* event) {
    switch (event->type()) {
    // The release may never come.
    case QEvent::Hide: case QEvent::WindowDeactivate: case QEvent::EnabledChange: feed({.type = Event::Type::Cancel}); break;
    case QEvent::Leave: feed({.type = Event::Type::Leave}); break;
    default: break;
    }
    return QWidget::event(event);
}

void DeviceWidget::paintEvent(QPaintEvent*) {
    QPainter g(this);
    QtPainter painter(g);
    draw(painter, look_, layout_, {}, front_);
}

void DeviceWidget::fit() {
    layout_ = place(look_, controls_, {double(width()), double(height())}, measureText, crop_);
    refresh();
    tick(layout_, look_, 60);
}

void DeviceWidget::mouse(Event::Type type, const QMouseEvent& from) {
    Event event = eventOf(type, from.position(), from.modifiers());
    event.secondary = from.button() == Qt::RightButton;
    if (type != Event::Type::Move && !event.secondary && from.button() != Qt::LeftButton)
        return;
    if (type != Event::Type::Move)
        change([&](State& state) { state.pressed = type == Event::Type::Release || event.secondary ? -1 : hitAt(layout_, event.at); });
    feed(event);
}

void DeviceWidget::mousePressEvent(QMouseEvent* event) { mouse(Event::Type::Press, *event); }
void DeviceWidget::mouseMoveEvent(QMouseEvent* event) { mouse(Event::Type::Move, *event); }
void DeviceWidget::mouseReleaseEvent(QMouseEvent* event) { mouse(Event::Type::Release, *event); }
void DeviceWidget::mouseDoubleClickEvent(QMouseEvent* event) { mouse(Event::Type::DoubleClick, *event); }

void DeviceWidget::wheelEvent(QWheelEvent* from) {
    Event event = eventOf(Event::Type::Scroll, from->position(), from->modifiers());
    event.amount = from->angleDelta().y() / 120.;
    if (event.amount != 0)
        feed(event);
    from->setAccepted(event.amount != 0 && !sent_.empty());
}

DeviceScroll::DeviceScroll(DeviceWidget* device, QWidget* parent) : QScrollArea(parent) {
    setFrameShape(QFrame::NoFrame);
    setWidgetResizable(true);
    setWidget(device);
}

void DeviceScroll::wheelEvent(QWheelEvent* event) {
    QScrollBar* across = horizontalScrollBar();
    if (event->angleDelta().y() == 0 || across->maximum() <= verticalScrollBar()->maximum())
        return QScrollArea::wheelEvent(event);
    across->setValue(across->value() - event->angleDelta().y() * QApplication::wheelScrollLines() * across->singleStep() / 120);
}

}  // namespace livewdf::view
