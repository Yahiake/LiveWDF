#include "RigView.h"

#include "QtPainter.h"

#include <QApplication>
#include <QPainter>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>

namespace livewdf::view {

RigView::RigView(QWidget* parent) : QWidget(parent) {
    for (QScrollBar* bar : {&back_, &board_, &down_}) {
        bar->setStyleSheet("QScrollBar { background: transparent; } QScrollBar::handle { background: #6a6d73; border-radius: 3px; margin: 2px; min-width: 40px; min-height: 40px; }"
                           "QScrollBar::add-line, QScrollBar::sub-line { width: 0; height: 0; }");
        connect(bar, &QScrollBar::valueChanged, this, &RigView::arrange);
    }
}

void RigView::setChain(std::vector<RigDevice> chain) {
    qDeleteAll(devices_);
    devices_.clear(), chain_.clear();
    selected_ = -1;
    for (RigDevice& unit : chain) {
        if (unit.front.record && unit.front.record->jacks)
            unit.jacks = *unit.front.record->jacks;
        auto* device = new DeviceWidget(std::move(unit.look), std::move(unit.controls), this);
        device->setFront(std::move(unit.front));
        device->installEventFilter(this);
        device->show();
        const QSizeF least = device->minimumSizeHint() - QSizeF(2 * margin, 2 * margin).toSize();
        const Rect& face = device->layout().extent;
        chain_.push_back({unit.kind, {face.w, face.h}, {least.width(), least.height()}, unit.jacks, device->tightest(tightest)});
        devices_.push_back(device);
    }
    back_.raise(), board_.raise(), down_.raise();
    arrange();
}

void RigView::arrange() {
    if (chain_.empty())
        return update();
    scene_ = placeRig(chain_, {double(width()), double(height())}, back_.value(), board_.value(), firstPedalAt_);
    {
        const QSignalBlocker quiet(down_);
        down_.setRange(0, int(std::ceil(scene_.height)) - height());
        down_.setPageStep(height());
        down_.setGeometry(width() - 10, 0, 10, height());
        down_.setVisible(down_.maximum() > 0);
    }
    for (std::size_t i = 0; i < devices_.size(); ++i) {
        const Rect& face = scene_.units[i].face;
        devices_[i]->setGeometry(QRectF(face.x, face.y - down_.value(), face.w, face.h).adjusted(-margin, -margin, margin, margin).toRect());
    }
    for (const auto& [bar, lane, y] : {std::tuple(&back_, &scene_.back, 0.), std::tuple(&board_, &scene_.board, scene_.board.area.bottom() - 10)}) {
        const QSignalBlocker quiet(bar);
        bar->setRange(0, int(lane->furthest()));
        bar->setPageStep(int(lane->area.w));
        bar->setValue(int(lane->scroll));
        bar->setGeometry(0, int(y) - down_.value(), width(), 10);
        bar->setVisible(lane->furthest() > 0);
    }
    const double ratio = devicePixelRatioF();
    room_ = QPixmap((QSizeF(width(), scene_.height) * ratio).toSize());
    room_.setDevicePixelRatio(ratio);
    QPainter g(&room_);
    QtPainter painter(g);
    draw(painter, scene_, selected_);
    update();
}

void RigView::select(int index) {
    const bool other = index != std::exchange(selected_, index);
    reveal();
    if (other)
        Q_EMIT selected(index);
}

void RigView::reveal() {
    if (selected_ >= 0) {
        const auto& unit = scene_.units[std::size_t(selected_)];
        QScrollBar& bar = unit.onBoard ? board_ : back_;
        constexpr double room = 40;
        const double left = unit.face.x - room, right = unit.face.right() + room - width();
        const QSignalBlocker quiet(&bar);
        bar.setValue(bar.value() + int(left < 0 ? left : std::clamp(right, 0., std::max(0., left))));
        const QSignalBlocker still(down_);
        down_.setValue(std::min(std::max(down_.value(), int(unit.face.bottom() + room) - height()), int(unit.face.y)));
    }
    arrange();
}

bool RigView::eventFilter(QObject* watched, QEvent* event) {
    // Once the hand lets go: a unit that slid off under the pointer would take the knob along.
    if (event->type() == QEvent::MouseButtonRelease)
        QMetaObject::invokeMethod(watched, [this, watched] { select(int(std::ranges::find(devices_, watched) - devices_.begin())); }, Qt::QueuedConnection);
    return QWidget::eventFilter(watched, event);
}

void RigView::paintEvent(QPaintEvent*) { QPainter(this).drawPixmap(0, -down_.value(), room_); }

void RigView::resizeEvent(QResizeEvent*) { arrange(); }

void RigView::wheelEvent(QWheelEvent* event) {
    QScrollBar& lane = event->position().y() + down_.value() < scene_.board.area.y ? back_ : board_;
    const QPoint turned = event->angleDelta();
    QScrollBar& bar = down_.maximum() > 0 && turned.y() != 0 ? down_ : lane;
    bar.setValue(bar.value() - (turned.y() != 0 ? turned.y() : turned.x()));
}

}  // namespace livewdf::view
