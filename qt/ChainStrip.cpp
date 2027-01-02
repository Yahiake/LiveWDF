#include "ChainStrip.h"

#include "iconbutton.h"
#include "style.h"
#include "theme.h"

#include <QApplication>
#include <QHelpEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QScrollBar>
#include <QToolTip>

#include <algorithm>

namespace livewdf::app {
namespace {

constexpr int chipHeight = 62, top = 9, addSide = 22, gap = 3, step = addSide + 2 * gap;
constexpr int target = 24;  // pixels, the least that is easily hit
constexpr int narrowest = 3 * target + 40, widest = 190;

/// Without the maker where it does not fit, then cut off.
QString shortened(QString name, const QFontMetrics& metrics, int width) {
    name.remove(" (DSP)");
    const QString model = name.section(' ', 1);
    return metrics.elidedText(metrics.horizontalAdvance(name) <= width || model.isEmpty() ? name : model, Qt::ElideRight, width);
}

}  // namespace

ChainStrip::ChainStrip(RigModel& rig, QWidget* parent) : QAbstractScrollArea(parent), rig_(rig) {
    setFrameShape(QFrame::NoFrame);
    setFixedHeight(sizeHint().height());
    setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    setFocusPolicy(Qt::NoFocus);
    viewport()->setMouseTracking(true);
    connect(&rig_, &RigModel::chainChanged, this, &ChainStrip::fit);
    connect(&rig_, &RigModel::unitChanged, viewport(), qOverload<>(&QWidget::update));
}

int ChainStrip::chipWidth() const {
    return std::clamp((viewport()->width() - step) / std::max(1, count()) - step, narrowest, widest);
}

void ChainStrip::fit() {
    pressed_ = hovered_ = {}, dragging_ = false;
    horizontalScrollBar()->setRange(0, std::max(0, step + count() * (chipWidth() + step) - viewport()->width()));
    horizontalScrollBar()->setPageStep(viewport()->width());
    viewport()->update();
}

QRect ChainStrip::partRect(Part part, int at, int mode) const {
    const int left = at * (chipWidth() + step) - horizontalScrollBar()->value();
    if (part == Part::Add)
        return {left + gap, top + (chipHeight - addSide) / 2, addSide, addSide};
    const QRect chip(left + step, top, chipWidth(), chipHeight);
    switch (part) {
    case Part::Remove: return {chip.right() - 26, chip.top() + 3, target, target};
    case Part::Bypass: return {chip.right() - 50, chip.top() + 3, target, target};
    case Part::Mode: {
        const int each = (chip.width() - 40) / 3;
        return {chip.left() + 6 + mode * each, chip.bottom() - 30, each, target};
    }
    default: return chip;
    }
}

ChainStrip::Target ChainStrip::targetAt(QPoint at) const {
    for (int i = 0; i <= count(); ++i) {
        if (partRect(Part::Add, i).contains(at))
            return {Part::Add, i};
        if (i == count() || !partRect(Part::Chip, i).contains(at))
            continue;
        for (const Part part : {Part::Remove, Part::Bypass})
            if (partRect(part, i).contains(at))
                return {part, i};
        for (int mode = 0; mode < 3; ++mode)
            if (partRect(Part::Mode, i, mode).contains(at))
                return {Part::Mode, i, mode};
        return {Part::Chip, i};
    }
    return {};
}

void ChainStrip::select(int at) {
    selected_ = at;
    if (at >= 0) {
        const QRect chip = partRect(Part::Chip, at).adjusted(-step, 0, step, 0);
        const int over = std::max(0, chip.right() - viewport()->width());
        horizontalScrollBar()->setValue(horizontalScrollBar()->value() + (chip.left() < 0 ? chip.left() : over));
    }
    viewport()->update();
}

int ChainStrip::landing() const {
    int to = 0;
    for (int i = 0; i < count(); ++i)
        to += i != pressed_.at && partRect(Part::Chip, i).center().x() < pointer_.x();
    return to;
}

void ChainStrip::drawChip(QPainter& g, const QRect& chip, int at) const {
    const Unit& unit = rig_.units()[std::size_t(at)];
    const bool lit = at == selected_, under = hovered_.at == at && hovered_.part != Part::Add;
    g.setPen(QPen(theme().color(lit ? "color.accent.default" : "color.border.default"), lit ? 2 : 1));
    g.setBrush(theme().color(under ? "color.surface.hover" : "color.surface.default"));
    g.drawRoundedRect(QRectF(chip).adjusted(1, 1, -1, -1), 5, 5);

    g.setPen(Qt::NoPen), g.setBrush(theme().color("color.text.muted"));
    for (int dot = 0; dot < 6; ++dot)
        g.drawEllipse(QPointF(chip.left() + 8 + 4 * (dot % 2), chip.top() + 11 + 4 * (dot / 2)), 1, 1);

    const QRect name(chip.left() + 18, chip.top() + 5, partRect(Part::Bypass, at).left() - chip.left() - 20, 20);
    QFont font = this->font();
    font.setWeight(QFont::Medium);
    g.setFont(font);
    g.setPen(theme().color(unit.bypassed ? "color.text.disabled" : "color.text.primary"));
    g.drawText(name, Qt::AlignVCenter, shortened(unit.name, QFontMetrics(font), name.width()));

    const QRectF lamp = QRectF(partRect(Part::Bypass, at)).adjusted(7, 7, -7, -7);
    g.setPen(QPen(theme().color(unit.bypassed ? "color.text.muted" : "color.accent.default"), 1.5));
    g.setBrush(unit.bypassed ? QBrush(Qt::NoBrush) : theme().color("color.accent.default"));
    g.drawEllipse(lamp);
    const bool remove = hovered_ == Target{Part::Remove, at};
    g.drawPixmap(partRect(Part::Remove, at).adjusted(5, 5, -5, -5), tintedIcon("close", 14, theme().color(remove ? "color.text.primary" : "color.text.muted"), devicePixelRatioF()));

    drawSegmented(g, partRect(Part::Mode, at, 0).united(partRect(Part::Mode, at, 2)), {"Lite", "Auto", "Full"}, int(unit.mode));
    font.setFamilies(theme().families("font.family.value"));
    font.setPixelSize(theme().metric("font.size.sm"));
    g.setFont(font);
    g.setPen(theme().color(unit.cost > 0.3 ? "color.status.warning" : "color.text.secondary"));
    g.drawText(QRect(chip.right() - 36, partRect(Part::Mode, at).top(), 31, target), Qt::AlignVCenter | Qt::AlignRight, QString("%1%").arg(std::max(1., unit.cost * 100), 0, 'f', 0));
}

void ChainStrip::paintEvent(QPaintEvent*) {
    QPainter g(viewport());
    g.setRenderHint(QPainter::Antialiasing);
    g.fillRect(viewport()->rect(), theme().color("color.bg.panel"));
    for (int i = 0; i <= count(); ++i) {
        const bool under = hovered_ == Target{Part::Add, i};
        const QRect add = partRect(Part::Add, i);
        g.setPen(theme().color(under ? "color.accent.default" : "color.border.strong")), g.setBrush(Qt::NoBrush);
        g.drawEllipse(QRectF(add).adjusted(1, 1, -1, -1));
        g.drawPixmap(add.adjusted(4, 4, -4, -4), tintedIcon("add", addSide - 8, theme().color(under ? "color.accent.default" : "color.icon.default"), devicePixelRatioF()));
        if (i < count() && !(dragging_ && i == pressed_.at))
            drawChip(g, partRect(Part::Chip, i), i);
    }
    if (!dragging_)
        return;
    const int to = landing(), slot = to + (to >= pressed_.at);
    g.fillRect(QRect(partRect(Part::Add, slot).center().x() - 1, top, 3, chipHeight), theme().color("color.accent.default"));
    g.setOpacity(0.85);
    g.translate(pointer_.x() - pressedAt_.x(), 0);
    drawChip(g, partRect(Part::Chip, pressed_.at), pressed_.at);
}

void ChainStrip::mousePressEvent(QMouseEvent* event) {
    if (event->button() != Qt::LeftButton)
        return;
    pressed_ = targetAt(event->position().toPoint());
    pressedAt_ = pointer_ = event->position().toPoint();
    if (pressed_.part == Part::Chip)
        Q_EMIT chosen(pressed_.at);
}

void ChainStrip::mouseMoveEvent(QMouseEvent* event) {
    pointer_ = event->position().toPoint();
    hovered_ = targetAt(pointer_);
    if (pressed_.part == Part::Chip && (pointer_ - pressedAt_).manhattanLength() >= QApplication::startDragDistance())
        dragging_ = true;
    viewport()->setCursor(dragging_ ? Qt::ClosedHandCursor : hovered_.part == Part::None ? Qt::ArrowCursor : Qt::PointingHandCursor);
    viewport()->update();
}

void ChainStrip::mouseReleaseEvent(QMouseEvent* event) {
    if (event->button() != Qt::LeftButton)
        return;
    pointer_ = event->position().toPoint();
    const Target let = pressed_;
    const int to = dragging_ ? landing() : let.at;
    const bool clicked = targetAt(pointer_) == let;
    pressed_ = {}, dragging_ = false;
    viewport()->update();
    if (let.part == Part::Chip && to != let.at)
        return rig_.move(let.at, to);
    if (!clicked)
        return;
    switch (let.part) {
    case Part::Add: return Q_EMIT addRequested(let.at);
    case Part::Remove: return rig_.remove(let.at);
    case Part::Bypass: return rig_.setBypassed(let.at, !rig_.units()[std::size_t(let.at)].bypassed);
    case Part::Mode: return rig_.setMode(let.at, Mode(let.mode));
    default: return;
    }
}

void ChainStrip::wheelEvent(QWheelEvent* event) {
    const QPoint turned = event->angleDelta();
    horizontalScrollBar()->setValue(horizontalScrollBar()->value() - (turned.y() != 0 ? turned.y() : turned.x()));
}

void ChainStrip::leaveEvent(QEvent*) {
    hovered_ = {};
    viewport()->update();
}

void ChainStrip::resizeEvent(QResizeEvent*) { fit(), select(selected_); }

bool ChainStrip::viewportEvent(QEvent* event) {
    if (event->type() != QEvent::ToolTip)
        return QAbstractScrollArea::viewportEvent(event);
    const auto* help = static_cast<QHelpEvent*>(event);
    const Target over = targetAt(help->pos());
    const QString tip = over.part == Part::Add ? "Add a device here" : over.part == Part::Remove ? "Remove (Delete)" : over.part == Part::Bypass ? "Bypass" : over.part == Part::Chip ? rig_.units()[std::size_t(over.at)].name : QString();
    QToolTip::showText(help->globalPos(), tip, this);
    return true;
}

}  // namespace livewdf::app
