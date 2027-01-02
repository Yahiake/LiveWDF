#include "parameterknob.h"

#include "edittarget.h"
#include "inlineeditor.h"
#include "faceplate.h"
#include "style.h"
#include "theme.h"
#include "theme/skin.h"

#include <QApplication>
#include <QContextMenuEvent>
#include <QMenu>
#include <QMetaMethod>
#include <QMouseEvent>
#include <QPainter>
#include <QRegularExpression>
#include <QStatusTipEvent>
#include <QtMath>

namespace {

// Pixels of vertical drag across the whole range, normal and with Shift or Ctrl.
constexpr double dragSpan = 200;
constexpr double fineDragSpan = 2000;
constexpr int inlineDial = 22;

std::array<QPointer<ParameterKnob>, 2> heldLast;

} // namespace

ParameterKnob::ParameterKnob(devices::Parameter parameter, QWidget* parent)
    : QWidget(parent)
    , parameter_(std::move(parameter))
    , label_(parameter_.name)
    , value_(parameter_.defaultValue)
{
    setObjectName(parameter_.id);
    setAccessibleName(parameter_.name);
    setCursor(Qt::SizeVerCursor);
    setValue(value_);
}

void ParameterKnob::setValue(double value)
{
    const bool changed = std::exchange(value_, value) != value;
    setStatusTip(QStringLiteral("%1: %2").arg(parameter_.name, parameter_.format(value)));
    if (changed && underMouse())
        showHint();
    update();
}

void ParameterKnob::setDial(int side)
{
    dial_ = side;
    updateGeometry();
    update();
}

void ParameterKnob::setLabel(const QString& label)
{
    label_ = label;
    updateGeometry();
    update();
}

int ParameterKnob::valueSize() const
{
    return theme().metric(dial_ > Device ? QStringLiteral("font.size.lg") : QStringLiteral("font.size.sm"));
}

int ParameterKnob::textHeight() const
{
    return valueSize() + 6;
}

QSize ParameterKnob::sizeHint() const
{
    QFont caption = font();
    caption.setPixelSize(theme().metric(QStringLiteral("font.size.xs")));
    caption.setWeight(QFont::DemiBold);
    caption.setLetterSpacing(QFont::PercentageSpacing, 107);
    QFont value = font();
    value.setFamilies(theme().families(QStringLiteral("font.family.value")));
    value.setPixelSize(valueSize());
    int widest = 0;
    for (const double at : {parameter_.min, parameter_.max, parameter_.defaultValue})
        widest = std::max(widest, QFontMetrics(value).horizontalAdvance(parameter_.format(at)));
    if (inline_) {
        // Values between the ends run longer than the ends: 33.3%, 0.0067 s.
        for (const double share : {3, 300})
            widest = std::max(widest, QFontMetrics(value).horizontalAdvance(parameter_.format(parameter_.max / share)));
        return {inlineDial + 6 + widest, inlineDial + 4};
    }
    widest = std::max(widest, QFontMetrics(caption).horizontalAdvance(label_.toUpper()));
    return {std::max(dial_ + 12, widest + 8), (label_.isEmpty() ? 0 : textHeight()) + dial_ + 8 + textHeight()};
}

void ParameterKnob::paintEvent(QPaintEvent*)
{
    if (!dial_)
        return;
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    const int text = textHeight();
    const int caption = label_.isEmpty() || inline_ ? 0 : text;
    const bool valueShown = inline_ || height() >= caption + dial_ + 4 + text;
    const qreal side = inline_ ? inlineDial : std::min<qreal>(dial_, std::min(width(), height()) - 2);
    const qreal top = inline_ || !valueShown ? (height() - side) / 2 : caption + 4;
    const QRectF dial(inline_ ? 1 : (width() - side) / 2, top, side, side);
    // Qt counts angles counter-clockwise from three o'clock; the sweep is 270 degrees clockwise
    // from bottom left.
    const auto angleAt = [](double position) { return 225 - position * 270; };
    if (parameter_.stepped() && side >= qreal(Device)) {
        painter.setPen(QPen(face::ink(*this, theme().color(QStringLiteral("color.text.muted"))), 1.5));
        for (const double mark : parameter_.marks) {
            const double angle = qDegreesToRadians(angleAt(parameter_.position(mark)));
            const QPointF direction(std::cos(angle), -std::sin(angle));
            painter.drawLine(dial.center() + direction * (side / 2 + 1), dial.center() + direction * (side / 2 + 4));
        }
    }
    const QList<QPointF>& printed = parameter_.printed;
    const double lowest = printed.isEmpty() ? parameter_.min : printed.front().y(), highest = printed.isEmpty() ? parameter_.max : printed.back().y();
    const bool bipolar = lowest < 0 && highest == -lowest;
    const KnobState state = !isEnabled() ? KnobState::Disabled : dragging_ ? KnobState::Drag : underMouse() ? KnobState::Hover : KnobState::Idle;
    // A solid knob fills the room that the flat one leaves around its ring.
    const qreal grown = !Skin::current().real() || (parameter_.stepped() && !inline_) ? 0 : inline_ ? std::clamp((height() - side) / 2, 0.0, 1.0) : valueShown ? 3 : 0;
    const QRectF cap = dial.adjusted(-grown, -grown, grown, grown);
    if (!face::knob(painter, *this, cap, parameter_.position(value_), state))
        drawKnob(painter, cap, parameter_.position(value_), bipolar, state);
    if (modulated_) {
        painter.setPen(Qt::NoPen);
        painter.setBrush(theme().color(QStringLiteral("color.accent.default")));
        const double angle = qDegreesToRadians(angleAt(modulatedAt_.value_or(0)));
        painter.drawEllipse(modulatedAt_ ? dial.center() + QPointF(std::cos(angle), -std::sin(angle)) * (side / 2) : QPointF(dial.right(), dial.top()), 2.5, 2.5);
    }

    if (dragging_ && caption)
        drawValueTip(painter, QPointF(width() / 2.0, caption + 2), parameter_.format(value_));
    else if (caption) {
        painter.save();
        painter.setFont(captionFont(painter.font()));
        face::print(painter, *this, QRectF(0, 0, width(), caption), Qt::AlignCenter, label_, theme().color(QStringLiteral("color.text.muted")));
        painter.restore();
    }
    if (!valueShown)
        return;
    QFont font = painter.font();
    font.setPixelSize(valueSize());
    font.setWeight(QFont::Normal);
    font.setFamilies(theme().families(QStringLiteral("font.family.value")));
    painter.setFont(font);
    const QRectF value = inline_ ? QRectF(dial.right() + 6, 0, width() - dial.right() - 6, height()) : QRectF(0, dial.bottom() + 4, width(), text);
    face::print(painter, *this, value, inline_ ? Qt::AlignLeft | Qt::AlignVCenter : Qt::AlignCenter, painter.fontMetrics().elidedText(parameter_.format(value_), Qt::ElideRight, width()),
                theme().color(QLatin1StringView(isEnabled() ? "color.text.primary" : "color.text.disabled")));
}

void ParameterKnob::enterEvent(QEnterEvent*)
{
    update();
}

void ParameterKnob::leaveEvent(QEvent*)
{
    update();
}

void ParameterKnob::mousePressEvent(QMouseEvent* event)
{
    if (event->button() != Qt::LeftButton)
        return;
    resets_ = event->modifiers() & Qt::ControlModifier;
    if (event->modifiers() & Qt::AltModifier || (slide_ && resets_))
        return reset();
    dragging_ = true;
    noteHeld();
    dragPosition_ = turnOf(value_);
    lastAt_ = event->position().toPoint();
    Q_EMIT gestureStarted();
    if (slide_)
        slideTo(event->position());
    update();
}

void ParameterKnob::mouseMoveEvent(QMouseEvent* event)
{
    if (!dragging_)
        return;
    if (slide_)
        return slideTo(event->position());
    const QPoint at = event->position().toPoint();
    resets_ = resets_ && at == lastAt_;
    const double span = event->modifiers() & (Qt::ShiftModifier | Qt::ControlModifier) ? fineDragSpan : dragSpan;
    // A round knob drawn on a panel may come out a pixel wider than high; only a slider lies on its side.
    dragPosition_ = std::clamp(dragPosition_ + (!dial_ && width() > height() + 1 ? at.x() - lastAt_.x() : lastAt_.y() - at.y()) / span, 0.0, 1.0);
    lastAt_ = at;
    turnTo(dragPosition_);
}

void ParameterKnob::mouseReleaseEvent(QMouseEvent*)
{
    if (!dragging_)
        return;
    dragging_ = false;
    if (std::exchange(resets_, false) && value_ != parameter_.defaultValue)
        Q_EMIT moved(parameter_.defaultValue);
    Q_EMIT gestureFinished();
    update();
}

void ParameterKnob::mouseDoubleClickEvent(QMouseEvent* event)
{
    if (slide_)
        return mousePressEvent(event);
    reset();
}

void ParameterKnob::reset()
{
    Q_EMIT gestureStarted();
    if (value_ != parameter_.defaultValue)
        Q_EMIT moved(parameter_.defaultValue);
    Q_EMIT gestureFinished();
}

void ParameterKnob::wheelEvent(QWheelEvent* event)
{
    const int notches = event->angleDelta().y() / 120;
    const double step = parameter_.stepped() ? 1.0 / double(std::max<qsizetype>(1, parameter_.marks.size() - 1))
        : event->modifiers() & (Qt::ShiftModifier | Qt::ControlModifier) ? 0.001
                                                  : 0.01;
    if (!dragging_ && wheel_.notch()) {
        dragPosition_ = turnOf(value_);
        Q_EMIT gestureStarted();
    }
    dragPosition_ = std::clamp(dragPosition_ + notches * step, 0.0, 1.0);
    turnTo(dragPosition_);
}

void ParameterKnob::turnBy(double positions)
{
    Q_EMIT gestureStarted();
    turnTo(turnOf(value_) + positions);
    Q_EMIT gestureFinished();
}

void ParameterKnob::turnToText(const QString& text)
{
    static const QRegularExpression number(QStringLiteral("^([-+]?\\d*[.,]?\\d+)\\s*(k?)"), QRegularExpression::CaseInsensitiveOption);
    const qsizetype label = parameter_.labels.indexOf(text, 0, Qt::CaseInsensitive);
    const QRegularExpressionMatch typed = number.match(text);
    if (label < 0 && !typed.hasMatch())
        return;
    double value = label >= 0 ? parameter_.marks.value(label) : typed.captured(1).replace(u',', u'.').toDouble() * (typed.capturedLength(2) ? 1000 : 1);
    if (parameter_.logarithmic)
        value = std::max(value, 1e-9);
    Q_EMIT gestureStarted();
    turnTo(turnOf(label >= 0 ? value : parameter_.value(parameter_.positionOf(value))));
    Q_EMIT gestureFinished();
}

ParameterKnob* ParameterKnob::lastTurned(const QString& parameter)
{
    const auto knob = std::ranges::find_if(heldLast, [&](const auto& each) { return each && each->parameter_.id == parameter; });
    return knob == heldLast.end() ? nullptr : knob->data();
}

void ParameterKnob::noteHeld()
{
    if (heldLast[0] != this)
        heldLast = {this, heldLast[0]};
}

void ParameterKnob::contextMenuEvent(QContextMenuEvent* event)
{
    showMenu(event->globalPos());
}

void ParameterKnob::showMenu(QPoint at)
{
    QMenu menu;
    menu.addAction(tr("Reset"), this, &ParameterKnob::reset);
    if (isSignalConnected(QMetaMethod::fromSignal(&ParameterKnob::automationRequested)))
        menu.addAction(tr("Create automation clip"), this, &ParameterKnob::automationRequested);
    Q_EMIT menuOpening(menu);
    menu.addAction(tr("Link to controller"), this, [this] { Q_EMIT linkRequested(parameter_.position(value_)); });
    menu.addAction(tr("Link to modulator…"), this, [this, at] { Q_EMIT modulatorLinkRequested(at); });
    menu.addAction(tr("Copy value"), this, [this] { copiedValue = parameter_.position(value_); });
    menu.addAction(tr("Paste value"), this, [this] {
        Q_EMIT gestureStarted();
        turnTo(reversed_ ? 1 - *copiedValue : *copiedValue);
        Q_EMIT gestureFinished();
    })->setEnabled(copiedValue.has_value());
    // The field lies on the window: a knob drawn by its panel has no room for one of its own.
    menu.addAction(tr("Type in value…"), this, [this] {
        const QSize field(80, theme().metric(QStringLiteral("control.height.md")));
        const QPoint middle = mapTo(window(), rect().center());
        const QRect area(middle - QPoint(field.width() / 2, field.height() / 2), field);
        editInline(*window(), area, parameter_.format(value_), [knob = QPointer(this)](const QString& text) {
            if (knob)
                knob->turnToText(text);
        });
    });
    menu.exec(at);
}

double ParameterKnob::turnOf(double value) const
{
    const double position = parameter_.position(value);
    return reversed_ ? 1 - position : position;
}

void ParameterKnob::turnTo(double turn)
{
    noteHeld();
    const double value = parameter_.value(reversed_ ? 1 - turn : turn);
    if (value != value_)
        Q_EMIT moved(value);
    showHint();
}

// Each step has an equal share of the length.
void ParameterKnob::slideTo(QPointF at)
{
    const double along = *slide_ == Qt::Horizontal ? at.x() / width() : 1 - at.y() / height(), steps = double(parameter_.marks.size());
    turnTo(std::clamp(std::floor(along * steps) / (steps - 1), 0.0, 1.0));
}

void ParameterKnob::showHint()
{
    QStatusTipEvent tip(statusTip());
    QApplication::sendEvent(this, &tip);
}
