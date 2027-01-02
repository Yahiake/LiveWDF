#include "faceplate.h"

#include "theme/skin.h"
#include "theme/solids.h"
#include "theme.h"

#include <QImage>
#include <QPainter>
#include <QRandomGenerator>
#include <QVariant>
#include <QtMath>

#include <algorithm>
#include <numeric>

namespace face {
namespace {

bool real()
{
    return Skin::current().real();
}

QColor faded(QColor colour, double alpha)
{
    colour.setAlphaF(float(colour.alphaF() * alpha));
    return colour;
}

struct Finish {
    const char* material;
    QColor tint;
    double grain;   // how strongly the material's relief shows
    double gloss;   // the alpha of the light on its top left
    double recess;  // the alpha of the black in an engraved section, 0 where only its edge is
    const char* cap = nullptr;  // its knobs', where they are not the house's own
};

Finish finishOf(Plate plate)
{
    switch (plate) {
    case Plate::Satin: return {"steel-painted", QColor(0x1d1d1f), 2.5, 0.10, 0.34};
    case Plate::Instrument: return {"steel-worn", QColor(0x434c52), 3, 0.12, 0.62, "knob-pedal"};
    case Plate::Cream: return {"steel-painted", QColor(0xc4b899), 1.6, 0.30, 0.82};
    case Plate::Enamel: return {"steel-painted", QColor(0x48191a), 1.2, 0.22, 0.66, "knob-amp"};
    case Plate::Workstation: return {"steel-painted", QColor(0x989181), 2, 0.20, 0.80, "knob-alu"};
    case Plate::Brushed: return {"alu-brushed", QColor(0xa8a59e), 1, 0.20, 0, "knob-black"};
    case Plate::Nickel: return {"alu-brushed", QColor(0x969083), 1, 0.20, 0.86, "knob-pedal"};
    case Plate::Champagne: return {"steel-worn", QColor(0xa89f90), 2, 0.20, 0, "knob-pedal"};
    case Plate::Blue: return {"steel-worn", QColor(0x394850), 3, 0.14, 0.62, "knob-pedal"};
    default: return {"steel-painted", QColor(0x38434d), 2, 0.18, 0.60};
    }
}

// The material's relief in the plate's own colour, so one photographed steel makes every enamel.
const QPixmap& tileOf(Plate plate)
{
    static QHash<Plate, QPixmap> tiles;
    if (const auto found = tiles.constFind(plate); found != tiles.cend())
        return *found;
    const Finish finish = finishOf(plate);
    const QPixmap material = Skin::current().material(QLatin1StringView(finish.material));
    QImage relief = material.toImage().convertToFormat(QImage::Format_Grayscale8);
    if (relief.isNull()) {
        relief = QImage(256, 256, QImage::Format_Grayscale8);
        QRandomGenerator random(7);
        for (int y = 0; y < relief.height(); ++y) {
            const int stroke = int(random.bounded(18));
            for (int x = 0; x < relief.width(); ++x)
                relief.scanLine(y)[x] = uchar(110 + (plate == Plate::Brushed ? stroke : 0) + random.bounded(5));
        }
    }
    double mean = 0;
    for (int y = 0; y < relief.height(); ++y)
        mean += std::accumulate(relief.constScanLine(y), relief.constScanLine(y) + relief.width(), 0.0) / relief.width() / relief.height();
    QImage tile(relief.size(), QImage::Format_RGB32);
    for (int y = 0; y < tile.height(); ++y) {
        auto* out = reinterpret_cast<QRgb*>(tile.scanLine(y));
        for (int x = 0; x < tile.width(); ++x) {
            const double light = 1 + finish.grain * (relief.constScanLine(y)[x] - mean) / 128;
            const auto channel = [light](int value) { return std::clamp(int(value * light), 0, 255); };
            out[x] = qRgb(channel(finish.tint.red()), channel(finish.tint.green()), channel(finish.tint.blue()));
        }
    }
    QPixmap made = QPixmap::fromImage(tile);
    made.setDevicePixelRatio(material.isNull() ? 1 : material.devicePixelRatio());
    return *tiles.insert(plate, made);
}

// What `on` stands on, None where nothing says so.
Plate under(const QWidget* on)
{
    while (on && !on->property("plate").isValid())
        on = on->parentWidget();
    return on ? Plate(on->property("plate").toInt()) : Plate::None;
}

// Light falls from the top left, so a raised edge is bright there and a sunk one dark.
void bevel(QPainter& painter, const QRectF& rect, double radius, const QColor& topLeft, const QColor& bottomRight)
{
    QLinearGradient edge(rect.topLeft(), rect.bottomRight());
    edge.setColorAt(0, topLeft);
    edge.setColorAt(0.45, faded(topLeft, 0.5));
    edge.setColorAt(0.55, faded(bottomRight, 0.5));
    edge.setColorAt(1, bottomRight);
    painter.setBrush(Qt::NoBrush);
    painter.setPen(QPen(edge, 1));
    painter.drawRoundedRect(rect.adjusted(0.5, 0.5, -0.5, -0.5), radius, radius);
}

void drawPlate(QPainter& painter, const QRectF& rect, Plate plate)
{
    const Finish finish = finishOf(plate);
    painter.drawTiledPixmap(rect, tileOf(plate));
    QLinearGradient light(rect.topLeft(), QPointF(rect.left() + rect.width() * 0.6, rect.bottom()));
    light.setColorAt(0, QColor::fromRgbF(1, 1, 1, float(finish.gloss)));
    light.setColorAt(0.5, Qt::transparent);
    light.setColorAt(1, QColor(0, 0, 0, finish.recess > 0 ? 80 : 40));
    painter.fillRect(rect, light);
    bevel(painter, rect, 2, QColor(255, 255, 255, 110), QColor(0, 0, 0, 200));
    bevel(painter, rect.adjusted(1, 1, -1, -1), 2, QColor(255, 255, 255, 40), QColor(0, 0, 0, 110));
}

void drawSection(QPainter& painter, const QRectF& rect, double recess)
{
    constexpr double radius = 5;
    if (recess <= 0) { // a line scribed round it
        bevel(painter, rect, radius, QColor(0, 0, 0, 150), QColor(0, 0, 0, 120));
        return bevel(painter, rect.translated(1, 1), radius, QColor(255, 255, 255, 90), QColor(255, 255, 255, 110));
    }
    QLinearGradient floor(rect.topLeft(), rect.bottomLeft());
    floor.setColorAt(0, QColor::fromRgbF(0, 0, 0, float(std::min(1.0, recess + 0.16))));
    floor.setColorAt(std::min(0.4, 10 / rect.height()), QColor::fromRgbF(0, 0, 0, float(recess)));
    floor.setColorAt(1, QColor::fromRgbF(0, 0, 0, float(recess * 0.85)));
    painter.setPen(Qt::NoPen);
    painter.setBrush(floor);
    painter.drawRoundedRect(rect, radius, radius);
    bevel(painter, rect, radius, QColor(0, 0, 0, 220), QColor(255, 255, 255, 100));
    bevel(painter, rect.adjusted(1, 1, -1, -1), radius - 1, QColor(0, 0, 0, 90), QColor(255, 255, 255, 30));
}

} // namespace

bool key(QPainter& painter, const QRectF& rect, bool down, const QColor& lit)
{
    return Skin::current().drawKey(painter, rect, down, lit) || drawPad(painter, rect, lit.isValid() ? Rubber::Clip : Rubber::Dark, lit, down ? 1 : 0.4);
}

void section(QPainter& painter, const QRectF& rect, Plate plate)
{
    if (!real())
        return;
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    drawSection(painter, rect, finishOf(plate).recess);
    painter.restore();
}

bool pad(QPainter& painter, const QRectF& rect, const QColor& colour, bool hit)
{
    const Rubber rubber = hit ? Rubber::Lit : colour.isValid() ? Rubber::Clip : Rubber::Pale;
    if (!drawPad(painter, rect, rubber, colour.isValid() ? plastic(colour) : theme().color(QStringLiteral("color.active.default")), hit ? 1 : 0.35))
        return false;
    // A lit pad this large still has a cushion's shape.
    QLinearGradient cushion(rect.topLeft(), rect.bottomLeft());
    cushion.setColorAt(0, QColor(255, 255, 255, 70));
    cushion.setColorAt(0.12, QColor(255, 255, 255, 14));
    cushion.setColorAt(0.8, QColor(0, 0, 0, 20));
    cushion.setColorAt(1, QColor(0, 0, 0, 120));
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(Qt::NoPen);
    painter.setBrush(cushion);
    painter.drawRoundedRect(rect.adjusted(1, 1, -1, -1), 5, 5);
    painter.restore();
    return true;
}

void standOn(QWidget& widget, Plate plate)
{
    widget.setProperty("plate", int(plate));
}

QImage edgeOf(Plate plate)
{
    const Skin::Scope hardware;
    static QHash<Plate, QImage> kept;
    QImage& edge = kept[plate];
    if (edge.isNull() && plate != Plate::None) {
        edge = QImage(96, 4, QImage::Format_RGB32);
        QPainter(&edge).drawTiledPixmap(edge.rect(), tileOf(plate));
    }
    return edge;
}

bool knob(QPainter& painter, const QWidget& on, const QRectF& dial, double position, KnobState state)
{
    const char* cap = finishOf(under(&on)).cap;
    const QString name = QLatin1StringView(cap);
    if (!cap || !Skin::current().has(u"parts/" + name + u".png"))
        return false;
    const double radius = dial.width() / 2, shadow = radius / 2;  // the shadow's picture is half as wide again as the cap's
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setOpacity(state == KnobState::Disabled ? 0.45 : 1);
    Skin::current().drawPart(painter, dial.adjusted(-shadow, -shadow, shadow, shadow), name + u"-shadow");
    Skin::current().drawPart(painter, dial, name, (position - 0.5) * 270);
    // The pictured pointer is a hair on a knob this small.
    const double angle = qDegreesToRadians((position - 0.5) * 270 - 90);
    const QPointF direction(std::cos(angle), std::sin(angle));
    painter.setPen(QPen(name == u"knob-black" ? QColor(0xe9, 0xe4, 0xd6) : QColor(0x14, 0x12, 0x10), std::max(1.8, radius / 7), Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(dial.center() + direction * radius * 0.15, dial.center() + direction * radius * 0.64);
    if (state == KnobState::Hover || state == KnobState::Drag) {
        painter.setPen(QPen(theme().color(state == KnobState::Drag ? QStringLiteral("color.accent.default") : QStringLiteral("color.knob.value")), 1.5, Qt::SolidLine, Qt::FlatCap));
        painter.drawArc(dial, 225 * 16, int(-position * 270 * 16));
    }
    painter.restore();
    return true;
}

bool pale(Plate plate)
{
    return real() && finishOf(plate).recess <= 0;
}

bool drawDesk(QPainter& painter, const QRectF& rect)
{
    if (!drawSurface(painter, rect, QStringLiteral("desk")))
        return false;
    drawRecess(painter, rect);
    return true;
}

QColor ink(const QWidget& on, const QColor& flat)
{
    return pale(under(&on)) ? QColor(0x14, 0x11, 0x0e, on.isEnabled() ? 255 : 130) : flat;
}

void print(QPainter& painter, const QWidget& on, const QRectF& rect, int flags, const QString& text, const QColor& flat)
{
    const QColor legend = ink(on, flat);
    if (legend != flat) {
        painter.setPen(QColor(255, 255, 255, 120));
        painter.drawText(rect.translated(0, 1), flags, text);
    }
    painter.setPen(legend);
    painter.drawText(rect, flags, text);
}

bool keys(QPainter& painter, const QRectF& rect, const QStringList& labels, int chosen, QList<QRectF>* where)
{
    if (!real())
        return false;
    painter.save();
    painter.setFont(captionFont(painter.font()));
    const QFontMetricsF metrics(painter.font());
    const double spare = (rect.width() - metrics.horizontalAdvance(labels.join(QString()))) / double(labels.size());
    const QColor lamp = theme().color(QStringLiteral("color.active.default"));
    QRectF cap(rect.left(), rect.top() + 2, 0, rect.height() - 4);
    for (qsizetype i = 0; i < labels.size(); ++i) {
        cap.setWidth(metrics.horizontalAdvance(labels[i]) + spare);
        drawKeyCap(painter, cap.adjusted(1, 0, -1, 0), lamp, i == chosen);
        painter.setPen(keyCapInk(lamp, i == chosen));
        painter.drawText(cap.translated(0, -0.5), Qt::AlignCenter, labels[i]);
        if (where)
            where->append(cap);
        cap.moveLeft(cap.right());
    }
    painter.restore();
    return true;
}

bool Faceplate::paint(QPainter& painter, const QWidget& on, Plate plate, bool front)
{
    if (!real())
        return false;
    QList<QRect> sections;
    for (const auto& [layout, label, beyond] : engraved_)
        if (label && label->isVisible() && !label->text().isEmpty())
            sections.append(QRect(label->mapTo(&on, QPoint()), label->size()).marginsAdded(beyond));
        else if (const QWidget* holder = layout ? layout->parentWidget() : nullptr; holder && !layout->isEmpty() && (holder == &on || holder->isVisibleTo(&on)))
            sections.append(QRect(holder->mapTo(&on, layout->geometry().topLeft()), layout->geometry().size()).marginsAdded(beyond));
    if (const QSize pixels = on.size() * on.devicePixelRatioF(); drawn_.size() != pixels || sections != shown_) {
        shown_ = sections;
        drawn_ = QPixmap(pixels);
        drawn_.setDevicePixelRatio(on.devicePixelRatioF());
        drawn_.fill(Qt::transparent);
        QPainter sheet(&drawn_);
        sheet.setRenderHint(QPainter::Antialiasing);
        if (front && plate != Plate::None)
            drawPlate(sheet, on.contentsRect(), plate);
        for (const QRect& section : sections)
            drawSection(sheet, section, finishOf(front ? plate : under(&on)).recess);
    }
    painter.drawPixmap(0, 0, drawn_);
    return true;
}

void Front::paintEvent(QPaintEvent*)
{
    QPainter painter(this);
    faceplate.paint(painter, *this, plate_);
}

} // namespace face
