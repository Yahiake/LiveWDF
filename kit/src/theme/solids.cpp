#include "solids.h"

#include "skin.h"
#include "theme.h"

#include <QCache>
#include <QHash>
#include <QLinearGradient>
#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>
#include <QRadialGradient>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

namespace {

// Room around a picture for its shadow and light.
constexpr int margin = blockReach;

enum class Shape : quint64 { Block, Pad, Key, Node, Bar };

const QColor bulb(0xff, 0xa8, 0x3c);

QColor alpha(QColor colour, int value)
{
    colour.setAlpha(value);
    return colour;
}

QColor mixed(const QColor& a, const QColor& b, double share)
{
    const auto between = [share](float from, float to) { return float(from + (to - from) * share); };
    return QColor::fromRgbF(between(a.redF(), b.redF()), between(a.greenF(), b.greenF()), between(a.blueF(), b.blueF()));
}

QLinearGradient upright(const QRectF& rect, const QColor& top, const QColor& middle, const QColor& bottom)
{
    QLinearGradient shade(rect.topLeft(), rect.bottomLeft());
    shade.setColorAt(0, top);
    shade.setColorAt(0.35, middle);
    shade.setColorAt(1, bottom);
    return shade;
}

// The picture of one shape, colour and size with its margin, drawn by `paint` the first time it is asked for.
template<typename Paint>
QPixmap picture(Shape shape, int variant, QRgb colour, QRgb rim, QSize size, qreal ratio, const Paint& paint)
{
    static QCache<std::pair<quint64, quint64>, QPixmap> cache(16 * 1024); // in kilobytes
    const std::pair key(quint64(colour) << 32 | rim, quint64(shape) << 60 | quint64(variant) << 44 | quint64(ratio * 4) << 36
                                                         | quint64(size.width()) << 18 | quint64(size.height()));
    if (const QPixmap* cached = cache.object(key))
        return *cached;
    QPixmap pixmap(((QSizeF(size) + QSizeF(2 * margin, 2 * margin)) * ratio).toSize());
    pixmap.setDevicePixelRatio(ratio);
    pixmap.fill(Qt::transparent);
    QPainter painter(&pixmap);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(Qt::NoPen);
    paint(painter, QRectF(margin, margin, size.width(), size.height()));
    painter.end();
    cache.insert(key, new QPixmap(pixmap), 1 + pixmap.width() * pixmap.height() / 256);
    return pixmap;
}

void contactShadow(QPainter& painter, const QRectF& body, qreal radius)
{
    painter.setBrush(QColor(0, 0, 0, 60));
    painter.drawRoundedRect(body.adjusted(1, 1, 2.5, 3), radius + 1, radius + 1);
    painter.setBrush(QColor(0, 0, 0, 130));
    painter.drawRoundedRect(body.adjusted(0.5, 0.5, 1.2, 1.5), radius, radius);
}

// Light catches the upper and left edges, the lower and right ones fall into shade.
void bevel(QPainter& painter, const QRectF& body, qreal radius, int light, int dark)
{
    QLinearGradient edge(body.topLeft(), body.bottomLeft());
    edge.setColorAt(0, QColor(255, 255, 255, light));
    edge.setColorAt(0.5, QColor(255, 255, 255, light / 6));
    edge.setColorAt(0.5001, QColor(0, 0, 0, dark / 6));
    edge.setColorAt(1, QColor(0, 0, 0, dark));
    painter.setPen(QPen(QBrush(edge), 1));
    painter.setBrush(Qt::NoBrush);
    painter.drawRoundedRect(body.adjusted(1, 1, -1, -1), std::max(0.0, radius - 0.5), std::max(0.0, radius - 0.5));
    painter.setPen(Qt::NoPen);
}

void halo(QPainter& painter, const QRectF& body, qreal radius, const QColor& colour, int strength)
{
    painter.setBrush(Qt::NoBrush);
    for (const auto [width, share] : {std::pair(7.0, 3), std::pair(4.5, 2), std::pair(2.5, 1)}) {
        painter.setPen(QPen(alpha(colour, strength / share), width));
        painter.drawRoundedRect(body, radius, radius);
    }
    painter.setPen(Qt::NoPen);
}

void paintBlock(QPainter& painter, const QRectF& rect, const QColor& colour, qreal radius, const QColor& rim)
{
    const QRectF body = rect.adjusted(0.5, 0.5, -0.5, -0.5);
    contactShadow(painter, body, radius);
    if (rim.isValid())
        halo(painter, body, radius, rim, 110);
    painter.setPen(QPen(colour.darker(240), 1));
    painter.setBrush(upright(body, colour.lighter(114), colour, colour.darker(138)));
    painter.drawRoundedRect(body, radius, radius);
    bevel(painter, body, radius, 150, 90);
    if (rim.isValid()) {
        painter.setPen(QPen(rim, 1.5));
        painter.setBrush(Qt::NoBrush);
        painter.drawRoundedRect(body, radius, radius);
    }
}

void paintBar(QPainter& painter, const QRectF& rect, const QColor& colour, qreal radius, const QColor& rim)
{
    const QRectF body = rect.adjusted(0.5, 0.5, -0.5, -0.5);
    halo(painter, body, radius, rim.isValid() ? rim : colour, rim.isValid() ? 130 : 95);
    painter.setPen(QPen(rim.isValid() ? rim : colour.darker(190), rim.isValid() ? 1.5 : 1));
    painter.setBrush(upright(body, colour, colour.lighter(112), colour.darker(112)));
    painter.drawRoundedRect(body, radius, radius);
}

QColor glowOf(const QColor& colour)
{
    return QColor::fromHslF(std::max(0.0f, colour.hslHueF()), colour.hslSaturationF(), std::clamp(colour.lightnessF(), 0.5f, 0.65f));
}

// A photographed part, pictured upright, laid on its side: swapping the axes keeps its light at the top left.
bool lying(QPainter& painter, const QRectF& rect, const QString& part)
{
    painter.save();
    painter.setTransform(QTransform(0, 1, 1, 0, 0, 0), true);
    const bool drawn = Skin::current().drawPart(painter, {rect.y(), rect.x(), rect.height(), rect.width()}, part, 0, Qt::IgnoreAspectRatio);
    painter.restore();
    return drawn;
}

void paintPad(QPainter& painter, const QRectF& rect, Rubber pad, const QColor& colour, qreal light)
{
    const qreal radius = std::clamp(rect.height() / 8, 2.5, 5.0);
    const QRectF body = rect.adjusted(0.5, 0.5, -0.5, -0.5);
    // The cut-out it stands in.
    painter.setBrush(QColor(0, 0, 0, 190));
    painter.drawRoundedRect(rect.adjusted(-1, -1, 1, 1), radius + 1, radius + 1);
    painter.setBrush(QColor(255, 255, 255, 22));
    painter.drawRect(QRectF(rect.left() + radius, rect.bottom() + 1, rect.width() - 2 * radius, 1));
    if (pad == Rubber::Dark || pad == Rubber::Pale) {
        const QColor rubber = pad == Rubber::Dark ? QColor(0x3b, 0x38, 0x35) : QColor(0x75, 0x6c, 0x60);
        if (!Skin::current().drawPart(painter, body, pad == Rubber::Dark ? QStringLiteral("pad-dark") : QStringLiteral("pad-pale"), 0, Qt::IgnoreAspectRatio)) {
            painter.setBrush(upright(body, rubber.lighter(128), rubber, rubber.darker(140)));
            painter.drawRoundedRect(body, radius, radius);
        }
        return bevel(painter, body, radius, 70, 130);
    }
    const bool clip = pad == Rubber::Clip, launch = pad == Rubber::Launch;
    const QColor glow = glowOf(colour);
    const QColor centre = launch ? litPad(colour, light) : clip ? mixed(colour.lighter(108), glow, 0.35 * light) : mixed(colour, Qt::white, 0.45 * light);
    const QColor edge = launch ? mixed(colour.darker(150), glow, light) : clip ? mixed(colour.darker(135), colour, light) : mixed(glow.darker(200), glow, light);
    halo(painter, body, radius, glow, int((launch ? 230 : 130) * light));
    QRadialGradient lamp(0.5, 0.5, 0.62);
    lamp.setCoordinateMode(QGradient::ObjectMode);
    lamp.setColorAt(0, centre);
    lamp.setColorAt(1, edge);
    painter.setBrush(lamp);
    painter.drawRoundedRect(body, radius, radius);
    bevel(painter, body, radius, 120, 110);
    if (launch && light > 0.5) {
        painter.setPen(QPen(mixed(glow, Qt::white, 0.75), 1.5));
        painter.setBrush(Qt::NoBrush);
        painter.drawRoundedRect(body, radius, radius);
    }
}

void paintKey(QPainter& painter, const QRectF& rect, PianoKey key)
{
    const bool black = key == PianoKey::Black;
    // Square at the back, under the fallboard.
    const QRectF body = rect.adjusted(-margin, black ? 0.5 : 0, -0.5, black ? -0.5 : -1);
    if (black) {
        contactShadow(painter, body, 2);
        if (lying(painter, body, QStringLiteral("key-black")))
            return;
        painter.setBrush(upright(body, QColor(0x2e, 0x2a, 0x27), QColor(0x17, 0x15, 0x14), QColor(0x05, 0x05, 0x05)));
        painter.drawRoundedRect(body, 2, 2);
        // The top face ends before the front slope.
        const QRectF face = body.adjusted(0, body.height() * 0.14, -body.width() * 0.13, -body.height() * 0.24);
        painter.setBrush(upright(face, QColor(0x5c, 0x56, 0x51), QColor(0x35, 0x31, 0x2e), QColor(0x22, 0x1f, 0x1d)));
        painter.drawRoundedRect(face, 1.5, 1.5);
        painter.setBrush(QColor(255, 255, 255, 46));
        painter.drawRect(QRectF(face.left(), face.top(), face.width() - 1.5, 1));
        return;
    }
    const QColor ivory = key == PianoKey::Root ? QColor(0xf6, 0xf0, 0xe2) : QColor(0xdd, 0xd5, 0xc4);
    painter.setBrush(QColor(0x16, 0x12, 0x0f));
    painter.drawRect(rect);
    if (lying(painter, body, QStringLiteral("key-white")))
        painter.setBrush(upright(body, Qt::transparent, key == PianoKey::Root ? QColor(0, 0, 0, 0) : QColor(60, 45, 20, 34), QColor(60, 45, 20, 70)));
    else
        painter.setBrush(upright(body, ivory.lighter(106), ivory, ivory.darker(114)));
    painter.drawRoundedRect(body, 2, 2);
    QLinearGradient length(body.topLeft(), body.topRight());
    length.setColorAt(0, QColor(0, 0, 0, 120));
    length.setColorAt(0.3, QColor(0, 0, 0, 20));
    length.setColorAt(0.9, QColor(0, 0, 0, 0));
    length.setColorAt(0.94, QColor(255, 255, 255, 120));
    length.setColorAt(1, QColor(70, 50, 30, 90));
    painter.setBrush(length);
    painter.drawRoundedRect(body, 2, 2);
}

// The lamp's reflection in a pane.
void paintShine(QPainter& painter, const QRectF& pane)
{
    // Only along the top edge: a wedge across the pane lies over what it shows.
    const QRectF top(pane.topLeft(), QSizeF(pane.width(), std::min(10.0, pane.height() * 0.2)));
    QLinearGradient sheen(top.topLeft(), top.bottomLeft());
    sheen.setColorAt(0, QColor(255, 255, 255, 44));
    sheen.setColorAt(1, QColor(255, 255, 255, 0));
    painter.fillRect(top.adjusted(1, 0, -1, 0), sheen);
    painter.fillRect(QRectF(top.left() + 3, top.top(), top.width() - 6, 1), QColor(255, 255, 255, 50));
}

// The glass's own shade and shine, then the bezel around it.
void paintGlass(QPainter& painter, const QRectF& rect)
{
    const Skin& skin = Skin::current();
    const qreal rim = screenRim();
    const QRectF pane = rect.adjusted(rim, rim, -rim, -rim);
    drawRecess(painter, pane);
    QRadialGradient corners(0.5, 0.5, 0.75);
    corners.setCoordinateMode(QGradient::ObjectMode);
    corners.setColorAt(0.6, Qt::transparent);
    corners.setColorAt(1, QColor(0, 0, 0, 130));
    painter.fillRect(pane, corners);
    paintShine(painter, pane);

    QPainterPath bezel, opening;
    bezel.addRect(rect);
    opening.addRoundedRect(pane, 4, 4);
    painter.setClipPath(bezel - opening);
    if (!skin.drawFrame(painter, rect, QStringLiteral("display-bezel"))) {
        painter.fillRect(rect, upright(rect, QColor(0x45, 0x42, 0x3f), QColor(0x23, 0x21, 0x20), QColor(0x12, 0x11, 0x10)));
        bevel(painter, rect, 1, 110, 220);
    }
    // Its outer edge is turned to the light, and so is its inner one on the far side.
    bevel(painter, rect, 2, 120, 230);
    painter.setPen(QPen(upright(pane, Qt::transparent, QColor(255, 255, 255, 30), QColor(255, 255, 255, 120)), 1));
    painter.setBrush(Qt::NoBrush);
    painter.drawRoundedRect(pane.adjusted(-1.5, -1.5, 1.5, 1.5), 5, 5);
    painter.setClipping(false);
    painter.setBrush(Qt::NoBrush);
    painter.setPen(QColor(0, 0, 0, 220));
    painter.drawRoundedRect(pane.adjusted(-0.5, -0.5, 0.5, 0.5), 4, 4);
}

// As keptPicture, of `rect` with `reach` around it; `paint` gets where the rect is in the picture.
template<typename Paint>
void drawKept(QPainter& painter, const QString& name, const QRectF& rect, qreal reach, const Paint& paint)
{
    if (rect.width() < 1 || rect.height() < 1)
        return;
    const QRectF whole = rect.adjusted(-reach, -reach, reach, reach);
    painter.drawPixmap(whole.topLeft(), keptPicture(name, whole.size(), painter.device()->devicePixelRatioF(), [&](QPainter& on, const QRectF& area) {
        on.setPen(Qt::NoPen);
        paint(on, area.adjusted(reach, reach, -reach, -reach));
    }));
}

// The same for a shape that only its corners and edges tell apart, whatever its size: `side` is how far those reach.
template<typename Paint>
void drawSliced(QPainter& painter, const QString& name, const QRectF& rect, int side, const Paint& paint)
{
    static QHash<QString, NineSlice> frames;
    const auto known = frames.constFind(name);
    if (known != frames.cend())
        return known->draw(painter, rect);
    constexpr int scale = 2;
    QImage art(QSize(4 * side, 4 * side) * scale, QImage::Format_ARGB32_Premultiplied);
    art.fill(Qt::transparent);
    QPainter on(&art);
    on.setRenderHint(QPainter::Antialiasing);
    on.scale(scale, scale);
    on.setPen(Qt::NoPen);
    paint(on, QRectF(0, 0, 4 * side, 4 * side));
    on.end();
    const int cut = side * scale;
    frames.insert(name, NineSlice(art, {cut, cut, cut, cut}, side, false, false))->draw(painter, rect);
}

// An edge `width` wide: its upper and left sides turned to the light, or away from it when `sunk`.
void slope(QPainter& painter, const QRectF& rect, qreal radius, qreal width, int light, int dark, bool sunk = false)
{
    const QColor lit(255, 250, 240, light), unlit(0, 0, 0, dark);
    QPainterPath ring, inner, near;
    ring.addRoundedRect(rect, radius, radius);
    inner.addRoundedRect(rect.adjusted(width, width, -width, -width), std::max(0.0, radius - width), std::max(0.0, radius - width));
    const qreal half = std::min(rect.width(), rect.height()) / 2;
    near.addPolygon(QPolygonF{rect.topLeft(), rect.topRight(), rect.topRight() + QPointF(-half, half), rect.bottomLeft() + QPointF(half, -half), rect.bottomLeft(), rect.topLeft()});
    painter.fillPath((ring - inner) & near, sunk ? unlit : lit);
    painter.fillPath(ring - inner - near, sunk ? lit : unlit);
}

QString lampName(const QColor& lamp)
{
    const int hue = lamp.hslHue();
    return lamp.hsvSaturation() < 60 ? QStringLiteral("white") : hue < 20 || hue > 335 ? QStringLiteral("red") : hue < 75 ? QStringLiteral("amber")
         : hue < 170 ? QStringLiteral("green") : QStringLiteral("blue");
}

// A readout is too small to lose more than a hairline of itself to a rim.
void paintReadoutGlass(QPainter& painter, const QRectF& rect)
{
    paintShine(painter, rect.adjusted(1.5, 1.5, -1.5, -1.5));
    if (std::min(rect.width(), rect.height()) >= 30)
        Skin::current().drawFrame(painter, rect, QStringLiteral("screen-bezel"));
}

void paintTube(QPainter& painter, const QRectF& rect, const QColor& glow = QColor(0x12, 0x16, 0x15))
{
    QRadialGradient tube(rect.center(), std::max(rect.width(), rect.height()) * 0.6);
    tube.setColorAt(0, glow);
    tube.setColorAt(1, QColor(0x06, 0x08, 0x07));
    painter.fillRect(rect, tube);
}

} // namespace

bool drawSurface(QPainter& painter, const QRectF& rect, const QString& region, QPointF scroll)
{
    if (!Skin::current().real())
        return false;
    painter.translate(-scroll);
    const bool drawn = Skin::current().fill(painter, rect.translated(scroll), region);
    painter.translate(scroll);
    return drawn;
}

bool drawModule(QPainter& painter, const QRectF& rect, bool current, QPointF scroll)
{
    if (!Skin::current().real())
        return false;
    if (!drawSurface(painter, rect, QStringLiteral("header-module"), scroll))
        painter.fillRect(rect, QColor(0x42, 0x40, 0x3e));
    painter.fillRect(rect, current ? QColor(255, 236, 205, 30) : QColor(0, 0, 0, 56));
    painter.fillRect(QRectF(rect.left(), rect.top(), rect.width(), 1), QColor(255, 255, 255, 48));
    painter.fillRect(QRectF(rect.left(), rect.bottom() - 2, rect.width(), 1), QColor(0, 0, 0, 90));
    painter.fillRect(QRectF(rect.left(), rect.bottom() - 1, rect.width(), 1), QColor(0, 0, 0, 210));
    return true;
}

bool drawPlate(QPainter& painter, const QRectF& rect, const QString& region)
{
    if (!Skin::current().real())
        return false;
    if (!Skin::current().fill(painter, rect, region))
        painter.fillRect(rect, QColor(0x3a, 0x3c, 0x3f));
    painter.fillRect(rect, upright(rect, QColor(255, 255, 255, 50), QColor(0, 0, 0, 0), QColor(0, 0, 0, 120)));
    painter.fillRect(QRectF(rect.left(), rect.top(), rect.width(), 1), QColor(255, 255, 255, 110));
    painter.fillRect(QRectF(rect.left(), rect.bottom() - 3, rect.width(), 2), QColor(0, 0, 0, 80));
    painter.fillRect(QRectF(rect.left(), rect.top(), 1, rect.height()), QColor(255, 255, 255, 34));
    painter.fillRect(QRectF(rect.right() - 1, rect.top(), 1, rect.height()), QColor(0, 0, 0, 130));
    painter.fillRect(QRectF(rect.left(), rect.bottom() - 1, rect.width(), 1), QColor(0, 0, 0, 190));
    return true;
}

bool drawDisplay(QPainter& painter, const QRectF& rect)
{
    return drawGlassDisplay(painter, rect, bulb) && drawGlassEdge(painter, rect);
}

QColor displayInk(const QColor& flat)
{
    return Skin::current().real() ? theme().color(QStringLiteral("color.active.hover")) : flat;
}

QColor drawNameStrip(QPainter& painter, const QRectF& rect, bool dim)
{
    if (!Skin::current().real())
        return theme().color(dim ? QStringLiteral("color.text.muted") : QStringLiteral("color.text.primary"));
    if (!Skin::current().drawFrame(painter, rect, QStringLiteral("strip-label"))) {
        painter.fillRect(rect, upright(rect, QColor(0xc9, 0xc0, 0xa8), QColor(0xe2, 0xda, 0xc5), QColor(0xcf, 0xc6, 0xaf)));
        painter.fillRect(QRectF(rect.left(), rect.top(), rect.width(), 1), QColor(0, 0, 0, 150));
        painter.fillRect(QRectF(rect.left(), rect.bottom(), rect.width(), 1), QColor(255, 255, 255, 60));
    }
    if (dim)
        painter.fillRect(rect, QColor(0, 0, 0, 70));
    return dim ? QColor(0x3f, 0x3b, 0x33) : QColor(0x1b, 0x18, 0x14);
}

bool drawRule(QPainter& painter, const QRectF& rect)
{
    if (!Skin::current().real())
        return false;
    if (const QPixmap metal = Skin::current().material(QStringLiteral("alu-brushed")); !metal.isNull())
        painter.drawTiledPixmap(rect, metal);
    else
        painter.fillRect(rect, QColor(0xbf, 0xbf, 0xc1));
    painter.fillRect(rect, upright(rect, QColor(0, 0, 0, 25), QColor(0, 0, 0, 62), QColor(0, 0, 0, 125)));
    painter.fillRect(QRectF(rect.left(), rect.top(), rect.width(), 1), QColor(255, 255, 255, 170));
    painter.fillRect(QRectF(rect.left(), rect.bottom() - 4, rect.width(), 1), QColor(255, 255, 255, 70));
    painter.fillRect(QRectF(rect.left(), rect.bottom() - 3, rect.width(), 2), QColor(0, 0, 0, 110));
    painter.fillRect(QRectF(rect.left(), rect.bottom() - 1, rect.width(), 1), QColor(0, 0, 0, 230));
    return true;
}

QColor ruleInk()
{
    return {0x13, 0x15, 0x17};
}

bool drawBracket(QPainter& painter, const QRectF& range, bool on)
{
    if (!Skin::current().real())
        return false;
    const QColor shine = on ? QColor(0xff, 0xe9, 0xa6) : QColor(0xc4, 0xc7, 0xca), body = on ? QColor(0xcf, 0x9a, 0x35) : QColor(0x7f, 0x83, 0x87);
    constexpr qreal thick = 5;
    if (on)
        painter.fillRect(range, QColor(255, 190, 70, 70));
    const QRectF bar(range.left(), range.bottom() - thick, range.width(), thick);
    painter.fillRect(QRectF(bar.left(), bar.top() - 2, bar.width(), 2), QColor(0, 0, 0, 90));
    painter.fillRect(bar, upright(bar, shine, body, body.darker(220)));
    for (const qreal x : {range.left(), range.right() - thick}) {
        const QRectF post(x, range.top() + 1, thick, range.height() - 1);
        QLinearGradient round(post.topLeft(), post.topRight());
        round.setColorAt(0, shine);
        round.setColorAt(0.4, body);
        round.setColorAt(1, body.darker(220));
        painter.fillRect(QRectF(post.right(), post.top(), 2, post.height()), QColor(0, 0, 0, 80));
        painter.fillRect(post, round);
    }
    return true;
}

void drawGlass(QPainter& painter, const QRectF& rect, Rim rim)
{
    const bool broad = rim == Rim::Broad;
    if (Skin::current().real())
        painter.drawPixmap(rect.topLeft(), keptPicture(broad ? QStringLiteral("glass") : QStringLiteral("readout glass"), rect.size(),
                                                       painter.device()->devicePixelRatioF(), broad ? paintGlass : paintReadoutGlass));
}

bool drawWell(QPainter& painter, const QRectF& rect)
{
    if (!Skin::current().real())
        return false;
    painter.fillRect(rect, QColor(0x0c, 0x0b, 0x0a));
    drawRecess(painter, rect);
    painter.fillRect(QRectF(rect.left(), rect.bottom() - 1, rect.width(), 1), QColor(255, 255, 255, 40));
    painter.fillRect(QRectF(rect.right() - 1, rect.top(), 1, rect.height()), QColor(255, 255, 255, 22));
    return true;
}

void drawRecess(QPainter& painter, const QRectF& rect)
{
    if (!Skin::current().real() || rect.isEmpty())
        return;
    const qreal depth = std::min(10.0, rect.height() / 3);
    for (const QPointF to : {QPointF(rect.left(), rect.top() + depth), QPointF(rect.left() + depth, rect.top())}) {
        QLinearGradient shade(rect.topLeft(), to);
        shade.setColorAt(0, QColor(0, 0, 0, 170));
        shade.setColorAt(0.4, QColor(0, 0, 0, 60));
        shade.setColorAt(1, QColor(0, 0, 0, 0));
        const bool top = to.x() == rect.left();
        painter.fillRect(QRectF(rect.topLeft(), top ? QSizeF(rect.width(), depth) : QSizeF(depth, rect.height())), shade);
    }
}

bool drawListRow(QPainter& painter, const QRect& rect, bool selected, bool hovered)
{
    if (!Skin::current().real() || rect.isEmpty())
        return false;
    // Opaque and the same for every row, so that scrolling a long list only copies it.
    static QHash<std::pair<int, int>, QPixmap> strips;
    const qreal ratio = painter.device()->devicePixelRatioF();
    QPixmap& strip = strips[{rect.height(), selected * 2 + hovered}];
    if (strip.isNull() || strip.devicePixelRatio() != ratio) {
        const QPixmap metal = Skin::current().surface(QStringLiteral("browser"));
        const int width = metal.isNull() ? 64 : std::max(1, int(metal.deviceIndependentSize().width()));
        QImage drawn(QSize(width, rect.height()) * ratio, QImage::Format_RGB32);
        drawn.setDevicePixelRatio(ratio);
        drawn.fill(QColor(0x25, 0x26, 0x28));
        QPainter on(&drawn);
        if (!metal.isNull())
            on.drawTiledPixmap(QRect(0, 0, width, rect.height()), metal);
        const QRect whole(0, 0, width, rect.height());
        if (selected) { // a lit bar, dark enough in its middle for pale letters
            QLinearGradient lamp(0, 0, 0, rect.height());
            for (const auto& [at, colour] : {std::pair(0.0, 0xd98a1eu), {0.3, 0xa8650cu}, {0.7, 0x96580au}, {1.0, 0xc47714u}})
                lamp.setColorAt(at, QColor(colour));
            on.fillRect(whole, lamp);
            on.fillRect(0, 0, width, 1, QColor(0xff, 0xdc, 0x90));
            on.fillRect(0, rect.height() - 2, width, 1, QColor(0xff, 0xb8, 0x48));
        } else { // one sheet with the neighbours, a line cut between them
            on.fillRect(whole, hovered ? QColor(255, 255, 255, 30) : QColor(0, 0, 0, 84));
            on.fillRect(0, rect.height() - 2, width, 1, QColor(0, 0, 0, 200));
            on.fillRect(0, rect.height() - 1, width, 1, QColor(255, 255, 255, 38));
        }
        on.end();
        strip = QPixmap::fromImage(drawn);
    }
    const int width = int(strip.deviceIndependentSize().width());
    painter.drawTiledPixmap(rect, strip, QPoint((rect.x() % width + width) % width, 0));
    return true;
}

void drawEngravedText(QPainter& painter, const QRectF& rect, int flags, const QString& text)
{
    if (Skin::current().real()) {
        const QPen ink = painter.pen();
        painter.setPen(QColor(0, 0, 0, 200));
        painter.drawText(rect.translated(0, -1), flags, text);
        painter.setPen(QColor(255, 255, 255, 30));
        painter.drawText(rect.translated(0, 1), flags, text);
        painter.setPen(ink);
    }
    painter.drawText(rect, flags, text);
}

bool drawRowTone(QPainter& painter, const QRectF& row, const QColor& flat)
{
    if (!Skin::current().real())
        return false;
    // Light on black glass, the brighter the nearer the theme's tone comes to its white rows' 34 of 255.
    const double light = std::clamp((flat.value() - 20) / 14.0, 0.0, 1.0);
    painter.fillRect(row, mixed(QColor(0x05, 0x07, 0x07), QColor(0x1b, 0x24, 0x23), light));
    return true;
}

bool drawEngraved(QPainter& painter, std::span<const QLineF> lines, int weight)
{
    if (!Skin::current().real())
        return false;
    painter.setPen(QColor(0, 0, 0, 90 + 70 * weight));
    painter.drawLines(lines.data(), int(lines.size()));
    const QPointF aside = lines.empty() || lines.front().dx() == 0 ? QPointF(1, 0) : QPointF(0, 1);
    painter.translate(aside);
    painter.setPen(QColor(255, 255, 255, 10 + 14 * weight));
    painter.drawLines(lines.data(), int(lines.size()));
    painter.translate(-aside);
    return true;
}

static bool drawLong(QPainter& painter, const QRectF& rect, Shape shape, const QColor& colour, qreal radius, const QColor& rim)
{
    if (!Skin::current().real())
        return false;
    const qreal ratio = painter.device()->devicePixelRatioF();
    const auto snap = [ratio](qreal at) { return std::round(at * ratio) / ratio; };
    const qreal left = snap(rect.left()), top = snap(rect.top());
    const int height = std::max(2, qRound(rect.height())), width = std::max(2, qRound(rect.width()));
    // Long blocks share a picture, whose even middle stretches.
    const int cap = int(std::ceil(radius)) + 6, whole = 2 * cap + 4;
    const qreal corner = std::min({radius, width / 2.0, height / 2.0});
    const QPixmap block = picture(shape, qRound(corner * 4), colour.rgb(), rim.isValid() ? rim.rgba() : 0, {std::min(width, whole), height}, ratio,
                                  [&](QPainter& p, const QRectF& body) { (shape == Shape::Bar ? paintBar : paintBlock)(p, body, colour, corner, rim); });
    const QPointF at(left - margin, top - margin);
    if (width <= whole) {
        painter.drawPixmap(at, block);
        return true;
    }
    const qreal end = cap + margin, tall = block.height() / ratio, right = snap(rect.left() + rect.width()) + margin;
    const qreal from = std::floor(end * ratio), last = block.width() - from;
    painter.drawPixmap(QRectF(at, QSizeF(from / ratio, tall)), block, QRectF(0, 0, from, block.height()));
    painter.drawPixmap(QRectF(QPointF(at.x() + from / ratio, at.y()), QPointF(right - from / ratio, at.y() + tall)), block, QRectF(from, 0, 1, block.height()));
    painter.drawPixmap(QRectF(QPointF(right - from / ratio, at.y()), QSizeF(from / ratio, tall)), block, QRectF(last, 0, from, block.height()));
    return true;
}

bool drawBlock(QPainter& painter, const QRectF& rect, const QColor& colour, qreal radius, const QColor& rim)
{
    return drawLong(painter, rect, Shape::Block, colour, radius, rim);
}

bool drawLitBar(QPainter& painter, const QRectF& rect, const QColor& colour, qreal radius, const QColor& rim)
{
    return drawLong(painter, rect, Shape::Bar, colour, radius, rim);
}

QBrush satin(const QRectF& rect, const QColor& colour)
{
    return Skin::current().real() ? QBrush(upright(rect, colour.lighter(125), colour, colour.darker(150))) : QBrush(colour);
}

QColor plastic(const QColor& colour)
{
    if (!Skin::current().real() || colour.hsvSaturationF() < 0.1f)
        return colour;
    return QColor::fromHsvF(colour.hsvHueF(), colour.hsvSaturationF(), std::max(colour.valueF(), 0.62f));
}

bool drawStalk(QPainter& painter, QPointF foot, QPointF head, const QColor& colour, const QColor& rim)
{
    if (!Skin::current().real())
        return false;
    const QRectF stalk = QRectF(QPointF(head.x() - 1, head.y()), QPointF(head.x() + 1, foot.y())).normalized();
    painter.fillRect(stalk.adjusted(-1, 0, 2, 0), QColor(0, 0, 0, 150));
    painter.fillRect(stalk, colour);
    return drawBlock(painter, {head.x() - 5, head.y() - 3, 10, 6}, colour, 2, rim);
}

bool drawSlider(QPainter& painter, qreal top, qreal bottom, QPointF foot, QPointF head, const QColor& colour, const QColor& rim)
{
    if (!Skin::current().real())
        return false;
    const qreal x = std::round(head.x());
    painter.fillRect(QRectF(x - 2, top, 4, bottom - top), QColor(0, 0, 0, 200));
    painter.fillRect(QRectF(x + 2, top, 1, bottom - top), QColor(255, 255, 255, 46));
    const QRectF lit = QRectF(QPointF(x - 1, foot.y()), QPointF(x + 1, head.y())).normalized();
    painter.fillRect(lit.adjusted(-2, 0, 2, 0), alpha(colour, 70));
    painter.fillRect(lit, colour);
    const QRectF cap(x - 7, head.y() - 5, 14, 10);
    drawBlock(painter, cap, colour, 2, rim);
    painter.fillRect(QRectF(x - 6, std::round(head.y()) - 1, 12, 1), QColor(0, 0, 0, 170));
    painter.fillRect(QRectF(x - 6, std::round(head.y()), 12, 1), QColor(255, 255, 255, 130));
    return true;
}

QColor litPad(const QColor& colour, qreal light)
{
    return mixed(colour.lighter(108), mixed(glowOf(colour), Qt::white, 0.5), light);
}

bool drawPad(QPainter& painter, const QRectF& rect, Rubber pad, const QColor& colour, qreal light)
{
    if (!Skin::current().real())
        return false;
    const int level = int(std::lround(std::clamp(light, 0.0, 1.0) * 8));
    painter.drawPixmap(rect.topLeft() - QPointF(margin, margin),
                       picture(Shape::Pad, int(pad) * 16 + level, colour.isValid() ? colour.rgb() : 0, 0, rect.size().toSize(), painter.device()->devicePixelRatioF(),
                               [&](QPainter& p, const QRectF& body) { paintPad(p, body, pad, colour, level / 8.0); }));
    return true;
}

bool drawPianoKey(QPainter& painter, const QRectF& rect, PianoKey key)
{
    if (!Skin::current().real())
        return false;
    painter.drawPixmap(rect.topLeft() - QPointF(margin, margin),
                       picture(Shape::Key, int(key), 0, 0, rect.size().toSize(), painter.device()->devicePixelRatioF(),
                               [key](QPainter& p, const QRectF& body) { paintKey(p, body, key); }));
    return true;
}

QPixmap keptPicture(const QString& name, const QSizeF& size, qreal ratio, const std::function<void(QPainter&, const QRectF&)>& paint)
{
    static QCache<QString, QPixmap> cache(48 * 1024); // in kilobytes
    const QSize pixels = (size * ratio).toSize().expandedTo({1, 1});
    const QString key = QStringLiteral("%1 %2x%3@%4").arg(name).arg(pixels.width()).arg(pixels.height()).arg(ratio);
    if (const QPixmap* cached = cache.object(key))
        return *cached;
    QPixmap pixmap(pixels);
    pixmap.setDevicePixelRatio(ratio);
    pixmap.fill(Qt::transparent);
    QPainter painter(&pixmap);
    painter.setRenderHint(QPainter::Antialiasing);
    paint(painter, {QPointF(), size});
    painter.end();
    cache.insert(key, new QPixmap(pixmap), 1 + pixels.width() * pixels.height() / 256);
    return pixmap;
}

bool drawContactShadow(QPainter& painter, const QRectF& body, qreal height, qreal radius, bool inFlat)
{
    if (!inFlat && !Skin::current().real())
        return false;
    const int reach = int(std::ceil(2 * height)) + 1, side = reach + int(std::ceil(radius + height));
    drawSliced(painter, QStringLiteral("contact shadow %1 %2").arg(height).arg(radius), body.adjusted(-reach, -reach, reach, reach), side, [&](QPainter& on, const QRectF& area) {
        const QRectF under = area.adjusted(reach, reach, -reach, -reach).translated(height * 0.35, height * 0.5);
        const int steps = int(std::ceil(height * 1.5));
        for (int step = steps; step >= 0; --step) { // soft far out, dark where the part meets the metal
            const qreal out = height * 1.3 * step / steps;
            on.setBrush(QColor(0, 0, 0, std::max(8, 260 / (steps + 1))));
            on.drawRoundedRect(under.adjusted(-out, -out, out, out), radius + out, radius + out);
        }
    });
    return true;
}

bool drawRoundShadow(QPainter& painter, const QRectF& body, qreal height)
{
    if (!Skin::current().real())
        return false;
    const qreal reach = 2 * height + 1;
    drawKept(painter, QStringLiteral("round shadow %1").arg(height), body, reach, [&](QPainter& on, const QRectF& area) {
        const int steps = int(std::ceil(height * 1.5));
        on.setBrush(QColor(0, 0, 0, std::max(8, 260 / (steps + 1))));
        for (int step = steps; step >= 0; --step) {
            const qreal out = height * 1.3 * step / steps;
            on.drawEllipse(area.translated(height * 0.35, height * 0.5).adjusted(-out, -out, out, out));
        }
    });
    return true;
}

bool drawGlowSprite(QPainter& painter, const QRectF& body, const QColor& colour, qreal reach)
{
    if (!Skin::current().real())
        return false;
    drawKept(painter, QStringLiteral("glow %1 %2").arg(colour.rgba()).arg(reach), body, reach, [&](QPainter& on, const QRectF& area) {
        const int steps = int(reach);
        on.setBrush(alpha(colour, std::max(4, 130 / steps)));
        for (int step = 0; step < steps; ++step) {
            const qreal out = reach * (step + 1) / steps * (step + 1) / steps;
            on.drawRoundedRect(area.adjusted(-out, -out, out, out), out + 2, out + 2);
        }
    });
    return true;
}

bool drawHousing(QPainter& painter, const QRectF& rect, const QRectF& opening)
{
    const Skin& skin = Skin::current();
    if (!skin.real())
        return false;
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, false);
    if (opening.isValid())
        painter.setClipRegion(QRegion(rect.toAlignedRect()) - opening.toAlignedRect(), Qt::IntersectClip);
    if (!skin.fill(painter, rect, QStringLiteral("housing")))
        painter.fillRect(rect, QColor(0x34, 0x32, 0x30));
    if (!skin.drawFrame(painter, rect, QStringLiteral("housing"))) {
        drawSliced(painter, QStringLiteral("housing"), rect, 12, [](QPainter& on, const QRectF& area) {
            slope(on, area, 0, 1, 0, 255);
            slope(on, area.adjusted(1, 1, -1, -1), 3, 2.5, 150, 190);
            slope(on, area.adjusted(3.5, 3.5, -3.5, -3.5), 2, 1, 60, 110);
            slope(on, area.adjusted(4.5, 4.5, -4.5, -4.5), 2, 5, 14, 46);
        });
    }
    if (opening.isValid()) {
        painter.setClipping(false);
        drawSliced(painter, QStringLiteral("housing opening"), opening.adjusted(-3, -3, 3, 3), 5, [](QPainter& on, const QRectF& area) {
            slope(on, area, 2, 2, 90, 150, true);
            slope(on, area.adjusted(2, 2, -2, -2), 1, 1, 0, 255);
            slope(on, area.adjusted(2, 2, -2, -2), 1, 1, 0, 255, true);
        });
    }
    painter.restore();
    return true;
}

bool drawPadCap(QPainter& painter, const QRectF& rect, const QColor& lamp, bool lit)
{
    const Skin& skin = Skin::current();
    const QString part = lit ? u"pad-cap-" + lampName(lamp) : QStringLiteral("pad-cap");
    if (!skin.real() || !skin.has(u"parts/" + part + u".png"))
        return drawKeyCap(painter, rect, lamp, lit);
    if (lit)
        drawGlowSprite(painter, rect, lamp, keyReach);
    return skin.drawPart(painter, rect, part, 0, Qt::IgnoreAspectRatio);
}

bool drawNameplate(QPainter& painter, const QRectF& rect, const QString& text)
{
    const Skin& skin = Skin::current();
    if (!skin.real())
        return false;
    drawContactShadow(painter, rect.adjusted(1, 1, -1, -1), 2, 3);
    drawKept(painter, QStringLiteral("nameplate"), rect, 0, [&](QPainter& on, const QRectF& area) {
        if (skin.drawFrame(on, area, QStringLiteral("nameplate")))
            return on.fillRect(area.adjusted(2, 2, -2, -2), QColor(0xe0, 0xd6, 0xc4, 64)); // pale enough for dark letters
        QPainterPath plate;
        plate.addRoundedRect(area, 3, 3);
        on.setClipPath(plate);
        if (const QPixmap metal = skin.material(QStringLiteral("alu-brushed")); !metal.isNull())
            on.drawTiledPixmap(area, metal);
        else
            on.fillRect(area, QColor(0xa8, 0xa2, 0x98));
        // Warm and pale enough for dark letters.
        on.fillRect(area, QColor(0xc4, 0xb8, 0xa4, 110));
        on.fillRect(area, upright(area, QColor(255, 255, 255, 70), Qt::transparent, QColor(0, 0, 0, 70)));
        on.setClipping(false);
        slope(on, area, 3, 1.5, 190, 190);
    });
    const QRectF room = rect.adjusted(5, 0, -5, 0);
    const QString shown = painter.fontMetrics().elidedText(text, Qt::ElideRight, int(room.width()));
    painter.save();
    painter.setPen(QColor(255, 255, 255, 120));
    painter.drawText(room.translated(0, 1), Qt::AlignCenter, shown);
    painter.setPen(QColor(0x17, 0x14, 0x11));
    painter.drawText(room, Qt::AlignCenter, shown);
    painter.restore();
    return true;
}

bool drawKeyCap(QPainter& painter, const QRectF& rect, const QColor& lamp, bool lit, bool pressed, qreal pale)
{
    const Skin& skin = Skin::current();
    if (!skin.real())
        return false;
    const QColor light = lamp.isValid() ? lamp : bulb;
    drawKept(painter, QStringLiteral("key cap %1 %2 %3").arg(lit ? light.rgba() : 0).arg(pressed).arg(pale), rect, keyReach, [&](QPainter& on, const QRectF& area) {
        const qreal radius = std::min({4.0, area.width() / 5, area.height() / 5});
        if (lit)
            for (const auto& [out, strength] : {std::pair(4.0, 26), std::pair(2.5, 44), std::pair(1.0, 80)}) {
                on.setBrush(alpha(light, strength));
                on.drawRoundedRect(area.adjusted(-out, -out, out, out), radius + out, radius + out);
            }
        const QString way = pressed ? QStringLiteral("down") : QStringLiteral("up");
        const QString cap = area.width() > 1.5 * area.height() ? QStringLiteral("cap-wide") : QStringLiteral("cap");
        if (skin.drawFrame(on, area, lit ? QStringLiteral("%1-%2-%3").arg(cap, lampName(light), way) : QStringLiteral("%1-%2").arg(cap, way))) {
            if (!lit && pale > 0) {
                on.setBrush(QColor(0xff, 0xf4, 0xe0, int(pale * 255)));
                on.drawRoundedRect(area.adjusted(2, 2, -2, -2), radius - 1, radius - 1);
            }
            return;
        }
        // The bezel's hole, its far edge catching the light.
        on.setBrush(QColor(0x08, 0x07, 0x07));
        on.drawRoundedRect(area, radius, radius);
        slope(on, area, radius, 1, 70, 220, true);
        const qreal travel = keyCapTravel(pressed);
        const QRectF body = area.adjusted(1.5, 1 + travel, -1.5, -1.5);
        const QRectF top = body.adjusted(0, 0, 0, pressed ? -0.5 : -std::min(2.5, area.height() * 0.12)); // the cap's front shows under it
        const QColor face = lit ? light : mixed(QColor(0x3a, 0x38, 0x36), QColor(0xff, 0xf4, 0xe0), pale);
        on.setBrush(face.darker(lit ? 210 : 190));
        on.drawRoundedRect(body, radius - 1, radius - 1);
        on.setBrush(upright(top, face.lighter(pressed ? 108 : lit ? 118 : 150), face, face.darker(lit ? 118 : 135)));
        on.drawRoundedRect(top, radius - 1, radius - 1);
        if (lit) {
            QRadialGradient lampLight(0.5, 0.5, 0.6);
            lampLight.setCoordinateMode(QGradient::ObjectMode);
            lampLight.setColorAt(0, alpha(face.lighter(140), 170));
            lampLight.setColorAt(1, Qt::transparent);
            on.setBrush(lampLight);
            on.drawRoundedRect(top, radius - 1, radius - 1);
        }
        slope(on, top, radius - 1, 1, pressed ? 60 : lit ? 190 : 120, 110);
    });
    return true;
}

QColor keyCapInk(const QColor& lamp, bool lit)
{
    return !lit ? QColor(0xee, 0xea, 0xe2) : lamp.isValid() && qGray(lamp.rgb()) < 105 ? QColor(Qt::white) : QColor(0x14, 0x0e, 0x04);
}

bool drawStepCap(QPainter& painter, const QRectF& rect, bool paleBeat, bool lit, bool off)
{
    if (!drawKeyCap(painter, rect, off ? QColor(0x8c, 0x5e, 0x26) : bulb, lit))
        return false;
    if (paleBeat && !lit)
        painter.fillRect(rect.adjusted(2, 2, -2, -4), QColor(255, 238, 210, 62));
    return true;
}

qreal keyCapTravel(bool pressed)
{
    return pressed ? 1.5 : 0;
}

bool drawSlot(QPainter& painter, const QRectF& rect, qreal radius)
{
    if (!Skin::current().real())
        return false;
    drawSliced(painter, QStringLiteral("slot %1").arg(radius), rect, 9, [radius](QPainter& on, const QRectF& area) {
        on.setBrush(QColor(0x10, 0x0f, 0x0e));
        on.drawRoundedRect(area, radius, radius);
        for (const auto& [width, dark] : {std::pair(6.0, 50), std::pair(3.5, 90), std::pair(2.0, 150)})
            slope(on, area, radius, width, 0, dark, true);
        slope(on, area, radius, 1, 95, 255, true);
    });
    return true;
}

bool drawGlassDisplay(QPainter& painter, const QRectF& rect, const QColor& light)
{
    const Skin& skin = Skin::current();
    if (!skin.real())
        return false;
    painter.fillRect(rect.adjusted(2, 2, -2, -2), QColor(0x07, 0x09, 0x08));
    if (light.isValid())
        drawKept(painter, QStringLiteral("backlight %1").arg(light.rgba()), rect.adjusted(glassBezel, glassBezel, -glassBezel, -glassBezel), 0, [&](QPainter& on, const QRectF& area) {
            QRadialGradient glow(0.5, 0.55, 0.75);
            glow.setCoordinateMode(QGradient::ObjectMode);
            glow.setColorAt(0, alpha(light, 46));
            glow.setColorAt(1, alpha(light, 8));
            on.fillRect(area, glow);
        });
    drawGlassBezel(painter, rect);
    return true;
}

bool drawGlassBezel(QPainter& painter, const QRectF& rect)
{
    if (!Skin::current().real())
        return false;
    // The pictured one needs room for its corners.
    if (rect.height() < 34 || !Skin::current().drawFrame(painter, rect, QStringLiteral("display-glass")))
        drawSliced(painter, QStringLiteral("glass display"), rect, 14, [](QPainter& on, const QRectF& area) {
            QPainterPath bezel, pane;
            bezel.addRoundedRect(area, 4, 4);
            pane.addRoundedRect(area.adjusted(glassBezel, glassBezel, -glassBezel, -glassBezel), 3, 3);
            on.fillPath(bezel - pane, QColor(0x1c, 0x1b, 0x1a));
            slope(on, area, 4, 1, 110, 230);
            slope(on, area.adjusted(1, 1, -1, -1), 3, 2, 34, 120);
            slope(on, area.adjusted(3, 3, -3, -3), 3, 1, 75, 255, true);
            const QRectF glass = area.adjusted(glassBezel, glassBezel, -glassBezel, -glassBezel);
            for (const auto& [width, dark] : {std::pair(8.0, 36), std::pair(5.0, 60), std::pair(2.5, 110)})
                slope(on, glass, 3, width, 0, dark, true);
        });
    return true;
}

bool drawGlassEdge(QPainter& painter, const QRectF& rect)
{
    if (!Skin::current().real())
        return false;
    const QRectF pane = rect.adjusted(glassBezel, glassBezel, -glassBezel, -glassBezel);
    drawKept(painter, QStringLiteral("glass edge"), pane, 0, paintShine);
    return true;
}

bool drawVentStrip(QPainter& painter, const QRectF& rect)
{
    const Skin& skin = Skin::current();
    if (!skin.real())
        return false;
    drawKept(painter, QStringLiteral("vent strip"), rect, 0, [&](QPainter& on, const QRectF& area) {
        const int rows = std::max(1, int(area.height() / 7)), columns = std::max(1, int(area.width() / 90));
        const qreal high = std::min(4.0, area.height() / rows - 2), step = area.height() / rows, wide = area.width() / columns;
        for (int row = 0; row < rows; ++row)
            for (int column = 0; column < columns; ++column) {
                const QRectF slot(area.left() + column * wide + 4, area.top() + row * step + (step - high) / 2, wide - 8, high);
                if (skin.drawFrame(on, slot.adjusted(0, -0.5, 0, 0.5), QStringLiteral("vent-slot")))
                    continue;
                on.setBrush(QColor(255, 255, 255, 60));
                on.drawRoundedRect(slot.translated(0, 1), high / 2, high / 2);
                on.setBrush(QColor(0x05, 0x05, 0x04));
                on.drawRoundedRect(slot, high / 2, high / 2);
            }
    });
    return true;
}

bool drawLedBar(QPainter& painter, const QRectF& rect, qreal level, qreal yellow, qreal red)
{
    if (!Skin::current().real())
        return false;
    const bool upward = rect.height() > rect.width();
    const auto column = [&](bool lit) {
        return keptPicture(QStringLiteral("led bar %1 %2 %3").arg(lit).arg(yellow).arg(red), rect.size(), painter.device()->devicePixelRatioF(), [&](QPainter& on, const QRectF& area) {
            const qreal length = upward ? area.height() : area.width(), step = length > 150 ? 4 : 3;
            on.fillRect(area, QColor(0x07, 0x07, 0x06));
            for (qreal at = 0; at + step <= length + 0.01; at += step) {
                const qreal share = (at + step / 2) / length;
                const QColor lamp = share > red ? QColor(0xff, 0x45, 0x30) : share > yellow ? QColor(0xff, 0xc4, 0x2e) : QColor(0x8c, 0xe8, 0x2c);
                const QRectF led = upward ? QRectF(area.left(), area.bottom() - at - step + 1, area.width(), step - 1) : QRectF(area.left() + at, area.top(), step - 1, area.height());
                on.fillRect(led, lit ? lamp : mixed(QColor(0x14, 0x14, 0x12), lamp, 0.13));
                if (lit)
                    on.fillRect(led.adjusted(led.width() * 0.25, led.height() * 0.25, -led.width() * 0.25, -led.height() * 0.25), QColor(255, 255, 255, 70));
            }
        });
    };
    painter.drawPixmap(rect.topLeft(), column(false));
    const qreal length = upward ? rect.height() : rect.width(), step = length > 150 ? 4 : 3;
    const qreal shown = std::min(length, step * std::round(std::clamp(level, 0.0, 1.0) * length / step));
    if (shown < step)
        return true;
    const QPixmap lit = column(true);
    const QRectF part = upward ? QRectF(0, length - shown, rect.width(), shown) : QRectF(0, 0, shown, rect.height());
    const qreal ratio = lit.devicePixelRatio();
    painter.drawPixmap(part.translated(rect.topLeft()), lit, QRectF(part.topLeft() * ratio, part.size() * ratio));
    return true;
}

QColor drawScribbleCap(QPainter& painter, const QRectF& rect, const QColor& colour, bool selected)
{
    const Skin& skin = Skin::current();
    if (!skin.real())
        return {};
    const QColor face = plastic(colour).lighter(selected ? 120 : 100);
    drawKept(painter, QStringLiteral("scribble cap %1 %2").arg(face.rgba()).arg(selected), rect, 3, [&](QPainter& on, const QRectF& area) {
        if (selected)
            halo(on, area, 3, bulb, 120);
        else
            contactShadow(on, area.adjusted(0.5, 0.5, -0.5, -0.5), 3);
        on.setBrush(QColor(0x0a, 0x09, 0x08));
        on.drawRoundedRect(area, 3, 3);
        const QRectF cap = area.adjusted(1, 1, -1, -1);
        if (skin.drawFrame(on, cap, QStringLiteral("scribble-cap"))) {
            on.setCompositionMode(QPainter::CompositionMode_SourceAtop);
            on.fillRect(cap, alpha(face, 170));
            on.setCompositionMode(QPainter::CompositionMode_SourceOver);
        } else {
            on.setBrush(upright(cap, face.lighter(122), face, face.darker(128)));
            on.drawRoundedRect(cap, 2.5, 2.5);
        }
        slope(on, cap, 2.5, 1.5, 150, 120);
    });
    return qGray(face.rgb()) > 105 ? QColor(0x12, 0x10, 0x0e) : QColor(0xf6, 0xf2, 0xea);
}

void drawScreen(QPainter& painter, const QRectF& rect, bool graticule)
{
    if (!Skin::current().real())
        return painter.fillRect(rect, theme().color(QStringLiteral("color.bg.inset")));
    const auto paint = [graticule](QPainter& p, const QRectF& whole) {
        paintTube(p, whole, QColor(0x10, 0x14, 0x13));
        if (!graticule)
            return;
        p.setRenderHint(QPainter::Antialiasing, false);
        p.setPen(etched({}));
        const qreal step = whole.height() / std::max(2.0, std::round(whole.height() / 32));
        for (qreal y = step; y < whole.height() - 1; y += step)
            p.drawLine(QPointF(0, y), QPointF(whole.width(), y));
        for (qreal x = std::fmod(whole.width() / 2, step); x < whole.width(); x += step)
            p.drawLine(QPointF(x, 0), QPointF(x, whole.height()));
    };
    painter.drawPixmap(rect.topLeft(), keptPicture(graticule ? QStringLiteral("graticule") : QStringLiteral("screen"), rect.size(), painter.device()->devicePixelRatioF(), paint));
}

void drawReadout(QPainter& painter, const QRectF& rect, const QColor& flat)
{
    if (!Skin::current().real())
        return painter.fillRect(rect, flat);
    painter.drawPixmap(rect.topLeft(), keptPicture(QStringLiteral("readout"), rect.size(), painter.device()->devicePixelRatioF(), [](QPainter& p, const QRectF& r) {
        p.setPen(Qt::NoPen);
        p.setBrush(upright(r, QColor(0x12, 0x11, 0x10), QColor(0x5b, 0x59, 0x54), QColor(0xa5, 0xa1, 0x98)));
        p.drawRoundedRect(r, 2.5, 2.5);
        p.setBrush(upright(r, QColor(0x8b, 0x88, 0x80), QColor(0x57, 0x55, 0x50), QColor(0x24, 0x23, 0x21)));
        p.drawRoundedRect(r.adjusted(0.5, 0.5, -0.5, -0.5), 2, 2);
        paintTube(p, r.adjusted(1.5, 1.5, -1.5, -1.5));
    }));
}

qreal screenRim()
{
    if (!Skin::current().real())
        return 0;
    const NineSlice& bezel = Skin::current().frame(QStringLiteral("display-bezel"));
    return bezel.isNull() ? 7 : bezel.edges().left();
}

QColor etched(const QColor& flat)
{
    return Skin::current().real() ? QColor(196, 208, 202, flat == theme().color(QStringLiteral("color.grid.major")) ? 46 : 24) : flat;
}

QColor phosphor(const QColor& flat)
{
    return Skin::current().real() ? QColor(0xff, 0xd5, 0x8a) : flat;
}

QColor afterglow(const QColor& flat, int alpha)
{
    return Skin::current().real() ? QColor(92, 214, 190, alpha) : flat;
}

void drawBeam(QPainter& painter, const QPainterPath& line, const QPen& pen)
{
    painter.setBrush(Qt::NoBrush);
    if (Skin::current().real()) {
        painter.setRenderHint(QPainter::Antialiasing);
        painter.setPen(QPen(alpha(pen.color(), 46), pen.widthF() + 2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        painter.drawPath(line);
    }
    painter.setPen(pen);
    painter.drawPath(line);
}

void drawBeam(QPainter& painter, const QPolygonF& line, const QPen& pen)
{
    QPainterPath path;
    path.addPolygon(line);
    drawBeam(painter, path, pen);
}

void drawHaze(QPainter& painter, const QPolygonF& line, const QColor& colour)
{
    if (!Skin::current().real())
        return;
    for (const auto [off, share] : {std::pair(-1, 0.18), std::pair(2, 0.18)}) {
        painter.setPen(QPen(alpha(colour, int(colour.alpha() * share)), 0));
        painter.drawPolyline(line.translated(0, off));
    }
}

QBrush lens(QPointF centre, qreal radius, const QColor& colour)
{
    if (!Skin::current().real())
        return colour;
    QRadialGradient light(centre, radius, centre - QPointF(radius, radius) * 0.3);
    light.setColorAt(0, colour.lighter(165));
    light.setColorAt(0.55, colour);
    light.setColorAt(1, colour.darker(150));
    return light;
}

void drawHalo(QPainter& painter, QPointF centre, qreal radius, const QColor& colour)
{
    if (!Skin::current().real())
        return;
    QRadialGradient light(centre, radius * 2.6);
    light.setColorAt(0, alpha(colour, 70));
    light.setColorAt(0.4, alpha(colour, 30));
    light.setColorAt(1, alpha(colour, 0));
    painter.setPen(Qt::NoPen);
    painter.setBrush(light);
    painter.drawEllipse(centre, radius * 2.6, radius * 2.6);
}

namespace hardware {

namespace {

QColor accent()
{
    static const QColor colour = theme().color(QStringLiteral("color.accent.default"));
    return colour;
}

QColor black(double share)
{
    return QColor::fromRgbF(0, 0, 0, float(share));
}

QColor white(double share)
{
    return QColor::fromRgbF(1, 0.97f, 0.91f, float(share));
}

QLinearGradient down(const QRectF& rect, const QColor& top, const QColor& bottom)
{
    QLinearGradient shade(rect.topLeft(), rect.bottomLeft());
    shade.setColorAt(0, top);
    shade.setColorAt(1, bottom);
    return shade;
}

void rounded(QPainter& painter, const QRectF& rect, double radius, const QBrush& brush)
{
    painter.setPen(Qt::NoPen);
    painter.setBrush(brush);
    painter.drawRoundedRect(rect, radius, radius);
}

// What `draw` makes of a rect of this size at the origin, `spill` wider on every side for its shadow.
template <class Draw>
void rendered(QPainter& painter, const QRectF& rect, const QString& kind, double spill, const Draw& draw)
{
    if (rect.width() < 1 || rect.height() < 1)
        return;
    const QSizeF whole = rect.size() + QSizeF(2 * spill, 2 * spill);
    painter.drawPixmap(rect.topLeft() - QPointF(spill, spill), keptPicture(kind, whole, painter.device()->devicePixelRatioF(), [&](QPainter& layer, const QRectF&) {
        layer.setRenderHint(QPainter::SmoothPixmapTransform);
        layer.translate(spill, spill);
        draw(layer, QRectF(QPointF(), rect.size()));
    }));
}

bool real()
{
    return Skin::current().real();
}

} // namespace

void panel(QPainter& painter, const QRectF& rect, const QColor& flat, const QColor& coat, double light, int piece)
{
    if (!real()) {
        painter.fillRect(rect, flat);
        if (coat.isValid())
            painter.fillRect(rect, coat);
        return;
    }
    piece %= 4;
    rendered(painter, rect, QStringLiteral("module %1 %2 %3").arg(coat.isValid() ? coat.rgba() : 0).arg(light).arg(piece), 0, [&](QPainter& p, const QRectF& r) {
        QPainterPath outline;
        outline.addRoundedRect(r, 2.5, 2.5);
        p.setClipPath(outline);
        if (!drawSurface(p, r, QStringLiteral("housing"), {piece * 131., 0}))
            p.fillRect(r, QColor(50, 49, 46));
        // The second coat is worn off further down.
        if (coat.isValid()) {
            QLinearGradient worn = hardware::down(r, coat, alpha(coat, coat.alpha() / 6));
            worn.setFinalStop(0, r.height() * 0.6);
            p.fillRect(r, worn);
        }
        QLinearGradient across(r.topLeft(), r.topRight());
        across.setColorAt(0, white(0.11));
        across.setColorAt(0.3, white(0.03));
        across.setColorAt(1, black(0.2));
        p.fillRect(r, across);
        p.fillRect(r, down(r, white(0.08), black(0.3)));
        if (light)
            p.fillRect(r, light > 0 ? white(0.14 * light) : black(-0.42 * light));
        p.fillRect(QRectF(0, 0, r.width(), 1), white(0.45));
        p.fillRect(QRectF(0, 1, r.width(), 1), white(0.14));
        p.fillRect(QRectF(0, 0, 1, r.height()), white(0.34));
        p.fillRect(QRectF(1, 0, 1, r.height()), white(0.1));
        p.fillRect(QRectF(r.right() - 3, 0, 1, r.height()), black(0.16));
        p.fillRect(QRectF(r.right() - 2, 0, 1, r.height()), black(0.34));
        p.fillRect(QRectF(r.right() - 1, 0, 1, r.height()), black(0.65));
        p.fillRect(QRectF(0, r.bottom() - 2, r.width(), 1), black(0.3));
        p.fillRect(QRectF(0, r.bottom() - 1, r.width(), 1), black(0.7));
        if (light > 0) {
            QColor rim = accent();
            rim.setAlphaF(0.6f);
            p.setPen(QPen(rim, 1));
            p.setBrush(Qt::NoBrush);
            p.drawRoundedRect(r.adjusted(0.5, 0.5, -0.5, -0.5), 2.5, 2.5);
        }
    });
}

void rim(QPainter& painter, const QRectF& rect)
{
    if (!real())
        return;
    rendered(painter, rect, QStringLiteral("rim"), 0, [](QPainter& p, const QRectF& r) {
        rounded(p, r, 2.5, white(0.06));
        QColor lit = accent();
        lit.setAlphaF(0.85f);
        p.setPen(QPen(lit, 1.5));
        p.setBrush(Qt::NoBrush);
        p.drawRoundedRect(r.adjusted(0.75, 0.75, -0.75, -0.75), 2.5, 2.5);
    });
}

void recess(QPainter& painter, const QRectF& rect, const QColor& flat, double depth)
{
    if (!real())
        return painter.fillRect(rect, flat);
    if (depth == 1) {
        drawWell(painter, rect);
        return;
    }
    painter.fillRect(rect, black(depth));
    drawRecess(painter, rect);
    painter.fillRect(QRectF(rect.left(), rect.bottom() - 1, rect.width(), 1), white(0.2));
}

void slat(QPainter& painter, const QRectF& rect, const QColor& flat, double lit, const QColor& glow)
{
    if (!real())
        return painter.fillRect(rect, flat);
    ::drawSlot(painter, rect);
    lit = std::round(lit * 10) / 10;
    if (!lit)
        return;
    const QColor lamp = glow.isValid() ? glow : accent();
    rendered(painter, rect, QStringLiteral("slat %1 %2").arg(lit).arg(lamp.rgb()), 0, [lit, lamp](QPainter& p, const QRectF& r) {
        const QRectF pane = r.adjusted(1.5, 2, -1.5, -1.5);
        // The light that gets past the slat's edges.
        rounded(p, r.adjusted(0.5, 0.5, -0.5, -0.5), 2, alpha(lamp, int(150 * lit)));
        rounded(p, pane, 1.5, down(pane, mixed(QColor(0x45, 0x42, 0x3e), lamp.darker(185), lit), mixed(QColor(0x25, 0x23, 0x21), lamp.darker(290), lit)));
        QRadialGradient bulb(pane.center(), pane.width() / 2);
        QColor warm = lamp;
        warm.setAlphaF(float(0.22 * lit));
        bulb.setColorAt(0, warm);
        warm.setAlpha(0);
        bulb.setColorAt(1, warm);
        rounded(p, pane, 1.5, bulb);
        p.fillRect(QRectF(pane.left() + 1, pane.top(), pane.width() - 2, 1), white(0.2));
    });
}

void groove(QPainter& painter, const QRectF& rect, const QColor& flat)
{
    if (!real())
        return painter.fillRect(rect, flat);
    painter.fillRect(rect, black(0.7));
    painter.fillRect(rect.translated(0, rect.height()), white(0.16));
}

void lamp(QPainter& painter, const QRectF& rect, const QColor& flat, bool on)
{
    painter.setPen(Qt::NoPen);
    if (!real()) {
        painter.setBrush(flat);
        painter.drawEllipse(rect);
        return;
    }
    rendered(painter, rect, QStringLiteral("lamp %1 %2").arg(flat.rgb()).arg(on), 4, [&](QPainter& p, const QRectF& r) {
        p.setPen(Qt::NoPen);
        if (on) {
            QRadialGradient halo(r.center(), r.width() / 2 + 4);
            QColor spill = flat;
            spill.setAlphaF(0.6f);
            halo.setColorAt(0.2, spill);
            spill.setAlpha(0);
            halo.setColorAt(1, spill);
            p.setBrush(halo);
            p.drawEllipse(r.adjusted(-4, -4, 4, 4));
        }
        p.setBrush(QColor(8, 8, 8));
        p.drawEllipse(r.adjusted(-1, -1, 1, 1));
        p.setBrush(lens(r.center(), r.width() * 0.6, on ? flat : QColor(0x44, 0x3e, 0x35)));
        p.drawEllipse(r);
    });
}

void faderSlot(QPainter& painter, const QRectF& rect, const QColor& flat)
{
    if (!real())
        return painter.fillRect(rect, flat);
    rendered(painter, rect.adjusted(-4, -2, 4, 2), QStringLiteral("fader slot"), 0, [](QPainter& p, const QRectF& r) {
        if (Skin::current().drawFrame(p, r, QStringLiteral("fader-slot")))
            return;
        QLinearGradient plate(r.topLeft(), r.topRight());
        plate.setColorAt(0, QColor(0x6c, 0x69, 0x63));
        plate.setColorAt(0.25, QColor(0x45, 0x43, 0x3f));
        plate.setColorAt(1, QColor(0x22, 0x21, 0x1f));
        rounded(p, r, 2, black(0.8));
        rounded(p, r.adjusted(0.5, 0.5, -0.5, -0.5), 2, plate);
        const QRectF slot = r.adjusted(3.5, 1.5, -3.5, -1.5);
        rounded(p, slot.translated(0.8, 0.5), 2, white(0.3));
        rounded(p, slot, 2, QColor(2, 2, 2));
    });
}

void vents(QPainter& painter, const QRectF& rect)
{
    if (!real())
        return;
    rendered(painter, rect, QStringLiteral("vents"), 0, [](QPainter& p, const QRectF& r) {
        for (double y = 0; y + 6 <= r.height(); y += 13) {
            rounded(p, QRectF(0, y + 1, r.width(), 5), 2.5, white(0.2));
            rounded(p, QRectF(0, y, r.width(), 5), 2.5, QColor(5, 5, 4));
        }
    });
}

int vuStep(double position)
{
    return int(std::lround(std::clamp(position, 0., 1.) * 48));
}

void vu(QPainter& painter, const QRectF& rect, double position)
{
    if (!real())
        return;
    rendered(painter, rect, QStringLiteral("vu %1").arg(vuStep(position)), 0, [position](QPainter& p, const QRectF& r) {
        p.fillRect(r, QColor(8, 7, 6)); // opaque, so a needle needs nothing drawn under it
        rounded(p, r, 3, white(0.3));
        rounded(p, r.adjusted(0, 0, -0.5, -1), 3, QColor(8, 7, 6));
        const QRectF face = r.adjusted(2.5, 2.5, -2.5, -3);
        QPainterPath opening;
        opening.addRoundedRect(face, 1.5, 1.5);
        p.setClipPath(opening);
        if (!Skin::current().drawPart(p, face, QStringLiteral("vu-face"), 0, Qt::IgnoreAspectRatio))
            p.fillRect(face, QColor(0xf3, 0xdf, 0xb4));
        // Lit by a bulb below.
        QRadialGradient bulb(QPointF(face.center().x(), face.bottom()), face.width() * 0.7);
        bulb.setColorAt(0, QColor(255, 190, 70, 120));
        bulb.setColorAt(1, QColor(120, 62, 10, 120));
        p.fillRect(face, bulb);
        const QPointF pivot(face.center().x(), face.bottom() + face.height() * 0.5);
        const double reach = face.height() * 1.28;
        const auto at = [&](double share, double length) {
            const double angle = (share - 0.5) * 1.5;
            return pivot + QPointF(std::sin(angle), -std::cos(angle)) * length;
        };
        const double red = 100. / 115; // 0 dBFS on the meters' scale
        for (int tick = 0; tick <= 10; ++tick) {
            const double share = tick / 10.;
            p.setPen(QPen(share > red ? QColor(0xb8, 0x1c, 0x12) : QColor(0x2a, 0x1d, 0x10), share > red ? 1.4 : 0.9));
            p.drawLine(at(share, reach), at(share, reach - (tick % 5 ? 3 : 5)));
        }
        const double shown = vuStep(position) / 48.;
        p.setPen(QPen(black(0.28), 1.6));
        p.drawLine(at(shown, 0) + QPointF(1.2, 1), at(shown, reach - 1) + QPointF(1.2, 1));
        p.setPen(QPen(QColor(0x14, 0x0d, 0x08), 1.1));
        p.drawLine(pivot, at(shown, reach - 1));
        QLinearGradient shade(face.topLeft(), face.bottomLeft());
        shade.setColorAt(0, black(0.5));
        shade.setColorAt(0.25, black(0));
        p.fillRect(face, shade);
        QPainterPath glare;
        glare.addPolygon(QPolygonF({face.topLeft(), face.topLeft() + QPointF(face.width() * 0.6, 0), face.topLeft() + QPointF(face.width() * 0.35, face.height()), face.bottomLeft()}));
        p.fillPath(glare, white(0.16));
    });
}

void segments(QPainter& painter, const QRectF& rect)
{
    for (double y = rect.bottom() - 1; real() && y >= rect.top(); y -= 3)
        painter.fillRect(QRectF(rect.left(), y, rect.width(), 1), black(0.65));
}

void faderCap(QPainter& painter, const QRectF& rect, bool selected)
{
    rendered(painter, rect, QStringLiteral("fader cap %1").arg(selected), 6, [selected](QPainter& p, const QRectF& r) {
        drawContactShadow(p, r, 2.5, 3);
        if (!Skin::current().drawPart(p, r, QStringLiteral("fader-cap-console"), 0, Qt::IgnoreAspectRatio)) {
            QLinearGradient metal(r.topLeft(), r.bottomLeft());
            for (const auto& [at, shade] : {std::pair{0., 0xf4f2ecu}, {0.1, 0xc9c6beu}, {0.38, 0x94918au}, {0.47, 0x53514cu}, {0.54, 0xb5b2aau}, {0.62, 0xdedbd3u}, {0.9, 0x8e8b84u}, {1., 0x4a4844u}})
                metal.setColorAt(at, QColor(shade));
            rounded(p, r, 2.5, black(0.85));
            rounded(p, r.adjusted(0.5, 0.5, -0.5, -0.5), 2, metal);
            for (const double y : {0.18, 0.27, 0.73, 0.82}) {
                p.fillRect(QRectF(2, r.height() * y, r.width() - 4, 1), black(0.28));
                p.fillRect(QRectF(2, r.height() * y + 1, r.width() - 4, 1), white(0.3));
            }
            p.fillRect(QRectF(1, 2, 1, r.height() - 4), white(0.5));
            p.fillRect(QRectF(r.right() - 2, 2, 1, r.height() - 4), black(0.3));
            p.fillRect(QRectF(1, r.center().y() - 0.5, r.width() - 2, 1), black(0.9));
        }
        if (selected)
            p.fillRect(QRectF(2, r.center().y() - 1, r.width() - 4, 2), accent());
    });
}

void key(QPainter& painter, const QRectF& rect, bool down)
{
    rendered(painter, rect, QStringLiteral("key %1").arg(down), 0, [down](QPainter& p, const QRectF& r) {
        rounded(p, r, 3, black(0.85));
        const QRectF cap = down ? r.adjusted(1.5, 2, -1, -1) : r.adjusted(1, 0.5, -1.5, -2);
        rounded(p, cap, 2, hardware::down(cap, QColor(down ? 0x2b2926u : 0x5c5954u), QColor(down ? 0x3a3834u : 0x2f2d2au)));
        p.fillRect(QRectF(cap.left() + 2, cap.top() + (down ? 0 : 0.5), cap.width() - 4, 1), down ? black(0.5) : white(0.3));
    });
}

void knob(QPainter& painter, const QRectF& dial)
{
    const double radius = dial.width() / 2;
    const QPointF centre = dial.center();
    const auto disc = [&](const QPointF& at, double share, const QBrush& brush) {
        painter.setBrush(brush);
        painter.drawEllipse(at, radius * share, radius * share);
    };
    painter.setPen(Qt::NoPen);
    QRadialGradient shadow(centre + QPointF(radius, radius) * 0.1, radius * 0.9);
    shadow.setColorAt(0.75, black(0.6));
    shadow.setColorAt(1, black(0));
    disc(centre + QPointF(radius, radius) * 0.1, 0.9, shadow);
    QLinearGradient skirt(dial.topLeft(), dial.bottomRight());
    skirt.setColorAt(0.15, QColor(0x8a8780u));
    skirt.setColorAt(0.5, QColor(0x35332fu));
    skirt.setColorAt(0.9, QColor(0x0e0d0cu));
    disc(centre, 0.88, QColor(6, 6, 6));
    disc(centre, 0.82, skirt);
    painter.setPen(QPen(black(0.55), 0.8));
    for (int tooth = 0; tooth < 24; ++tooth) {
        const double angle = tooth * std::numbers::pi / 12;
        const QPointF out(std::cos(angle), std::sin(angle));
        painter.drawLine(centre + out * radius * 0.68, centre + out * radius * 0.82);
    }
    painter.setPen(Qt::NoPen);
    QConicalGradient turned(centre, 60);
    for (const auto& [at, shade] : {std::pair{0., 0x3a3835u}, {0.14, 0x6b6862u}, {0.28, 0x35332fu}, {0.5, 0x25231fu}, {0.64, 0x4c4a45u}, {0.78, 0x25231fu}, {1., 0x3a3835u}})
        turned.setColorAt(at, QColor(shade));
    disc(centre, 0.68, white(0.35));
    disc(centre + QPointF(0.4, 0.5), 0.65, turned);
}

} // namespace hardware
