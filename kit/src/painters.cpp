// The design's shared pieces, each drawn in one call from
// the theme tokens so every window paints them alike. Declared in style.h.
#include "iconbutton.h"
#include "style.h"
#include "theme.h"
#include "theme/sheetmetal.h"
#include "theme/skin.h"
#include "theme/solids.h"

#include <QGuiApplication>
#include <QHash>
#include <QPainter>
#include <QToolBar>
#include <QPainterPath>
#include <QRegularExpression>

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <tuple>

namespace {

QColor color(const char* key)
{
    static QHash<const char*, QColor> cache;
    const auto cached = cache.constFind(key);
    return cached != cache.cend() ? *cached : *cache.insert(key, theme().color(QStringLiteral("color.") + QLatin1StringView(key)));
}

int metric(const char* key)
{
    static QHash<const char*, int> cache;
    const auto cached = cache.constFind(key);
    return cached != cache.cend() ? *cached : *cache.insert(key, theme().metric(QLatin1StringView(key)));
}

QFont fontOf(const char* size, QFont::Weight weight = QFont::Normal, bool mono = false)
{
    QFont font = QGuiApplication::font();
    if (mono)
        font.setFamilies(theme().families(QStringLiteral("font.family.value")));
    font.setPixelSize(metric(size));
    font.setWeight(weight);
    return font;
}

void setFont(QPainter& painter, const char* size, QFont::Weight weight = QFont::Normal, bool mono = false)
{
    painter.setFont(fontOf(size, weight, mono));
}

QFont plateFont()
{
    return fontOf("font.size.sm", QFont::DemiBold);
}

int plateIconWidth(bool icon)
{
    return icon ? metric("space.1") + metric("icon.size.sm") : 0;
}

void icon(QPainter& painter, const QString& name, const QRectF& area, const QColor& tint, const char* size = "icon.size.sm")
{
    const int side = int(std::min({area.width(), area.height(), qreal(metric(size))}));
    painter.drawPixmap(QPointF(area.x() + (area.width() - side) / 2, area.y() + (area.height() - side) / 2),
                       tintedIcon(name, side, tint, painter.device()->devicePixelRatioF()));
}

void well(QPainter& painter, const QRectF& rect, const QColor& fill, const char* radius = "radius.md")
{
    painter.setPen(Qt::NoPen);
    painter.setBrush(fill);
    painter.drawRoundedRect(rect, metric(radius), metric(radius));
}

// A small display: dark behind glass in a bezel.
void screen(QPainter& painter, const QRectF& rect)
{
    if (!drawDisplay(painter, rect))
        well(painter, rect, color("bg.inset"), "radius.lg");
}

// `text` as the segments that are lit, or every segment there is, on `cell` wide places.
QPainterPath segments(const QRectF& rect, const QString& text, qreal cell, qreal height, bool all)
{
    // The bars of 0 to 9 from the lowest bit: top, top right, bottom right, bottom, bottom left, top left, middle.
    constexpr std::array<int, 10> figures{0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f};
    // On whole pixels, as the bars are two of them thick.
    const qreal thick = std::max(2.0, std::round(height / 8)), w = std::floor(cell - 1.5), half = height / 2;
    const auto points = [](QChar sign) { return sign == u'.' || sign == u':'; };
    const qreal narrow = 0.5 * cell;
    qreal wide = 0;
    for (const QChar sign : text)
        wide += points(sign) ? narrow : cell;
    QPainterPath path;
    path.setFillRule(Qt::WindingFill);
    const auto bar = [&](QPointF from, QPointF to) {
        const QPointF along = (to - from) / std::hypot(to.x() - from.x(), to.y() - from.y()), across(-along.y() * thick / 2, along.x() * thick / 2);
        from += along * thick * 0.1;
        to -= along * thick * 0.1;
        path.addPolygon(QPolygonF{from, from + across + along * thick / 2, to + across - along * thick / 2, to, to - across - along * thick / 2, from - across + along * thick / 2, from});
    };
    qreal x = rect.center().x() - wide / 2;
    const qreal top = std::round(rect.center().y() - half);
    for (const QChar sign : text) {
        const QPointF a(std::round(x + (cell - w) / 2) + thick / 2, top + thick / 2), b(a.x() + w - thick, a.y());
        const QPointF down(0, half - thick / 2);
        if (points(sign)) {
            for (const qreal y : sign == u'.' ? std::vector{height - thick} : std::vector{0.3 * height, 0.7 * height})
                path.addEllipse(QPointF(x + narrow / 2, top + y), thick * 0.65, thick * 0.65);
        } else if (sign == u'/') {
            bar(a + 2 * down, b);
        } else {
            const int lit = sign.isDigit() ? all ? 0x7f : figures[sign.digitValue()] : 0x40;
            const QPointF from[]{a, b, b + down, a + 2 * down, a + down, a, a + down}, to[]{b, b + down, b + 2 * down, b + 2 * down, a + 2 * down, a + down, b + down};
            for (int i = 0; i < 7; ++i)
                if (lit >> i & 1)
                    bar(from[i], to[i]);
        }
        x += points(sign) ? narrow : cell;
    }
    return path;
}

// Text on a display: where the screen is a real one it is amber, with its figures in segments.
void screenText(QPainter& painter, const QRectF& rect, const QString& text, const QColor& flat)
{
    if (!Skin::current().real()) {
        painter.setPen(flat);
        painter.drawText(rect, Qt::AlignCenter, text);
        return;
    }
    static const QRegularExpression figures(QStringLiteral("^[0-9./:-]+$"));
    if (figures.match(text).hasMatch()) {
        const QFontMetricsF font(painter.font());
        const qreal cell = font.horizontalAdvance(u'0'), height = 2 * std::round(std::min(rect.height() - 2, painter.font().pixelSize() * 0.95) / 2);
        QColor unlit = color("active.default");
        unlit.setAlpha(24);
        painter.fillPath(segments(rect, text, cell, height, true), unlit);
        painter.fillPath(segments(rect, text, cell, height, false), color("active.hover"));
        return;
    }
    painter.setPen(color("active.hover"));
    painter.drawText(rect, Qt::AlignCenter, text);
}

// Design B derives a hue's other shades at fixed lightness: header band, ink and lit step.
QColor atLightness(const QColor& hue, double lightness, double saturation)
{
    const QColor hsl = hue.toHsl();
    return QColor::fromHslF(std::max(0.0f, hsl.hslHueF()), hsl.hslSaturationF() < 0.05 ? 0 : saturation, lightness);
}

// Dark ink has more contrast than light ink above this luminance (WCAG's relative luminance).
bool wantsDarkInk(const QColor& ground)
{
    const auto linear = [](double value) { return value <= 0.04045 ? value / 12.92 : std::pow((value + 0.055) / 1.055, 2.4); };
    return 0.2126 * linear(ground.redF()) + 0.7152 * linear(ground.greenF()) + 0.0722 * linear(ground.blueF()) > 0.18;
}

QPixmap tintedPixmap(QPixmap pixmap, const QColor& tint)
{
    QPainter painter(&pixmap);
    painter.setCompositionMode(QPainter::CompositionMode_SourceIn);
    painter.fillRect(pixmap.rect(), tint);
    return pixmap;
}

QColor grey(const QColor& colour)
{
    const int level = qGray(colour.rgb());
    return QColor(level, level, level);
}

} // namespace

QColor inkOn(const QColor& ground)
{
    return wantsDarkInk(ground) ? atLightness(ground, 0.12, 0.85) : theme().color(QStringLiteral("color.clipText"));
}

QColor clipHeader(const QColor& body)
{
    return body.lighter(168);
}

QColor clipInk(const QColor& body)
{
    // A grey body is a muted clip, whose content greys out with it.
    if (body.hslSaturationF() < 0.1)
        return color("text.muted");
    return atLightness(body, wantsDarkInk(body) ? 0.12 : 0.88, 0.85);
}

QColor contentColour(quint32 rgb, quint64 id)
{
    return rgb ? QColor::fromRgb(rgb) : theme().color(QStringLiteral("color.clip.%1").arg(id % 10 + 1, 2, 10, QChar(u'0')));
}

QColor stepColour(bool lit, const QColor& channel, int step, bool channelOff)
{
    if (lit)
        return channelOff ? atLightness(channel, 0.42, 0.3) : atLightness(channel, 0.82, 1.0);
    return color(step / 4 % 2 ? "step.offAlt" : "step.off");
}

void drawLetterButton(QPainter& painter, const QRectF& rect, QChar letter, bool on, const char* litColour)
{
    const QColor lit = litColour ? color(litColour) : letter == u'M' ? color("mute.default") : letter == u'S' ? color("solo.default") : color("record.default");
    drawWordButton(painter, rect, letter, on, lit, color(letter == u'R' && !litColour ? "text.primary" : "text.onActive"));
}

void drawWordButton(QPainter& painter, const QRectF& rect, const QString& word, bool on, const QColor& lit, const QColor& ink)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    const bool cap = drawKeyCap(painter, rect, lit, on, on);
    if (!cap)
        well(painter, rect, on ? lit : color("surface.default"), "radius.sm");
    setFont(painter, "font.size.xs", QFont::DemiBold);
    painter.setPen(cap ? keyCapInk(lit, on) : on ? ink : color("text.secondary"));
    painter.drawText(rect.translated(0, cap ? keyCapTravel(on) : 0), Qt::AlignCenter, word);
    painter.restore();
}

QRectF drawClip(QPainter& painter, const QRectF& box, const ClipLook& look)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    QColor body = look.muted ? look.colour : plastic(look.colour);
    if (look.kind == ClipKind::Automation)
        body = body.darker(130);
    QColor header = clipHeader(look.muted ? look.colour : plastic(look.colour));
    if (look.muted) {
        body = grey(body);
        header = grey(header);
    }
    const qreal radius = metric("radius.sm");
    const qreal title = !look.titled ? 0 : std::min<qreal>(metric("size.clipHeader"), box.height());
    const QRectF band(box.left(), box.top(), box.width(), title);
    const QColor edge = look.recording ? color("record.default") : look.selected ? color("text.primary") : QColor();
    QPainterPath shape;
    shape.addRoundedRect(box, radius, radius);
    painter.setClipPath(shape, Qt::IntersectClip);
    painter.fillRect(box, body);
    painter.fillRect(band, header);
    painter.setClipping(false);
    if (edge.isValid()) {
        painter.setPen(QPen(edge, 1.5));
        painter.setBrush(Qt::NoBrush);
        painter.drawRoundedRect(box.adjusted(0.75, 0.75, -0.75, -0.75), radius, radius);
    }
    if (look.titled && band.width() > title) {
        const QColor ink = look.muted ? color("text.muted") : inkOn(header);
        const char* kind = look.kind == ClipKind::Pattern ? "pattern-mode" : look.kind == ClipKind::Audio ? "audio-track" : "automation";
        const QRectF mark(band.left() + 2, band.top(), title, title);
        icon(painter, QString::fromLatin1(kind), mark.adjusted(2, 2, -2, -2), ink);
        setFont(painter, "font.size.sm", QFont::DemiBold);
        painter.setPen(ink);
        const qreal sparkle = look.assistant ? 13 : 0;
        if (look.assistant)
            icon(painter, QStringLiteral("assistant"), QRectF(mark.right() + 2, band.center().y() - 5, 10, 10), ink);
        const QRectF label = band.adjusted(mark.width() + 4 + sparkle, 0, -4, 0);
        painter.drawText(label, Qt::AlignVCenter | Qt::AlignLeft, painter.fontMetrics().elidedText(look.name, Qt::ElideRight, int(label.width())));
    }
    painter.restore();
    return box.adjusted(0, title, 0, 0);
}

void drawClipNotes(QPainter& painter, const QRectF& body, std::span<const QRectF> notes, const QColor& clip)
{
    const QColor ink = clipInk(clip);
    for (const QRectF& note : notes)
        painter.fillRect(QRectF(body.left() + note.left() * body.width(), body.top() + note.top() * body.height(),
                                std::max(1.0, note.width() * body.width()), std::max(2.0, note.height() * body.height())),
                         ink);
}

void drawClipWaveform(QPainter& painter, const QRectF& body, std::span<const std::pair<float, float>> minMax, const QColor& clip)
{
    if (minMax.empty())
        return;
    const QColor ink = clipInk(clip);
    const qreal middle = body.center().y();
    const qreal half = body.height() / 2 - 1;
    const qreal step = body.width() / qreal(minMax.size());
    for (std::size_t i = 0; i < minMax.size(); ++i) {
        const auto [low, high] = minMax[i];
        painter.fillRect(QRectF(body.left() + qreal(i) * step, middle - high * half, std::max(1.0, step), std::max(1.0, qreal(high - low) * half)), ink);
    }
}

void drawClipCurve(QPainter& painter, const QRectF& body, std::span<const QPointF> points, const QColor& ink, std::span<const QPointF> marks)
{
    if (points.empty())
        return;
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    const auto at = [&](QPointF point) { return QPointF(body.left() + point.x() * body.width(), body.bottom() - point.y() * body.height()); };
    QPolygonF line;
    for (QPointF point : points)
        line << at(point);
    QPolygonF dots;
    for (QPointF point : marks.empty() ? points : marks)
        dots << at(point);
    painter.setPen(QPen(ink, 1.5));
    painter.drawPolyline(line);
    const qreal dot = metric("space.2");
    painter.setBrush(color("bg.base"));
    for (QPointF point : dots)
        painter.drawEllipse(point, dot / 2, dot / 2);
    painter.restore();
}

void drawColourBand(QPainter& painter, const QRectF& band, const QColor& colour)
{
    if (!Skin::current().real())
        return painter.fillRect(band, colour);
    QLinearGradient enamel(band.topLeft(), band.width() < band.height() ? band.topRight() : band.bottomLeft());
    enamel.setColorAt(0, colour.lighter(150));
    enamel.setColorAt(0.5, colour);
    enamel.setColorAt(1, colour.darker(190));
    painter.fillRect(band, enamel);
}

void drawLevelSlider(QPainter& painter, const QRectF& rect, double position, double origin)
{
    const bool real = Skin::current().real();
    const QRectF track(rect.left(), rect.center().y() - 2, rect.width(), 4);
    const double at = track.left() + (track.width() - 3) * position, from = track.left() + track.width() * origin;
    if (!drawSlot(painter, track.adjusted(0, -2, 0, 2), 2))
        painter.fillRect(track, color("bg.inset"));
    painter.fillRect(QRectF(QPointF(std::min(at, from), track.top()), QPointF(std::max(at, from), track.bottom())), color("active.default"));
    QRectF cap(at, rect.top() + 3, 3, rect.height() - 6);
    if (!real)
        return painter.fillRect(cap, color("text.primary"));
    cap.adjust(-3, -1, 3, 1);
    drawContactShadow(painter, cap, 2, 1);
    QLinearGradient metal(cap.topLeft(), cap.topRight());
    metal.setColorAt(0, color("fader.capTop"));
    metal.setColorAt(0.5, color("fader.capBottom"));
    metal.setColorAt(1, color("fader.capBottom").darker(220));
    painter.fillRect(cap, metal);
    painter.fillRect(QRectF(cap.left(), cap.top(), cap.width(), 1), QColor(255, 255, 255, 150));
    painter.fillRect(QRectF(cap.left(), cap.bottom() - 1, cap.width(), 1), QColor(0, 0, 0, 150));
    painter.fillRect(QRectF(cap.center().x() - 0.5, cap.top() + 1, 1, cap.height() - 2), color("bg.base"));
}

QColor drawTrackName(QPainter& painter, const QRectF& rect, const QColor& colour, bool dim)
{
    const QColor face = dim ? grey(clipHeader(colour)).darker(220) : plastic(clipHeader(colour));
    if (!drawScribbleCap(painter, rect, face).isValid())
        return color(dim ? "text.muted" : "text.primary");
    return wantsDarkInk(face) ? QColor(0x12, 0x10, 0x0e) : QColor(0xf6, 0xf2, 0xea);
}

void drawTwoLineName(QPainter& painter, const QRectF& rect, const QString& name, const QString& detail, bool dim, bool dimDetail, const QColor& scribble)
{
    painter.save();
    setFont(painter, "font.size.md", QFont::DemiBold);
    const qreal first = painter.fontMetrics().height();
    // Without a detail line the name sits centred, so short lanes keep it inside their row.
    const QRectF line = detail.isEmpty() ? rect : QRectF(rect.left(), rect.center().y() - first, rect.width(), first);
    const qreal strip = std::min(first + 2, rect.height());
    const QRect plate = QRectF(line.left() - 3, line.center().y() - strip / 2, line.width() + 3, strip).toRect();
    painter.setPen(scribble.isValid() ? drawTrackName(painter, plate, scribble, dim) : drawNameStrip(painter, plate, dim));
    painter.drawText(line, Qt::AlignLeft | (detail.isEmpty() ? Qt::AlignVCenter : Qt::AlignBottom),
                     painter.fontMetrics().elidedText(name, Qt::ElideMiddle, int(rect.width())));
    setFont(painter, "font.size.sm");
    painter.setPen(color(dimDetail && !Skin::current().real() ? "text.disabled" : !dimDetail && Skin::current().real() ? "text.secondary" : "text.muted"));
    painter.drawText(QRectF(rect.left(), rect.center().y() + 1, rect.width(), first), Qt::AlignLeft | Qt::AlignTop,
                     painter.fontMetrics().elidedText(detail, Qt::ElideRight, int(rect.width())));
    painter.restore();
}

void drawKindIcon(QPainter& painter, const QRectF& rect, ClipKind kind, const QColor& colour)
{
    icon(painter, QString::fromLatin1(kind == ClipKind::Pattern ? "pattern-mode" : kind == ClipKind::Audio ? "audio-track" : "automation"), rect, colour);
}

// A small screen let into the console shows just what Flat does.
static Skin::Scope inRecess(QPainter& painter, const QRectF& rect)
{
    drawWell(painter, rect.adjusted(-1, -1, 1, 1));
    return Skin::Scope(false);
}

void drawInsertSlot(QPainter& painter, const QRectF& rect, const QString& name, bool active, bool assistant)
{
    const Skin::Scope screen = inRecess(painter, rect);
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    if (name.isEmpty() && Skin::current().real()) {
        hardware::slat(painter, rect, {});
        painter.restore();
        return;
    }
    if (name.isEmpty()) {
        painter.setPen(QPen(color("border.default"), 1, Qt::DashLine));
        painter.setBrush(Qt::NoBrush);
        painter.drawRoundedRect(rect.adjusted(0.5, 0.5, -0.5, -0.5), metric("radius.sm"), metric("radius.sm"));
        painter.restore();
        return;
    }
    Skin::current().real() ? hardware::slat(painter, rect, {}, active ? 1 : 0.4, color(active ? "active.default" : "mute.default")) : well(painter, rect, color("surface.default"), "radius.sm");
    const qreal dot = metric("space.2");
    hardware::lamp(painter, QRectF(rect.left() + metric("space.3") - dot / 2, rect.center().y() - dot / 2, dot, dot), color(active ? "active.default" : "text.disabled"), active);
    setFont(painter, "font.size.xs");
    painter.setPen(color(active ? "text.primary" : "text.muted"));
    if (assistant)
        icon(painter, QStringLiteral("assistant"), QRectF(rect.right() - 11, rect.center().y() - 4, 8, 8), color("text.primary"));
    const QRectF label = rect.adjusted(metric("space.3") * 2, 0, assistant ? -12 : -2, 0);
    painter.drawText(label, Qt::AlignVCenter | Qt::AlignLeft, painter.fontMetrics().elidedText(name, Qt::ElideMiddle, int(label.width())));
    painter.restore();
}

void drawReadoutPair(QPainter& painter, const QRectF& rect, const QString& level, const QString& peak, bool clipped, bool assistant)
{
    const Skin::Scope screen = inRecess(painter, rect);
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    const qreal gap = metric("space.1");
    const QRectF left(rect.left(), rect.top(), (rect.width() - gap) / 2, rect.height());
    const QRectF right = left.translated(left.width() + gap, 0);
    setFont(painter, "font.size.xs", QFont::Normal, true);
    for (const auto& [box, text, hot] : {std::tuple{left, peak, clipped}, std::tuple{right, level, false}}) {
        // Real has one window for both.
        if (!Skin::current().real())
            well(painter, box, color("bg.inset"), "radius.sm");
        else if (box == left)
            drawReadout(painter, rect, {});
        painter.setPen(hot ? color("meter.red") : box == left ? color("meter.green") : displayInk(color("text.primary")));
        const bool made = assistant && box == right;
        if (made)
            icon(painter, QStringLiteral("assistant"), QRectF(box.left() + 1, box.center().y() - 4, 8, 8), color("text.primary"));
        painter.drawText(box.adjusted(made ? 8 : 0, 0, 0, 0), Qt::AlignCenter, text);
    }
    drawGlass(painter, rect, Rim::Narrow);
    painter.restore();
}

void drawOutputLine(QPainter& painter, const QRectF& rect, const QString& destination, bool dim)
{
    const Skin::Scope screen = inRecess(painter, rect);
    painter.save();
    const bool slot = drawSlot(painter, rect);
    const qreal side = rect.height();
    icon(painter, QStringLiteral("route"), QRectF(rect.left(), rect.top(), side, side), color("text.muted"));
    setFont(painter, "font.size.xs");
    painter.setPen(color(slot ? dim ? "text.muted" : "text.secondary" : dim ? "text.disabled" : "text.muted"));
    const QRectF label = rect.adjusted(side + 2, 0, 0, 0);
    painter.drawText(label, Qt::AlignVCenter | Qt::AlignLeft, painter.fontMetrics().elidedText(destination, Qt::ElideRight, int(label.width())));
    painter.restore();
}

void drawNameButton(QPainter& painter, const QRectF& rect, const QString& name, const QColor& colour, bool off)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    well(painter, rect, color("surface.default"), "radius.sm");
    painter.fillRect(QRectF(rect.left(), rect.top(), metric("space.1") + 1, rect.height()), off ? colour.darker(180) : colour);
    setFont(painter, "font.size.md", QFont::Medium);
    painter.setPen(color(off ? "text.muted" : "text.primary"));
    const QRectF label = rect.adjusted(metric("space.4"), 0, -metric("space.2"), 0);
    painter.drawText(label, Qt::AlignVCenter | Qt::AlignLeft, painter.fontMetrics().elidedText(name, Qt::ElideRight, int(label.width())));
    painter.restore();
}

QString wrappedName(const QFontMetrics& metrics, const QString& name, int width)
{
    qsizetype end = -1;
    for (qsizetype space = name.indexOf(u' '); space >= 0 && metrics.horizontalAdvance(name.first(space)) <= width; space = name.indexOf(u' ', space + 1))
        end = space;
    return (end > 0 ? name.first(end) + u'\n' : QString()) + metrics.elidedText(name.sliced(end > 0 ? end + 1 : 0), Qt::ElideMiddle, width);
}

bool wrapsOnPlate(const QString& name, qreal width, bool icon)
{
    return name.contains(u' ') && QFontMetrics(plateFont()).horizontalAdvance(name) > int(width) - plateIconWidth(icon) - 4;
}

int namePlateHeight(bool wrapped)
{
    return wrapped ? 2 * QFontMetrics(plateFont()).height() + metric("space.1") : metric("control.height.md");
}

void drawNamePlate(QPainter& painter, const QRectF& rect, const QString& name, const QColor& colour, bool selected, const QString& icon)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    const bool coloured = colour.hslSaturationF() >= 0.2;
    QColor ink = drawScribbleCap(painter, rect, coloured ? colour : QColor(0xd8, 0xcb, 0xb2), selected);
    if (!ink.isValid()) {
        ink = color("text.primary");
        well(painter, rect, coloured ? atLightness(colour, selected ? 0.5 : 0.42, 0.36) : color(selected ? "surface.pressed" : "surface.hover"), "radius.sm");
    }
    QRectF label = rect;
    if (!icon.isEmpty()) {
        const qreal size = metric("icon.size.sm");
        ::icon(painter, icon, QRectF(rect.left() + metric("space.1"), rect.center().y() - size / 2, size, size), ink);
        label.setLeft(rect.left() + plateIconWidth(true));
    }
    painter.setFont(plateFont());
    painter.setPen(ink);
    const QFontMetrics metrics = painter.fontMetrics();
    const int width = int(label.width()) - 4;
    const bool wraps = rect.height() >= namePlateHeight(true) && wrapsOnPlate(name, rect.width(), !icon.isEmpty());
    painter.drawText(label, Qt::AlignCenter, wraps ? wrappedName(metrics, name, width) : metrics.elidedText(name, Qt::ElideRight, width));
    painter.restore();
}

QList<QRectF> drawSegmented(QPainter& painter, const QRectF& rect, const QStringList& labels, int current)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    const Skin& skin = Skin::current();
    if (!skin.drawFrame(painter, rect, QStringLiteral("slot")))
        well(painter, rect, color("bg.inset"));
    QList<QRectF> segments;
    const qreal inset = metric("space.1");
    const qreal width = (rect.width() - 2 * inset) / std::max<qsizetype>(1, labels.size());
    setFont(painter, "font.size.sm", QFont::Medium);
    for (qsizetype i = 0; i < labels.size(); ++i) {
        const QRectF segment(rect.left() + inset + qreal(i) * width, rect.top() + inset, width, rect.height() - 2 * inset);
        if (i == current && !skin.drawKey(painter, segment, false, color("active.muted")))
            well(painter, segment, color("surface.hover"), "radius.sm");
        painter.setPen(color(i == current ? "text.primary" : "text.muted"));
        painter.drawText(segment, Qt::AlignCenter, labels[i]);
        segments << segment;
    }
    painter.restore();
    return segments;
}

QList<QRectF> drawUnderlinedTabs(QPainter& painter, const QRectF& rect, const QStringList& labels, int current)
{
    painter.save();
    setFont(painter, "font.size.md", QFont::DemiBold);
    QList<QRectF> tabs;
    qreal x = rect.left();
    for (qsizetype i = 0; i < labels.size(); ++i) {
        const QRectF tab(x, rect.top(), painter.fontMetrics().horizontalAdvance(labels[i]), rect.height());
        painter.setPen(color(i == current ? "text.primary" : "text.muted"));
        painter.drawText(tab, Qt::AlignCenter, labels[i]);
        if (i == current)
            painter.fillRect(QRectF(tab.left(), tab.bottom() - metric("space.1"), tab.width(), metric("space.1")), color("accent.default"));
        tabs << tab;
        x = tab.right() + metric("space.6");
    }
    painter.restore();
    return tabs;
}

void drawListRow(QPainter& painter, const QRectF& rect, const QString& iconName, const QString& text, int count, bool starred,
                 bool selected, bool hovered)
{
    painter.save();
    if (selected || hovered)
        painter.fillRect(rect, color(selected ? "selection.row" : "surface.hover"));
    if (selected)
        painter.fillRect(QRectF(rect.left(), rect.top(), metric("space.1"), rect.height()), color("accent.default"));
    const qreal pad = metric("space.3");
    qreal left = rect.left() + pad;
    if (!iconName.isEmpty()) {
        icon(painter, iconName, QRectF(left, rect.top(), metric("icon.size.sm"), rect.height()), color(selected ? "icon.hover" : "icon.default"));
        left += metric("icon.size.sm") + pad;
    }
    qreal right = rect.right() - pad;
    setFont(painter, "font.size.sm");
    if (starred) {
        icon(painter, QStringLiteral("favorite"), QRectF(right - metric("icon.size.sm"), rect.top(), metric("icon.size.sm"), rect.height()),
             color("active.default"));
        right -= metric("icon.size.sm") + pad;
    } else if (count >= 0) {
        const QString number = QString::number(count);
        painter.setPen(color("text.muted"));
        painter.drawText(QRectF(left, rect.top(), right - left, rect.height()), Qt::AlignVCenter | Qt::AlignRight, number);
        right -= painter.fontMetrics().horizontalAdvance(number) + pad;
    }
    setFont(painter, "font.size.md");
    painter.setPen(color(selected ? "text.primary" : "text.secondary"));
    painter.drawText(QRectF(left, rect.top(), right - left, rect.height()), Qt::AlignVCenter | Qt::AlignLeft,
                     painter.fontMetrics().elidedText(text, Qt::ElideRight, int(right - left)));
    painter.restore();
}

QFont captionFont(QFont font)
{
    font.setPixelSize(metric("font.size.xs"));
    font.setWeight(QFont::DemiBold);
    font.setCapitalization(QFont::AllUppercase);
    font.setLetterSpacing(QFont::PercentageSpacing, 107);
    return font;
}

namespace {

QFont timeFont()
{
    QFont font = QGuiApplication::font();
    font.setFamilies(theme().families(QStringLiteral("font.family.value")));
    font.setPixelSize(metric("font.size.xl"));
    font.setWeight(QFont::Medium);
    return font;
}

int timeDigits(qsizetype cell, qsizetype cells)
{
    return cell == 0 || cell == cells - 1 ? 4 : 2;
}

// Each cell is as wide as its widest number or its caption.
QList<qreal> timeCells(const QStringList& labels)
{
    const QFontMetricsF digits(timeFont()), caption(captionFont(timeFont()));
    QList<qreal> cells;
    for (qsizetype i = 0; i < labels.size(); ++i)
        cells.append(std::max(digits.horizontalAdvance(QString(timeDigits(i, labels.size()), u'0')), caption.horizontalAdvance(labels[i])));
    return cells;
}

QStringList timeLabels(const QStringList& captions)
{
    return captions.isEmpty() ? QStringList{QObject::tr("Bar"), QObject::tr("Beat"), QObject::tr("Tick")} : captions;
}

} // namespace

int displayLift()
{
    return Skin::current().real() ? 2 : 0;
}

QRect sharedDisplay(const QWidget& one)
{
    QRect window = one.geometry();
    if (Skin::current().real() && qobject_cast<const QToolBar*>(one.parentWidget())) {
        const int apart = theme().metric(QStringLiteral("space.5"));
        const QList<QWidget*> all = one.parentWidget()->findChildren<QWidget*>(Qt::FindDirectChildrenOnly);
        const auto joins = [&](const QWidget* other) {
            return other->isVisible() && other->property("display").toBool() && !window.contains(other->geometry()) && window.adjusted(-apart, 0, apart, 0).intersects(other->geometry());
        };
        for (auto next = std::ranges::find_if(all, joins); next != all.end(); next = std::ranges::find_if(all, joins))
            window |= (*next)->geometry();
    }
    return window.translated(-one.pos());
}

void drawCaption(QPainter& painter, const QRectF& rect, const QString& text, Qt::Alignment align, bool display)
{
    painter.save();
    painter.setFont(captionFont(painter.font()));
    painter.setPen(color(display && Skin::current().real() ? "active.default" : "text.muted"));
    painter.drawText(rect, align | Qt::AlignVCenter, text);
    painter.restore();
}

qreal timeDisplayWidth(const QStringList& captions)
{
    const QList<qreal> cells = timeCells(timeLabels(captions));
    return std::accumulate(cells.begin(), cells.end(), 0.0) + qreal(cells.size() - 1) * QFontMetricsF(timeFont()).horizontalAdvance(QStringLiteral(" : ")) + 2 * metric("space.4");
}

void drawTimeDisplay(QPainter& painter, const QRectF& rect, const QList<int>& parts, const QStringList& captions, const QRectF& window)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    screen(painter, window.isValid() ? window : rect);
    const qreal caption = metric("font.size.xs") + metric("space.2");
    const QRectF digits = rect.adjusted(metric("space.4"), metric("space.1") + displayLift(), -metric("space.4"), -caption - displayLift());
    const QStringList labels = timeLabels(captions);
    const QList<qreal> cells = timeCells(labels);
    const qsizetype last = cells.size() - 1;
    painter.setFont(timeFont());
    const qreal colon = painter.fontMetrics().horizontalAdvance(QStringLiteral(" : "));
    const qreal spare = std::max(0.0, digits.width() - qreal(last) * colon - std::accumulate(cells.begin(), cells.end(), 0.0)) / qreal(cells.size());
    qreal x = digits.left();
    for (qsizetype i = 0; i <= last; ++i) {
        const QRectF cell(x, digits.top(), cells[i] + spare, digits.height());
        setFont(painter, "font.size.xl", QFont::Medium, true);
        screenText(painter, cell, QStringLiteral("%1").arg(parts[i], i == last ? 3 : timeDigits(i, cells.size()), 10, QLatin1Char('0')),
                   color(parts[0] < 0 ? "accent.default" : "text.primary"));
        if (i < last)
            screenText(painter, QRectF(cell.right(), cell.top(), colon, cell.height()), QStringLiteral(":"), color("text.muted"));
        drawCaption(painter, QRectF(cell.left(), digits.bottom(), cell.width(), caption), labels[i], Qt::AlignHCenter, true);
        x = cell.right() + colon;
    }
    painter.restore();
}

void drawValueBox(QPainter& painter, const QRectF& rect, const QString& value, const QString& caption, const QRectF& window)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    screen(painter, window.isValid() ? window : rect);
    const qreal captionHeight = caption.isEmpty() ? 0 : metric("font.size.xs") + metric("space.2") + displayLift();
    setFont(painter, "font.size.lg", QFont::Medium, true);
    screenText(painter, rect.adjusted(0, caption.isEmpty() ? 0 : 2 * displayLift(), 0, -captionHeight), value, color("text.primary"));
    drawCaption(painter, QRectF(rect.left(), rect.bottom() - captionHeight, rect.width(), captionHeight - displayLift()), caption, Qt::AlignHCenter, true);
    painter.restore();
}

void drawTag(QPainter& painter, const QRectF& rect, const QString& text, bool accent)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    const QColor lamp = color("active.default");
    const bool key = drawKeyCap(painter, rect, lamp, accent);
    if (!key)
        well(painter, rect, color(accent ? "active.muted" : "surface.default"), "radius.sm");
    QFont font = painter.font();
    font.setPixelSize(metric("font.size.xs"));
    font.setWeight(QFont::Bold);
    font.setCapitalization(QFont::AllUppercase);
    font.setLetterSpacing(QFont::PercentageSpacing, 107);
    painter.setFont(font);
    painter.setPen(key ? keyCapInk(lamp, accent) : color(accent ? "active.default" : "text.muted"));
    painter.drawText(rect, Qt::AlignCenter, text);
    painter.restore();
}

// As many whole clauses of `text` as fit, or else whole words.
static QString fitted(const QString& text, const QFontMetrics& metrics, qreal width)
{
    QString kept = text, end;
    while (metrics.horizontalAdvance(kept + end) > width) {
        const qsizetype clause = std::max({kept.lastIndexOf(QStringLiteral(", ")), kept.lastIndexOf(QStringLiteral("; ")), kept.lastIndexOf(QStringLiteral(". "))});
        if (clause < 0)
            end = QStringLiteral("…");
        const qsizetype cut = clause < 0 ? kept.lastIndexOf(u' ') : clause;
        if (cut <= 0)
            return metrics.elidedText(kept, Qt::ElideRight, int(width));
        kept.truncate(cut);
    }
    return kept + end;
}

void drawHintLine(QPainter& painter, const QRectF& rect, const QString& iconName, const QString& title, const QString& shortcut, const QString& text)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    if (!drawDisplay(painter, rect))
        well(painter, rect, color("bg.inset"));
    const qreal pad = metric("space.4");
    qreal x = rect.left() + pad;
    if (!iconName.isEmpty()) {
        icon(painter, iconName, QRectF(x, rect.top(), metric("icon.size.sm"), rect.height()), color("icon.default"));
        x += metric("icon.size.sm") + metric("space.3");
    }
    setFont(painter, "font.size.md", QFont::DemiBold);
    painter.setPen(displayInk(color("text.primary")));
    const QString name = fitted(title, painter.fontMetrics(), rect.right() - pad - x);
    painter.drawText(QRectF(x, rect.top(), rect.right() - x, rect.height()), Qt::AlignVCenter | Qt::AlignLeft, name);
    x += painter.fontMetrics().horizontalAdvance(name) + metric("space.3");
    if (!shortcut.isEmpty()) {
        setFont(painter, "font.size.xs", QFont::Normal, true);
        const qreal width = painter.fontMetrics().horizontalAdvance(shortcut) + 2 * metric("space.2");
        const QRectF key(x, rect.center().y() - metric("font.size.xs"), width, 2 * metric("font.size.xs"));
        well(painter, key, color("surface.default"), "radius.sm");
        painter.setPen(color("text.secondary"));
        painter.drawText(key, Qt::AlignCenter, shortcut);
        x = key.right() + metric("space.3");
    }
    setFont(painter, "font.size.md");
    painter.setPen(color("text.secondary"));
    const QRectF rest(x, rect.top(), rect.right() - pad - x, rect.height());
    painter.drawText(rest, Qt::AlignVCenter | Qt::AlignLeft, fitted(text, painter.fontMetrics(), rest.width()));
    painter.restore();
}

QRectF drawValueTip(QPainter& painter, QPointF anchor, const QString& text)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    setFont(painter, "font.size.sm", QFont::Medium, true);
    const qreal pad = metric("space.2");
    const QSizeF size = painter.fontMetrics().size(0, text).toSizeF() + QSizeF(2 * pad, pad);
    const QRectF box(anchor.x() - size.width() / 2, anchor.y() - size.height(), size.width(), size.height());
    well(painter, box, color("text.primary"), "radius.sm");
    painter.setPen(color("bg.base"));
    painter.drawText(box, Qt::AlignCenter, text);
    painter.restore();
    return box;
}

void drawStepHover(QPainter& painter, const QRect& rect)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(QPen(color("text.primary"), 1.5));
    painter.setBrush(Qt::NoBrush);
    painter.drawRoundedRect(QRectF(rect).adjusted(0.75, 0.75, -0.75, -0.75), metric("radius.sm"), metric("radius.sm"));
    painter.restore();
}

void drawStripNumber(QPainter& painter, const QRectF& rect, const QString& number, const QString& detail)
{
    painter.save();
    setFont(painter, "font.size.sm");
    // Steel is lighter than the flat strip, so what is printed on it is too.
    painter.setPen(color(Skin::current().real() ? "text.primary" : "text.muted"));
    painter.drawText(rect, Qt::AlignVCenter | Qt::AlignLeft, number);
    painter.drawText(rect, Qt::AlignVCenter | Qt::AlignRight, detail);
    painter.restore();
}

void drawIconButton(QPainter& painter, const QRectF& rect, const QString& iconName, ButtonLook look)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    const bool lit = look == ButtonLook::Active, down = lit || look == ButtonLook::Latched;
    if (const QColor lamp = color("active.default"); drawKeyCap(painter, rect, lamp, lit, down)) {
        if (look == ButtonLook::Disabled)
            painter.setOpacity(painter.opacity() * 0.45);
        icon(painter, iconName, rect.translated(0, keyCapTravel(down) - 0.5),
             lit || look == ButtonLook::Hover ? keyCapInk(lamp, lit) : color(down ? "active.default" : "icon.default"));
        painter.restore();
        return;
    }
    if (look == ButtonLook::Active || look == ButtonLook::Hover || look == ButtonLook::Latched)
        well(painter, rect, color(look == ButtonLook::Active ? "active.default" : look == ButtonLook::Latched ? "surface.default" : "surface.hover"));
    if (look == ButtonLook::Latched)
        painter.fillRect(QRectF(rect.left() + metric("space.1"), rect.bottom() - metric("space.1"), rect.width() - 2 * metric("space.1"), metric("space.1")),
                         color("active.default"));
    icon(painter, iconName, rect, color(look == ButtonLook::Active ? "text.onActive" : look == ButtonLook::Disabled ? "icon.disabled"
                                        : look == ButtonLook::Normal ? "icon.default" : "icon.hover"));
    painter.restore();
}

void drawTransportButton(QPainter& painter, const QRectF& rect, const QString& iconName, bool on)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    const bool recording = on && iconName == u"record";
    if (const QColor light = iconName == u"record" ? QColor(0xd2, 0x45, 0x38) : iconName == u"play" ? QColor(0x58, 0xbe, 0x5c) : iconName == u"stop" ? QColor(0xdc, 0xd6, 0xca) : color("active.default");
        drawKeyCap(painter, rect, light, on, on)) {
        // A lens: dark glass of its colour until its light is on.
        const bool lens = iconName == u"record" || iconName == u"play";
        const QColor ink = on ? (recording ? light.lighter(175) : keyCapInk(light, true)) : lens ? light.darker(230) : iconName == u"stop" ? light : color("icon.default");
        icon(painter, iconName, rect.translated(0, keyCapTravel(on) - 0.5), ink, "icon.size.md");
        painter.restore();
        return;
    }
    well(painter, rect, color(recording ? "record.default" : "surface.default"), "radius.lg");
    icon(painter, iconName, rect, color(recording ? "text.primary" : on ? "active.default" : "icon.hover"));
    painter.restore();
}

void drawSwitch(QPainter& painter, const QRectF& rect, bool on, const QString& offLabel, const QString& onLabel)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    const qreal height = std::min<qreal>(rect.height(), metric("size.switchHeight"));
    const QRectF track(rect.center().x() - height, rect.center().y() - height / 2, 2 * height, height);
    drawCaption(painter, QRectF(rect.left(), rect.top(), track.left() - rect.left() - metric("space.3"), rect.height()), offLabel, Qt::AlignRight);
    drawCaption(painter, QRectF(track.right() + metric("space.3"), rect.top(), rect.right() - track.right(), rect.height()), onLabel, Qt::AlignLeft);
    if (sheetmetal::toggle(painter, track, on)) {
        painter.restore();
        return;
    }
    painter.setPen(Qt::NoPen);
    painter.setBrush(color(on ? "active.muted" : "surface.default"));
    painter.drawRoundedRect(track, height / 2, height / 2);
    const qreal knob = height - 2 * metric("space.1");
    painter.setBrush(color(on ? "active.default" : "text.secondary"));
    painter.drawEllipse(QRectF(on ? track.right() - height + metric("space.1") : track.left() + metric("space.1"), track.top() + metric("space.1"), knob, knob));
    painter.restore();
}

void drawMenuItem(QPainter& painter, const QRectF& rect, const QIcon& itemIcon, const QString& text, const QString& shortcut,
                  bool hovered, bool checked, bool enabled, bool submenu)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    const qreal pad = metric("space.4");
    if (hovered && enabled)
        Skin::current().drawKey(painter, rect.adjusted(metric("space.1"), 0, -metric("space.1"), 0), true, color("active.default"))
            || (well(painter, rect.adjusted(metric("space.1"), 0, -metric("space.1"), 0), color("active.default"), "radius.sm"), true);
    const QColor ink = color(!enabled ? "text.disabled" : hovered ? "text.onActive" : "text.primary");
    const qreal side = metric("icon.size.sm");
    if (!itemIcon.isNull()) {
        const QPixmap pixmap = itemIcon.pixmap(QSize(int(side), int(side)), painter.device()->devicePixelRatioF());
        painter.drawPixmap(QPointF(rect.left() + pad, rect.center().y() - side / 2), itemIcon.isMask() ? tintedPixmap(pixmap, ink) : pixmap);
    }
    setFont(painter, "font.size.md");
    painter.setPen(ink);
    const qreal left = rect.left() + pad + side + metric("space.3");
    painter.drawText(QRectF(left, rect.top(), rect.right() - left - pad, rect.height()), Qt::AlignVCenter | Qt::AlignLeft, text);
    qreal right = rect.right() - pad;
    if (submenu) {
        icon(painter, QStringLiteral("next"), QRectF(right - side, rect.top(), side, rect.height()), ink);
        right -= side + metric("space.2");
    }
    if (!shortcut.isEmpty()) {
        setFont(painter, "font.size.sm", QFont::Normal, true);
        painter.setPen(hovered && enabled ? ink : color("text.muted"));
        painter.drawText(QRectF(left, rect.top(), right - left, rect.height()), Qt::AlignVCenter | Qt::AlignRight, shortcut);
        right -= painter.fontMetrics().horizontalAdvance(shortcut) + metric("space.4");
    }
    if (checked) {
        setFont(painter, "font.size.md", QFont::DemiBold);
        painter.setPen(hovered ? ink : color("active.default"));
        const QRectF mark = itemIcon.isNull() ? QRectF(rect.left() + pad, rect.top(), side, rect.height())
                                              : QRectF(left, rect.top(), right - left, rect.height());
        painter.drawText(mark, Qt::AlignVCenter | (itemIcon.isNull() ? Qt::AlignHCenter : Qt::AlignRight), QStringLiteral("✓"));
    }
    painter.restore();
}
