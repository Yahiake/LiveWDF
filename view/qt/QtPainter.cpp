#include "QtPainter.h"

#include <QFont>
#include <QFontDatabase>
#include <QFontMetricsF>
#include <QPainter>
#include <QPainterPath>
#include <QPixmapCache>

#include <cmath>
#include <span>

namespace livewdf::view {
namespace {

QPointF at(Point p) { return {p.x, p.y}; }
QRectF at(const Rect& r) { return {r.x, r.y, r.w, r.h}; }
QColor at(Colour c) { return QColor::fromRgbF(float(c.r), float(c.g), float(c.b), float(c.a)); }

QBrush at(const Paint& paint) {
    if (paint.type == Paint::Type::Solid)
        return at(paint.colour);
    QGradient gradient = paint.type == Paint::Type::Linear ? QGradient(QLinearGradient(at(paint.from), at(paint.to))) : QGradient(QRadialGradient(at(paint.from), paint.radius));
    for (const auto& [position, colour] : paint.stops)
        gradient.setColorAt(position, at(colour));
    return gradient;
}

QPainterPath at(const Path& path) {
    QPainterPath out;
    out.setFillRule(Qt::WindingFill);
    for (const auto& [verb, to, by, then] : path.steps)
        switch (verb) {
        case Path::Verb::Move: out.moveTo(at(to)); break;
        case Path::Verb::Line: out.lineTo(at(to)); break;
        case Path::Verb::Quad: out.quadTo(at(by), at(to)); break;
        case Path::Verb::Cubic: out.cubicTo(at(by), at(then), at(to)); break;
        case Path::Verb::Close: out.closeSubpath(); break;
        }
    return out;
}

QString letteringFamily, numberFamily;

QFont fontOf(const Font& font, double pixels) {
    static const bool embedded = QFontDatabase::addApplicationFont(":/livewdf/view/Inter-Bold.ttf") >= 0
                                 && QFontDatabase::addApplicationFont(":/livewdf/view/Inter-Regular.ttf") >= 0;
    const QString& family = font.role == FontRole::Number ? numberFamily : letteringFamily;
    QFont set(!family.isEmpty() ? family : embedded ? QStringLiteral("Inter") : QString());
    set.setPixelSize(std::max(1, qRound(pixels)));
    set.setBold(font.role == FontRole::Name || font.role == FontRole::Brand);
    if (pixels < 12)
        set.setHintingPreference(QFont::PreferFullHinting);
    return set;
}

}  // namespace

void setFamilies(const QString& lettering, const QString& numbers) { letteringFamily = lettering, numberFamily = numbers; }

Size measureText(const std::string& text, const Font& font) {
    const QSizeF size = QFontMetricsF(fontOf(font, font.height)).size(0, QString::fromStdString(text));
    return {size.width(), size.height()};
}

QtPainter::QtPainter(QPainter& painter) : g_(painter) { g_.setRenderHints(QPainter::Antialiasing | QPainter::SmoothPixmapTransform); }

void QtPainter::save() { g_.save(); }
void QtPainter::restore() { g_.restore(); }
void QtPainter::transform(const Affine& by) { g_.setTransform(QTransform(by.xx, by.yx, by.xy, by.yy, by.dx, by.dy), true); }
void QtPainter::opacity(double a) { g_.setOpacity(a); }
void QtPainter::fill(const Path& path, const Paint& paint) { g_.fillPath(at(path), at(paint)); }

/// Kept at the size it shows at: a picture many times larger would shimmer, and be read from its file for every paint.
void QtPainter::image(const ImageId& id, const Rect& into, Colour tint) {
    const QTransform to = g_.transform();
    const double ratio = g_.device()->devicePixelRatioF();
    const QSize pixels = QSizeF(into.w * std::hypot(to.m11(), to.m12()) * ratio, into.h * std::hypot(to.m21(), to.m22()) * ratio).toSize().expandedTo({1, 1});
    const QString name = QString("%1 %2 %3 %4").arg(QString::fromStdString(id)).arg(pixels.width()).arg(pixels.height()).arg(at(tint).name());
    QPixmap scaled;
    if (!QPixmapCache::find(name, &scaled)) {
        QImage picture = QImage(QString::fromStdString(id)).scaled(pixels, Qt::IgnoreAspectRatio, Qt::SmoothTransformation).convertToFormat(QImage::Format_ARGB32);
        for (int y = 0; tint != white() && y < picture.height(); ++y)
            for (QRgb& pixel : std::span(reinterpret_cast<QRgb*>(picture.scanLine(y)), std::size_t(picture.width())))
                pixel = qRgba(int(qRed(pixel) * tint.r), int(qGreen(pixel) * tint.g), int(qBlue(pixel) * tint.b), qAlpha(pixel));
        scaled = QPixmap::fromImage(picture);
        QPixmapCache::insert(name, scaled);
    }
    g_.drawPixmap(at(into), scaled, scaled.rect());
}

void QtPainter::clip(const Path& path, FillRule rule) {
    QPainterPath area = at(path);
    area.setFillRule(rule == FillRule::EvenOdd ? Qt::OddEvenFill : Qt::WindingFill);
    g_.setClipPath(area, Qt::IntersectClip);
}

void QtPainter::stroke(const Path& path, const Paint& paint, double width, Cap cap) {
    g_.strokePath(at(path), QPen(at(paint), width, Qt::SolidLine, cap == Cap::Round ? Qt::RoundCap : Qt::FlatCap, Qt::MiterJoin));
}

void QtPainter::text(const std::string& text, const Font& font, Point centre, double narrowed, Colour colour) {
    const QString string = QString::fromStdString(text);
    const QTransform to = g_.transform();
    const double pixels = font.height * to.m11();
    g_.save();
    g_.setPen(at(colour));
    if (pixels < 12) {
        QFont set = fontOf(font, pixels);
        set.setStretch(qRound(100 * narrowed));
        const QFontMetricsF metrics(set);
        const QPointF spot = to.map(at(centre));
        g_.resetTransform();
        g_.setFont(set);
        g_.drawText(QPoint(qRound(spot.x() - metrics.horizontalAdvance(string) / 2), qRound(spot.y() + (metrics.ascent() - metrics.descent()) / 2)), string);
    } else {
        // Drawn large and scaled down: a QFont has whole pixel sizes only.
        constexpr double drawn = 100;
        g_.translate(at(centre));
        g_.scale(narrowed * font.height / drawn, font.height / drawn);
        g_.setFont(fontOf(font, drawn));
        g_.drawText(QRectF(-5000, -500, 10000, 1000), Qt::AlignCenter, string);
    }
    g_.restore();
}

void QtPainter::cached(const std::string& key, const Rect& area, const std::function<void(Painter&)>& draw) {
    const QTransform to = g_.transform();
    const QRect pixels = to.mapRect(at(area)).toAlignedRect();
    const double ratio = g_.device()->devicePixelRatioF();
    const QString name = QString::fromStdString(key) + QString::number(ratio);
    QPixmap still;
    if (!QPixmapCache::find(name, &still)) {
        still = QPixmap((QSizeF(pixels.size()) * ratio).toSize());
        still.setDevicePixelRatio(ratio);
        still.fill(Qt::transparent);
        QPainter g(&still);
        g.setTransform(to * QTransform::fromTranslate(-pixels.x(), -pixels.y()));
        QtPainter into(g);
        draw(into);
        g.end();
        QPixmapCache::insert(name, still);
    }
    g_.save();
    g_.resetTransform();
    g_.drawPixmap(pixels.topLeft(), still);
    g_.restore();
}

}  // namespace livewdf::view
