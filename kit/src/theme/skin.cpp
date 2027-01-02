#include "skin.h"

#include "solids.h"
#include "theme.h"

#include <QDir>
#include <QFileInfo>
#include <QGuiApplication>
#include <QImage>
#include <QJsonArray>
#include <QPainter>
#include <QSettings>
#include <QStandardPaths>
#include <QWidget>

#include <algorithm>
#include <cmath>

namespace {

qreal screenRatio()
{
    return qGuiApp->devicePixelRatio();
}

QPixmap atRatio(const QImage& image)
{
    QPixmap pixmap = QPixmap::fromImage(image);
    pixmap.setDevicePixelRatio(screenRatio());
    return pixmap;
}

// The picture followed by its mirror image, which repeats without a seam.
QImage mirrored(const QImage& image, bool across, bool down)
{
    QImage out(image.width() * (across ? 2 : 1), image.height() * (down ? 2 : 1), QImage::Format_ARGB32_Premultiplied);
    out.fill(Qt::transparent);
    QPainter painter(&out);
    for (int x = 0; x <= int(across); ++x)
        for (int y = 0; y <= int(down); ++y)
            painter.drawImage(x * image.width(), y * image.height(), image.transformed(QTransform::fromScale(x ? -1 : 1, y ? -1 : 1)));
    return out;
}

int kilobytes(const QPixmap& pixmap)
{
    return 1 + pixmap.width() * pixmap.height() / 256;
}

std::pair<QString, qint64> sizedKey(const QString& name, const QSize& pixels)
{
    return {name, qint64(pixels.width()) << 32 | pixels.height()};
}

} // namespace

NineSlice::NineSlice(const QImage& art, const QMargins& slice, qreal edge, bool tiled, bool open)
    : tiled_(tiled)
    , open_(open)
{
    const int widest = std::max({slice.left(), slice.top(), slice.right(), slice.bottom()});
    if (art.isNull() || widest <= 0 || slice.left() + slice.right() >= art.width() || slice.top() + slice.bottom() >= art.height())
        return;
    const qreal scale = edge / widest;
    edges_ = QMarginsF(slice) * scale;
    const int xs[] = {0, slice.left(), art.width() - slice.right(), art.width()};
    const int ys[] = {0, slice.top(), art.height() - slice.bottom(), art.height()};
    for (int i = 0; i < 9; ++i) {
        const int column = i % 3, row = i / 3;
        const QRect from(QPoint(xs[column], ys[row]), QPoint(xs[column + 1] - 1, ys[row + 1] - 1));
        if (from.isEmpty())
            continue;
        const QSize to = (QSizeF(from.size()) * scale * screenRatio()).toSize().expandedTo({1, 1});
        const QImage piece = art.copy(from).scaled(to, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
        parts_[i] = atRatio(tiled ? mirrored(piece, column == 1, row == 1) : piece);
    }
}

void NineSlice::draw(QPainter& painter, const QRectF& rect) const
{
    if (isNull() || rect.isEmpty())
        return;
    const qreal fit = std::min({1.0, rect.width() / (edges_.left() + edges_.right()), rect.height() / (edges_.top() + edges_.bottom())});
    // Cuts between pixels would show as hairlines between the pieces.
    const qreal ratio = painter.device()->devicePixelRatioF();
    const auto snap = [ratio](qreal at) { return std::round(at * ratio) / ratio; };
    const qreal xs[] = {rect.left(), snap(rect.left() + edges_.left() * fit), snap(rect.right() - edges_.right() * fit), rect.right()};
    const qreal ys[] = {rect.top(), snap(rect.top() + edges_.top() * fit), snap(rect.bottom() - edges_.bottom() * fit), rect.bottom()};
    painter.save();
    painter.setRenderHint(QPainter::SmoothPixmapTransform);
    for (int i = 0; i < 9; ++i) {
        const int column = i % 3, row = i / 3;
        const QRectF to(QPointF(xs[column], ys[row]), QPointF(xs[column + 1], ys[row + 1]));
        if (to.isEmpty() || parts_[i].isNull() || (i == 4 && open_))
            continue;
        if (tiled_ && fit == 1 && (column == 1 || row == 1))
            painter.drawTiledPixmap(to, parts_[i]);
        else
            painter.drawPixmap(to, parts_[i], QRectF(parts_[i].rect()));
    }
    painter.restore();
}

const Skin& Skin::current()
{
    static const Skin instance;
    return instance;
}

Skin::Skin()
{
    const QString name = !chosen_.first.isEmpty() ? chosen_.first : QSettings().value(QStringLiteral("interface/look"), QStringLiteral("flat")).toString();
    table_ = readJsonObject(QStringLiteral(":/skins/%1.json").arg(name));
    dir_ = !chosen_.second.isEmpty() ? chosen_.second : qEnvironmentVariable("LIVEWDF_SKIN_DIR", QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/skins/") + name);
    real_ = table_.value(u"photographed").toBool() && QFileInfo(dir_).isDir() && !QDir(dir_).isEmpty();
    chrome_ = table_.value(u"chrome").toBool();
    if (real_)
        index_ = readJsonObject(dir_ + QStringLiteral("/index.json"));
}

Skin::Scope::Scope(const QObject& receiver) : Scope(receiver.isWidgetType() ? onHardware(static_cast<const QWidget&>(receiver)) : hardware_) {}

bool Skin::onHardware(const QWidget& widget)
{
    if (!current().real_)
        return false;
    for (const QWidget* at = &widget; at; at = at->isWindow() ? nullptr : at->parentWidget())
        if (const QVariant mark = at->property("hardware"); mark.isValid())
            return mark.toBool();
    return false;
}

bool Skin::has(const QString& file) const
{
    return real() && QFileInfo::exists(dir_ + u'/' + file);
}

QImage Skin::load(const QString& file) const
{
    return real_ ? QImage(dir_ + u'/' + file).convertToFormat(QImage::Format_ARGB32_Premultiplied) : QImage();
}

QPixmap Skin::material(const QString& key) const
{
    if (!real())
        return {};
    auto tile = tiles_.find(key);
    if (tile == tiles_.end()) {
        const QImage art = load(QStringLiteral("materials/%1.png").arg(key));
        const qreal side = table_.value(u"materials").toObject().value(key).toDouble(512) * screenRatio();
        tile = tiles_.insert(key, art.isNull() ? QPixmap() : atRatio(art.scaledToWidth(std::max(1, qRound(side)), Qt::SmoothTransformation)));
    }
    return *tile;
}

QPixmap Skin::surface(const QString& region) const
{
    if (!real())
        return {};
    const QString key = u':' + region;
    auto tile = tiles_.find(key);
    if (tile == tiles_.end()) {
        const QJsonObject row = table_.value(u"regions").toObject().value(region).toObject();
        QPixmap pixmap = row.isEmpty() ? QPixmap() : material(row.value(u"material").toString());
        if (const double shade = row.value(u"shade").toDouble(); shade > 0 && !pixmap.isNull()) {
            QPainter painter(&pixmap);
            painter.setCompositionMode(QPainter::CompositionMode_SourceAtop);
            painter.fillRect(QRectF(QPointF(), pixmap.deviceIndependentSize()), QColor::fromRgbF(0, 0, 0, float(shade)));
        }
        tile = tiles_.insert(key, pixmap);
    }
    return *tile;
}

QBrush Skin::brush(const QString& region, const QColor& flat) const
{
    const QPixmap tile = surface(region);
    return tile.isNull() ? QBrush(flat) : QBrush(flat, tile);
}

const NineSlice& Skin::frame(const QString& key) const
{
    auto frame = frames_.find(key);
    if (frame == frames_.end()) {
        const QJsonObject row = table_.value(u"frames").toObject().value(key).toObject();
        // Two rows may show one picture at different widths.
        const QString art = row.value(u"art").toString(key);
        // The art knows its own borders best.
        QJsonArray slice = index_.value(u"frames").toObject().value(art).toObject().value(u"margins").toArray();
        if (slice.size() != 4)
            slice = row.value(u"margins").toArray();
        frame = frames_.try_emplace(key, load(QStringLiteral("frames/%1.png").arg(art)),
                                  QMargins(slice.at(0).toInt(), slice.at(1).toInt(), slice.at(2).toInt(), slice.at(3).toInt()),
                                  row.value(u"edge").toDouble(8), row.value(u"tiled").toBool(), row.value(u"open").toBool()).first;
    }
    return frame->second;
}

QPixmap Skin::part(const QString& name, const QSizeF& size, Qt::AspectRatioMode aspect) const
{
    return sized(u"parts/" + name, size, aspect);
}

QPixmap Skin::sized(const QString& file, const QSizeF& size, Qt::AspectRatioMode aspect) const
{
    const QSize pixels = (size * screenRatio()).toSize();
    if (!real() || pixels.isEmpty())
        return {};
    const auto key = sizedKey(aspect == Qt::KeepAspectRatio ? file : u'=' + file, pixels);
    if (const QPixmap* cached = sized_.object(key))
        return *cached;
    QPixmap pixmap;
    if (const QImage art = load(file + u".png"); !art.isNull()) {
        const QImage fitted = art.scaled(pixels, aspect, Qt::SmoothTransformation);
        QImage whole(pixels, QImage::Format_ARGB32_Premultiplied);
        whole.fill(Qt::transparent);
        QPainter(&whole).drawImage((pixels.width() - fitted.width()) / 2, (pixels.height() - fitted.height()) / 2, fitted);
        pixmap = atRatio(whole);
    }
    sized_.insert(key, new QPixmap(pixmap), kilobytes(pixmap));
    return pixmap;
}

bool Skin::fill(QPainter& painter, const QRectF& rect, const QString& region) const
{
    const QPixmap tile = surface(region);
    if (tile.isNull())
        return false;
    // Counted from the widget's corner, so neighbouring areas and partial repaints join up.
    const QSizeF size = tile.deviceIndependentSize();
    painter.drawTiledPixmap(rect, tile, {std::fmod(rect.x(), size.width()), std::fmod(rect.y(), size.height())});
    return true;
}

bool Skin::drawFrame(QPainter& painter, const QRectF& rect, const QString& key) const
{
    if (!real())
        return false;
    const NineSlice& slices = frame(key);
    if (slices.isNull() || rect.isEmpty())
        return !slices.isNull();
    // Keys and slots come in a few sizes and by the hundred, large frames one at a time.
    constexpr int largest = 256 * 64;
    if (rect.width() * rect.height() > largest) {
        slices.draw(painter, rect);
        return true;
    }
    const auto cacheKey = sizedKey(u':' + key, (rect.size() * screenRatio()).toSize());
    QPixmap whole;
    if (const QPixmap* cached = sized_.object(cacheKey)) {
        whole = *cached;
    } else {
        whole = QPixmap((rect.size() * screenRatio()).toSize().expandedTo({1, 1}));
        whole.setDevicePixelRatio(screenRatio());
        whole.fill(Qt::transparent);
        QPainter wholePainter(&whole);
        slices.draw(wholePainter, {QPointF(), rect.size()});
        wholePainter.end();
        sized_.insert(cacheKey, new QPixmap(whole), kilobytes(whole));
    }
    painter.drawPixmap(rect.topLeft(), whole);
    return true;
}

bool Skin::drawPart(QPainter& painter, const QRectF& rect, const QString& name, qreal degrees, Qt::AspectRatioMode aspect) const
{
    // Turning a picture softens it, so a turned one starts at twice the size.
    const QPixmap art = part(name, degrees != 0 ? rect.size() * 2 : rect.size(), aspect);
    if (art.isNull())
        return false;
    if (degrees == 0) {
        painter.drawPixmap(rect.topLeft(), art);
        return true;
    }
    painter.save();
    painter.setRenderHint(QPainter::SmoothPixmapTransform);
    painter.translate(rect.center());
    painter.rotate(degrees);
    painter.drawPixmap(QRectF(-rect.width() / 2, -rect.height() / 2, rect.width(), rect.height()), art, QRectF(art.rect()));
    painter.restore();
    return true;
}

void Skin::drawGlare(QPainter& painter, const QRectF& rect) const
{
    if (const QPixmap glare = sized(QStringLiteral("materials/glass-glare"), rect.size(), Qt::IgnoreAspectRatio); !glare.isNull())
        painter.drawPixmap(rect.topLeft(), glare);
}

bool Skin::drawKey(QPainter& painter, const QRectF& rect, bool down, const QColor& lit) const
{
    if (!real())
        return false;
    const bool lamp = lit.isValid() && lit.valueF() > 0.6;
    drawKeyCap(painter, rect, lit, lamp, down);
    if (lit.isValid() && !lamp) // a weaker light only warms the cap
        painter.drawPixmap(rect.topLeft(), keptPicture(QStringLiteral("key tint %1").arg(lit.rgba()), rect.size(), painter.device()->devicePixelRatioF(),
                                                       [&lit](QPainter& on, const QRectF& area) { drawGlow(on, area.adjusted(2, 2, -2, -3), lit); }));
    return true;
}

int Skin::layoutMetric(const QString& key) const
{
    const QJsonValue own = table_.value(u"layout").toObject().value(key);
    return real() && own.isDouble() ? own.toInt() : theme().metric(u"layout." + key);
}

QMargins Skin::rim(const QString& kind) const
{
    const QJsonArray sides = layout(kind).value(u"rim").toArray();
    if (sides.size() != 4 || surface(layout(kind).value(u"region").toString()).isNull())
        return {};
    return {sides.at(0).toInt(), sides.at(1).toInt(), sides.at(2).toInt(), sides.at(3).toInt()};
}

void Skin::drawRim(QPainter& painter, const QRect& rect) const
{
    const QRect inner = rect.marginsRemoved(rim(QStringLiteral("main")));
    painter.save();
    painter.setClipRegion(QRegion(rect) - inner, Qt::IntersectClip);
    fill(painter, rect, QStringLiteral("desk"));
    // The light falls from the top left: on the outer edge there, and on the inner one across from it.
    const auto edge = [&painter](const QRect& box, const QColor& lit, const QColor& dark) {
        painter.fillRect(box.left(), box.bottom(), box.width(), 1, dark);
        painter.fillRect(box.right(), box.top(), 1, box.height(), dark);
        painter.fillRect(box.left(), box.top(), box.width(), 1, lit);
        painter.fillRect(box.left(), box.top(), 1, box.height(), lit);
    };
    edge(rect, QColor(255, 255, 255, 50), QColor(0, 0, 0, 200));
    edge(inner.adjusted(-1, -1, 1, 1), QColor(0, 0, 0, 200), QColor(255, 255, 255, 40));
    painter.restore();
}

bool drawRail(QPainter& painter, const QRectF& rect)
{
    if (Skin::current().drawFrame(painter, rect, QStringLiteral("rail")))
        return true;
    if (!drawPlate(painter, rect, QStringLiteral("rail")))
        return false;
    // A milled step along both edges.
    painter.fillRect(QRectF(rect.left(), rect.top() + 2, rect.width(), 1), QColor(0, 0, 0, 120));
    painter.fillRect(QRectF(rect.left(), rect.top() + 3, rect.width(), 1), QColor(255, 255, 255, 45));
    painter.fillRect(QRectF(rect.left(), rect.bottom() - 4, rect.width(), 1), QColor(0, 0, 0, 130));
    painter.fillRect(QRectF(rect.left(), rect.bottom() - 3, rect.width(), 1), QColor(255, 255, 255, 45));
    return true;
}

void drawGlow(QPainter& painter, const QRectF& rect, const QColor& colour)
{
    const auto faded = [&colour](double share) {
        QColor shade = colour;
        shade.setAlphaF(float(colour.alphaF() * share));
        return shade;
    };
    QRadialGradient light(0.5, 0.5, 0.75);
    light.setCoordinateMode(QGradient::ObjectMode);
    light.setColorAt(0, faded(1));
    light.setColorAt(1, faded(0.45));
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setCompositionMode(QPainter::CompositionMode_Plus);
    painter.setPen(Qt::NoPen);
    painter.setBrush(light);
    const qreal radius = theme().metric(QStringLiteral("radius.md"));
    painter.drawRoundedRect(rect, radius, radius);
    painter.restore();
}
