// How the app looks beyond its colours: Flat, drawn from the theme tokens, or Real, built from photographed
// materials, frames and parts in a folder of their own. Real's table (resources/skins/real.json) says which material
// and frame each region wears. Every getter is null and every draw function false where the art is missing, and the
// caller then draws Flat.
#pragma once

#include <QBrush>
#include <QCache>
#include <QColor>
#include <QHash>
#include <QJsonObject>
#include <QMarginsF>
#include <QPixmap>
#include <QString>

#include <unordered_map>
#include <utility>

class QPainter;
class QWidget;

// A picture whose corners keep their size while its edges, and its middle unless it is an open frame, fill the rest.
class NineSlice {
public:
    NineSlice() = default;
    // `slice` is the picture's border in its own pixels, `edge` how wide its widest side shows.
    NineSlice(const QImage& art, const QMargins& slice, qreal edge, bool tiled, bool open);
    bool isNull() const { return parts_[0].isNull(); }
    QMarginsF edges() const { return edges_; }
    void draw(QPainter& painter, const QRectF& rect) const;

private:
    QPixmap parts_[9]; // row by row
    QMarginsF edges_;
    bool tiled_ = false;
    bool open_ = false;
};

class Skin {
public:
    static const Skin& current();
    // The look ("flat" or "real") and its pictures' folder, instead of the saved setting. Call before the first drawing.
    static void choose(const QString& look, const QString& dir = {}) { chosen_ = {look, dir}; }
    // Photoreal where it is asked: hardware (devices and the console) always, the software around it only with
    // "chrome" in real.json.
    bool real() const { return real_ && (chrome_ || hardware_); }
    bool chrome() const { return real_ && chrome_; }
    // Whether the look is on at all.
    bool photographed() const { return real_; }

    // While it lives, what is drawn and measured is hardware, or what its event's receiver is: a widget with the property
    // "hardware", or inside one.
    class Scope {
    public:
        explicit Scope(bool hardware = true) : before_(std::exchange(hardware_, hardware)) {}
        explicit Scope(const QObject& receiver);
        ~Scope() { hardware_ = before_; }
        Q_DISABLE_COPY(Scope)

    private:
        bool before_;
    };
    static bool onHardware(const QWidget& widget);
    QString dir() const { return dir_; }

    bool has(const QString& file) const; // such as "parts/fader-cap.png"
    // A tile to repeat over an area, at the screen's own resolution.
    QPixmap material(const QString& key) const;
    // The material a region (window, title, dock, transport, header-module, bed, console, browser, rack, screen, dialog)
    // wears, toned as its table row says.
    QPixmap surface(const QString& region) const;
    // The same for a palette or a view's background; `flat` alone where the region has no picture.
    QBrush brush(const QString& region, const QColor& flat) const;
    const NineSlice& frame(const QString& key) const;
    // The part fitted into the middle of `size`, or stretched over it with Qt::IgnoreAspectRatio, as glass is.
    QPixmap part(const QString& name, const QSizeF& size, Qt::AspectRatioMode aspect = Qt::KeepAspectRatio) const;

    bool fill(QPainter& painter, const QRectF& rect, const QString& region) const;
    bool drawFrame(QPainter& painter, const QRectF& rect, const QString& key) const;
    bool drawPart(QPainter& painter, const QRectF& rect, const QString& name, qreal degrees = 0,
                  Qt::AspectRatioMode aspect = Qt::KeepAspectRatio) const;
    // The reflection on a pane of glass, stretched over it.
    void drawGlare(QPainter& painter, const QRectF& rect) const;
    // A key standing up, or held or latched down; `lit` lights it from inside.
    bool drawKey(QPainter& painter, const QRectF& rect, bool down, const QColor& lit = {}) const;
    // The frame around a kind of window (main, floating, dock, device): none in Flat.
    QMargins rim(const QString& kind) const;
    void drawRim(QPainter& painter, const QRect& rect) const; // the main window's
    // A size under "layout" in the look's table, or the theme's own.
    int layoutMetric(const QString& key) const;

private:
    QJsonObject layout(const QString& kind) const { return table_.value(u"layout").toObject().value(kind).toObject(); }
    Skin();
    QImage load(const QString& file) const;
    QPixmap sized(const QString& file, const QSizeF& size, Qt::AspectRatioMode aspect) const;

    QString dir_;
    bool real_ = false;
    bool chrome_ = false;
    static inline thread_local bool hardware_ = false;
    static inline std::pair<QString, QString> chosen_;
    QJsonObject table_;
    QJsonObject index_;
    mutable QHash<QString, QPixmap> tiles_;
    mutable std::unordered_map<QString, NineSlice> frames_; // hands out references
    mutable QCache<std::pair<QString, qint64>, QPixmap> sized_{48 * 1024}; // in kilobytes
};

// A machined metal bar with a title engraved in it, such as a window's header.
bool drawRail(QPainter& painter, const QRectF& rect);

// Light from `colour` added to what is there, strongest in the middle of `rect`.
void drawGlow(QPainter& painter, const QRectF& rect, const QColor& colour);
