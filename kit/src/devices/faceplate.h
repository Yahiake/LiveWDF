// The fronts of our own devices in the Real look: painted or brushed plates, and sections engraved in them
// around the layouts that hold the controls. Flat has none of it.
#pragma once

#include "style.h"

#include <QLabel>
#include <QLayout>
#include <QMargins>
#include <QPixmap>
#include <QPointer>
#include <QWidget>

class QPainter;

namespace face {

enum class Plate { None, Steel, Satin, Instrument, Cream, Enamel, Workstation, Brushed, Nickel, Champagne, Blue };

// A key, of rubber where the skin has no picture of one. False in Flat.
bool key(QPainter& painter, const QRectF& rect, bool down, const QColor& lit = {});

// A section engraved in `plate`. Nothing in Flat.
void section(QPainter& painter, const QRectF& rect, Plate plate);
// A large pad with a sound on it, lit from inside in `colour`, or of pale rubber without one. False in Flat.
bool pad(QPainter& painter, const QRectF& rect, const QColor& colour, bool hit);
// Says what the knobs inside `widget` stand on, and draws one in that plate's own cap: false in Flat, or where the plate has none.
void standOn(QWidget& widget, Plate plate);
bool knob(QPainter& painter, const QWidget& on, const QRectF& dial, double position, KnobState state);
// A pale plate has no dark sections: its legends are engraved in the metal itself, in this ink. `flat` on any other.
bool pale(Plate plate);
QColor ink(const QWidget& on, const QColor& flat);
void print(QPainter& painter, const QWidget& on, const QRectF& rect, int flags, const QString& text, const QColor& flat);
// A key cap for each label across `rect`, the `chosen` one lit. False in Flat.
bool keys(QPainter& painter, const QRectF& rect, const QStringList& labels, int chosen, QList<QRectF>* where = nullptr);

// The metal of a plate, for the top side above it.
QImage edgeOf(Plate plate);

// The table that units outside the rack stand on. False in Flat.
bool drawDesk(QPainter& painter, const QRectF& rect);

class Faceplate {
public:
    void engrave(QLayout* layout, const QMargins& beyond) { engraved_.append({layout, {}, beyond}); }
    void engrave(QLabel* label, const QMargins& beyond) { engraved_.append({{}, label, beyond}); }
    // False in Flat. A widget that lies on another's plate of this finish has only its sections, `front` false.
    bool paint(QPainter& painter, const QWidget& on, Plate plate, bool front = true);

private:
    struct Engraved {
        QPointer<QLayout> layout;
        QPointer<QLabel> label;
        QMargins beyond;
    };
    QList<Engraved> engraved_;
    QList<QRect> shown_;
    QPixmap drawn_;
};

// A widget that is a plate.
class Front : public QWidget {
public:
    explicit Front(Plate plate) : plate_(plate) { setProperty("hardware", true); standOn(*this, plate); }
    Faceplate faceplate;

protected:
    void paintEvent(QPaintEvent*) override;

private:
    Plate plate_;
};

} // namespace face
