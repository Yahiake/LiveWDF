// The sheet metal of the Browser, the Settings and the other windows of lists and forms in the Real look: photographed
// where the skin has the art, else drawn under the same light. What returns false has drawn nothing, as in Flat, and the
// caller then draws that.
#pragma once

#include <QColor>
#include <QPixmap>
#include <QRectF>
#include <QString>

class QPainter;
class QScrollArea;
class QWidget;

namespace sheetmetal {

// A plate laid on the panel.
bool plate(QPainter& painter, const QRectF& rect);
bool toggle(QPainter& painter, const QRectF& rect, bool on);

// tintedIcon, cut into the metal.
QPixmap glyph(const QString& icon, int side, const QColor& tint, qreal ratio);
// A favourite's star, a little lamp.
QPixmap star(bool lit, int side, qreal ratio);

// A Bed is the sheet a list's rows are cut from. Sections are the plates under a page's titled groups, which a Panel has too.
enum class Piece { Panel, Sections, Plate, Bed, Recess, Slot, Display, Key, LitKey };
// Draws the piece under everything the widget paints itself. Nothing in Flat.
void dress(QWidget& widget, Piece piece);
// Lets the panel a scroll area lies on show through it.
void seeThrough(QScrollArea& area);
// A style sheet's background colour, which gives way to a dressed widget's piece.
QString under(const QColor& flat);

} // namespace sheetmetal
