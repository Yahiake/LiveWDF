// The solid things the note windows, the arrangement and the transport are built of in the Real look: blocks, rubber pads, piano keys, steel modules and
// recesses, lit from the top left. As the Skin's own draw functions each returns false in the Flat look, and the
// caller then draws Flat.
#pragma once

#include <QBrush>
#include <QColor>
#include <QLineF>
#include <QPixmap>
#include <QPolygonF>
#include <QRectF>
#include <QString>

#include <functional>
#include <span>

class QPainter;
class QPainterPath;
class QPen;

// The material of a skin region, moving along with content scrolled by `scroll`.
bool drawSurface(QPainter& painter, const QRectF& rect, const QString& region, QPointF scroll = {});
// A painted steel module between its neighbours above and below.
bool drawModule(QPainter& painter, const QRectF& rect, bool current, QPointF scroll = {});
// A bar or panel of a region's metal, machined flat: light along its upper edge, falling into shade below.
bool drawPlate(QPainter& painter, const QRectF& rect, const QString& region);
// A readout's display with its glass in one go, lit amber from behind, and what it shows its text in.
bool drawDisplay(QPainter& painter, const QRectF& rect);
QColor displayInk(const QColor& flat);
// The paper strip a name is written on; returns the ink, in Flat the theme's.
QColor drawNameStrip(QPainter& painter, const QRectF& rect, bool dim);
// A ruler of brushed aluminium, what is engraved in it, and the brass bracket around a range, dull while `on` is false.
bool drawRule(QPainter& painter, const QRectF& rect);
QColor ruleInk();
bool drawBracket(QPainter& painter, const QRectF& range, bool on);
// A dark hollow behind glass.
bool drawWell(QPainter& painter, const QRectF& rect);
// The shade that the rim around `rect` casts into it.
void drawRecess(QPainter& painter, const QRectF& rect);
// A list's row: a strip of one dark sheet between two cut lines, the selected one a lit amber bar.
bool drawListRow(QPainter& painter, const QRect& rect, bool selected, bool hovered);
// Text in the painter's pen, cut into what is under it; plain text when Flat.
void drawEngravedText(QPainter& painter, const QRectF& rect, int flags, const QString& text);

// A grid row's tone, and lines cut into the bed the deeper the heavier they are (0 to 2).
bool drawRowTone(QPainter& painter, const QRectF& row, const QColor& flat);
bool drawEngraved(QPainter& painter, std::span<const QLineF> lines, int weight);

// How far a block's shadow and light reach past it.
inline constexpr int blockReach = 4;
// A satin plastic block, such as a note, with its rim lit in `rim` when that is valid.
bool drawBlock(QPainter& painter, const QRectF& rect, const QColor& colour, qreal radius, const QColor& rim = {});
// A bar of light on a display, with its glow.
bool drawLitBar(QPainter& painter, const QRectF& rect, const QColor& colour, qreal radius, const QColor& rim = {});
// A block's finish for other shapes: plain `colour` when Flat.
QBrush satin(const QRectF& rect, const QColor& colour);
// A clip's colour as plastic: the theme's deep ones get enough light to read as coloured.
QColor plastic(const QColor& colour);
// A slider on its lit stalk, in a slot that runs from `top` down to `bottom`.
bool drawSlider(QPainter& painter, qreal top, qreal bottom, QPointF foot, QPointF head, const QColor& colour, const QColor& rim = {});
// The same without a slot.
bool drawStalk(QPainter& painter, QPointF foot, QPointF head, const QColor& colour, const QColor& rim = {});

// Rubber in two tones for alternate beats, or lit from inside in `colour`; Clip keeps dark enough for light text.
// Launch is a clip's own pad, which at full light shines in litPad(), a ground for dark text.
enum class Rubber { Dark, Pale, Lit, Clip, Launch };
QColor litPad(const QColor& colour, qreal light);
bool drawPad(QPainter& painter, const QRectF& rect, Rubber pad, const QColor& colour = {}, qreal light = 1);

// A key of a keyboard standing on its side, its front to the right.
enum class PianoKey { White, Root, Black };
bool drawPianoKey(QPainter& painter, const QRectF& rect, PianoKey key);

// A display: its dark screen, or the theme's inset colour when Flat, with lines etched on it where it draws no grid of its own;
// and the glass, glare and bezel that go over what it shows, whose rim reaches screenRim() into it, 0 when Flat.
void drawScreen(QPainter& painter, const QRectF& rect, bool graticule = false);
// A readout's is narrow.
enum class Rim { Narrow, Broad };
void drawGlass(QPainter& painter, const QRectF& rect, Rim rim = Rim::Broad);
qreal screenRim();
// A small readout's or meter's display, `flat` when Flat.
void drawReadout(QPainter& painter, const QRectF& rect, const QColor& flat);
// A display's grid lines, its main trace and the spectrum behind that: `flat` when Flat.
QColor etched(const QColor& flat);
QColor phosphor(const QColor& flat);
QColor afterglow(const QColor& flat, int alpha);
// A line with its glow, and the glow alone in hairlines, as Qt's stroker costs tens of ms on a jagged line.
void drawBeam(QPainter& painter, const QPainterPath& line, const QPen& pen);
void drawBeam(QPainter& painter, const QPolygonF& line, const QPen& pen);
void drawHaze(QPainter& painter, const QPolygonF& line, const QColor& colour);
// A small lit dot's fill, plain `colour` when Flat, and the light around it.
QBrush lens(QPointF centre, qreal radius, const QColor& colour);
void drawHalo(QPainter& painter, QPointF centre, qreal radius, const QColor& colour);

// A still picture, painted by `paint` once per name and size.
QPixmap keptPicture(const QString& name, const QSizeF& size, qreal ratio, const std::function<void(QPainter&, const QRectF&)>& paint);

// The parts every window is built of. Each picture is kept by size and state, and takes its art from the skin where
// that has the part, under its name.
inline constexpr qreal keyReach = 4; // how far a lit key's light falls outside its rect
inline constexpr qreal glassBezel = 4;
// The shade under a part standing `height` above the metal, and the light of a lamp under `body`: both fall outside it.
bool drawContactShadow(QPainter& painter, const QRectF& body, qreal height = 4, qreal radius = 3, bool inFlat = false);
bool drawRoundShadow(QPainter& painter, const QRectF& body, qreal height = 4);
bool drawGlowSprite(QPainter& painter, const QRectF& body, const QColor& colour, qreal reach = 8);
// A module's dark steel: a whole panel, or the frame around an `opening`.
bool drawHousing(QPainter& painter, const QRectF& rect, const QRectF& opening = {});
// A backlit rubber pad.
bool drawPadCap(QPainter& painter, const QRectF& rect, const QColor& lamp = {}, bool lit = false);
// A brushed plate with `text` engraved in the painter's font, elided.
bool drawNameplate(QPainter& painter, const QRectF& rect, const QString& text);
// A key cap in its bezel, moving down when `pressed`; its `lamp` shines through it when `lit`. What is printed on it goes in
// keyCapInk(), moved down by keyCapTravel().
// `pale` 0..1 lightens one that is not lit.
bool drawKeyCap(QPainter& painter, const QRectF& rect, const QColor& lamp = {}, bool lit = false, bool pressed = false, qreal pale = 0);
QColor keyCapInk(const QColor& lamp, bool lit);
// A step sequencer's key cap, paler in every other beat, lit amber, dimly for a channel that is off.
bool drawStepCap(QPainter& painter, const QRectF& rect, bool paleBeat, bool lit = false, bool off = false);
qreal keyCapTravel(bool pressed);
// A slot milled into the metal, for what is typed or chosen in it.
bool drawSlot(QPainter& painter, const QRectF& rect, qreal radius = 3);
// A black glass display sunk in its bezel, which is glassBezel wide, lit from behind in `light`; and after its content the
// reflection along its top edge.
bool drawGlassDisplay(QPainter& painter, const QRectF& rect, const QColor& light = {});
// The bezel alone, over content that paints its own ground.
bool drawGlassBezel(QPainter& painter, const QRectF& rect);
bool drawGlassEdge(QPainter& painter, const QRectF& rect);
// A steel handle standing in `rect`, and a strip of slots for the air.
bool drawVentStrip(QPainter& painter, const QRectF& rect);
// A bar of lights along the longer side of `rect`, lit up to `level`, turning yellow and red from there (all 0..1).
bool drawLedBar(QPainter& painter, const QRectF& rect, qreal level, qreal yellow = 0.7, qreal red = 0.9);
// A moulded cap in a track's colour to write its name on; returns the ink, no colour when Flat.
QColor drawScribbleCap(QPainter& painter, const QRectF& rect, const QColor& colour, bool selected = false);

// Console hardware. In the Flat look a function with a `flat` colour fills its area with that and one without draws nothing,
// so a painter makes the same calls in both.
namespace hardware {

// A module of painted steel with a second `coat` of paint. `light` above 0 is a selected one, below 0 one in the shade;
// `piece` says which part of the sheet it is cut from, so neighbours differ.
void panel(QPainter& painter, const QRectF& rect, const QColor& flat, const QColor& coat = {}, double light = 0, int piece = 0);
// The light around a selected module.
void rim(QPainter& painter, const QRectF& rect);
// A hollow milled into the steel; `depth` 0..1 is how little of the steel still shows.
void recess(QPainter& painter, const QRectF& rect, const QColor& flat, double depth = 1);
// A translucent slat in a recess, lit from behind by `lit` 0..1, amber unless `glow` is valid.
void slat(QPainter& painter, const QRectF& rect, const QColor& flat, double lit = 0, const QColor& glow = {});
void groove(QPainter& painter, const QRectF& rect, const QColor& flat);
void lamp(QPainter& painter, const QRectF& rect, const QColor& flat, bool on);
// `rect` is the line a fader runs along.
void faderSlot(QPainter& painter, const QRectF& rect, const QColor& flat);
// Slots milled through a cover for the air.
void vents(QPainter& painter, const QRectF& rect);
// A meter with a needle at `position` 0..1, and which of its still pictures shows that.
void vu(QPainter& painter, const QRectF& rect, double position);
int vuStep(double position);
// The gaps between the lights of a lit column.
void segments(QPainter& painter, const QRectF& rect);

// Drawn whatever the look, for the shared controls while their pictures are missing.
void faderCap(QPainter& painter, const QRectF& rect, bool selected);
void key(QPainter& painter, const QRectF& rect, bool down);
void knob(QPainter& painter, const QRectF& dial);

} // namespace hardware
