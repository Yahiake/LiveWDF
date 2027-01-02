#pragma once

#include <QLabel>
#include <QProxyStyle>

#include <functional>
#include <span>
#include <utility>

class QPainter;

// Fusion with every stock control the app uses (window chrome, scroll bars, combo boxes, menus,
// tooltips, tool bar, hint bar) drawn from the theme tokens.
class Style : public QProxyStyle {
public:
    Style();
    using QProxyStyle::polish;
    void polish(QWidget* widget) override;
    int pixelMetric(PixelMetric metric, const QStyleOption* option, const QWidget* widget) const override;
    int styleHint(StyleHint hint, const QStyleOption* option, const QWidget* widget, QStyleHintReturn* returned) const override;
    QRect subControlRect(ComplexControl control, const QStyleOptionComplex* option, SubControl sub,
                         const QWidget* widget) const override;
    QSize sizeFromContents(ContentsType type, const QStyleOption* option, const QSize& size, const QWidget* widget) const override;
    QIcon standardIcon(StandardPixmap icon, const QStyleOption* option, const QWidget* widget) const override;
    void drawPrimitive(PrimitiveElement element, const QStyleOption* option, QPainter* painter,
                       const QWidget* widget) const override;
    void drawControl(ControlElement element, const QStyleOption* option, QPainter* painter, const QWidget* widget) const override;
    void drawComplexControl(ComplexControl control, const QStyleOptionComplex* option, QPainter* painter,
                            const QWidget* widget) const override;
};

enum class KnobState { Idle, Hover, Drag, Disabled };
// A rotary knob in `dial`: cap, value arc and pointer; `position` runs 0..1 over 270 degrees.
void drawKnob(QPainter& painter, const QRectF& dial, double position, bool bipolar, KnobState state = KnobState::Idle);
// drawKnob into `rect`, rendered once per size, notch and state and blitted after that.
void paintKnob(QPainter& painter, const QRect& rect, double position, bool bipolar, KnobState state = KnobState::Idle);
// The value box shown above a knob or fader while it is dragged, centred on `anchor` (its bottom).
QRectF drawValueTip(QPainter& painter, QPointF anchor, const QString& text);
// A round on/off light centred in `rect`: filled when lit, a hollow ring when off.
void drawLed(QPainter& painter, const QRectF& rect, bool lit);
// A flat rounded step or pad button; the centre pixel is exactly `fill`.
void drawStep(QPainter& painter, const QRect& rect, const QColor& fill);
// A level bar up to y `level`, warning colour above y `warnFrom`, peak colour above y `peakFrom`.
void drawMeter(QPainter& painter, const QRect& bar, int level, int warnFrom, int peakFrom);
// A fader cap with its centre line, accented when the strip is selected.
void drawFaderCap(QPainter& painter, const QRect& cap, bool selected);

// The design's shared pieces (painters.cpp).

enum class ClipKind { Pattern, Audio, Automation };
struct ClipLook {
    QColor colour;  // the clip's body colour, a color.clip.* token or the model's colour
    ClipKind kind = ClipKind::Pattern;
    QString name;
    bool selected = false;
    bool muted = false;
    bool recording = false;
    bool assistant = false;  // made by the assistant: a sparkle before the name
    bool titled = true;
};
// A clip's frame and, if titled, its band with kind icon and name; returns the body under the band.
QRectF drawClip(QPainter& painter, const QRectF& box, const ClipLook& look);
// What text and icons are drawn in on a clip's or channel's own colour: dark on pale ones, light on dark ones.
QColor inkOn(const QColor& ground);
// Content inside drawClip's body: notes as 0..1 rects, min/max sample pairs in -1..1, curve points in 0..1
// with a dot on each of `marks`, or on every point when there are none.
void drawClipNotes(QPainter& painter, const QRectF& body, std::span<const QRectF> notes, const QColor& clip);
void drawClipWaveform(QPainter& painter, const QRectF& body, std::span<const std::pair<float, float>> minMax, const QColor& clip);
void drawClipCurve(QPainter& painter, const QRectF& body, std::span<const QPointF> points, const QColor& ink,
                   std::span<const QPointF> marks = {});
// The lighter header band and the light ink of a clip body colour.
QColor clipHeader(const QColor& body);
QColor clipInk(const QColor& body);

// Track header parts.
void drawColourBand(QPainter& painter, const QRectF& band, const QColor& colour);
// A horizontal level: its groove lit from `origin` to `position`, both 0..1, and its cap.
void drawLevelSlider(QPainter& painter, const QRectF& rect, double position, double origin = 0);
void drawKindIcon(QPainter& painter, const QRectF& rect, ClipKind kind, const QColor& colour);
void drawTwoLineName(QPainter& painter, const QRectF& rect, const QString& name, const QString& detail, bool dim = false, bool dimDetail = false, const QColor& scribble = {});
// The plate in a track's colour that its name is written on; returns the ink.
QColor drawTrackName(QPainter& painter, const QRectF& rect, const QColor& colour, bool dim);
// An M, S or R toggle, lit in the mute, solo or record colour when on.
void drawLetterButton(QPainter& painter, const QRectF& rect, QChar letter, bool on, const char* litColour = nullptr);
void drawWordButton(QPainter& painter, const QRectF& rect, const QString& word, bool on, const QColor& lit, const QColor& ink);

// Mixer strip parts: an insert slot (empty name: an empty slot), the level and peak readouts,
// the output line and the name plate in the channel's colour.
void drawInsertSlot(QPainter& painter, const QRectF& rect, const QString& name, bool active, bool assistant = false);
void drawReadoutPair(QPainter& painter, const QRectF& rect, const QString& level, const QString& peak, bool clipped, bool assistant = false);
void drawOutputLine(QPainter& painter, const QRectF& rect, const QString& destination, bool dim = false);
// `icon`, a ui/icons name, shows before the name. A name too wide for one line wraps where the plate is high enough.
void drawNamePlate(QPainter& painter, const QRectF& rect, const QString& name, const QColor& colour, bool selected, const QString& icon = {});
// The name broken at its last space that fits, the second line cut off where it is too long.
QString wrappedName(const QFontMetrics& metrics, const QString& name, int width);
// Whether a plate this wide has to wrap the name, which takes namePlateHeight(true).
bool wrapsOnPlate(const QString& name, qreal width, bool icon);
int namePlateHeight(bool wrapped);
// The rack's channel name button: the channel's colour as a bar along its left edge.
void drawNameButton(QPainter& painter, const QRectF& rect, const QString& name, const QColor& colour, bool off);

// Tabs: return each label's rect for hit testing.
QList<QRectF> drawSegmented(QPainter& painter, const QRectF& rect, const QStringList& labels, int current);
QList<QRectF> drawUnderlinedTabs(QPainter& painter, const QRectF& rect, const QStringList& labels, int current);
// A browser row: optional icon, text, then a star when starred or else the count when not negative.
void drawListRow(QPainter& painter, const QRectF& rect, const QString& icon, const QString& text, int count, bool starred,
                 bool selected, bool hovered);

// Small uppercase label, the transport's bar:beat:tick display and a captioned value box.
QFont captionFont(QFont font);
// A name that gives way to the room there is.
class NameLabel : public QLabel {
public:
    QString lead;  // a word ahead of the name, whole or left out
    Qt::TextElideMode elide = Qt::ElideRight;
    QSize sizeHint() const override;

protected:
    QSize minimumSizeHint() const override;
    void paintEvent(QPaintEvent* event) override;
};
// A form's section header in the caption face.
QLabel* sectionLabel(const QString& text);
void drawCaption(QPainter& painter, const QRectF& rect, const QString& text, Qt::Alignment align = Qt::AlignLeft, bool display = false);
// One number per caption.
void drawTimeDisplay(QPainter& painter, const QRectF& rect, const QList<int>& parts, const QStringList& captions = {}, const QRectF& window = {});
qreal timeDisplayWidth(const QStringList& captions = {});
void drawValueBox(QPainter& painter, const QRectF& rect, const QString& value, const QString& caption, const QRectF& window = {});
// The one window that displays side by side on a bar share, as `one` of them sees it; they carry the property "display".
QRect sharedDisplay(const QWidget& one);
// How far a display's captions stay above its bezel, which Flat does not draw.
int displayLift();
// An ANALOG or DIGITAL style chip; `accent` for the highlighted kind.
void drawTag(QPainter& painter, const QRectF& rect, const QString& text, bool accent);
// The hint line: icon, title, shortcut key and the description.
void drawHintLine(QPainter& painter, const QRectF& rect, const QString& icon, const QString& title, const QString& shortcut,
                  const QString& text);

// The outline of the step under the mouse.
void drawStepHover(QPainter& painter, const QRect& rect);
// A mixer strip's top line: its number at the left, `detail` (such as the input count) at the right.
void drawStripNumber(QPainter& painter, const QRectF& rect, const QString& number, const QString& detail);

enum class ButtonLook { Normal, Hover, Active, Latched, Disabled };
// An icon button: Active is a filled accent (selected tool), Latched an accent underline (toggle on).
void drawIconButton(QPainter& painter, const QRectF& rect, const QString& icon, ButtonLook look);
// Stop, play and record: a filled square button; record turns red while on.
void drawTransportButton(QPainter& painter, const QRectF& rect, const QString& icon, bool on);
// A two-way switch with a label on each side, such as LITE / FULL.
void drawSwitch(QPainter& painter, const QRectF& rect, bool on, const QString& offLabel, const QString& onLabel);
// A menu row: icon, text, shortcut column, check mark and submenu arrow; hovered rows take the accent.
void drawMenuItem(QPainter& painter, const QRectF& rect, const QIcon& icon, const QString& text, const QString& shortcut,
                  bool hovered, bool checked, bool enabled, bool submenu);

// A rack step's fill: lit in the channel's colour (dimmed while the channel is off), otherwise
// alternating shade per beat of four.
QColor stepColour(bool lit, const QColor& channel, int step, bool channelOff = false);
// A channel's, pattern's or track's colour: its own, else one of the clip palette by id.
QColor contentColour(quint32 rgb, quint64 id);
// The palette's track colours as swatches in `menu`, which a pick closes with the menus it is in.
void offerTrackColours(QMenu& menu, QWidget* parent, QRgb current, std::function<void(const QColor&)> pick);
// The same as a popup at `at`; returns the picked clip body colour, invalid when dismissed.
QColor pickTrackColour(QWidget* parent, const QPoint& at, QRgb current);
