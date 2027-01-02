// The windows of the Real look. None has a title bar: its name is at the left of its first row of tools and small keys
// at the right, in a slim strip where it has no such row, and an empty part of that row drags it. A real object has the
// row on its top side, seen from slightly above. With the skin's "chrome" each is a module in a steel housing instead,
// with a nameplate to drag it by. Nothing of this in Flat.
#pragma once

#include <QImage>
#include <QRect>
#include <QString>

#include <functional>

class QPainter;
class QWidget;

// Whether windows have that row instead of a title bar.
bool slimWindows();
// Has them in Flat too. Call before the first window.
void useSlimWindows();

// The top side of a real object: frames/<picture>.png of the skin or, until it has one, drawn in the metal of `edge`,
// the upper edge of its front.
struct TopFace {
    QString picture = QStringLiteral("top-face");
    QImage edge;
};

// The row at the top of `view`, for the window it is shown in now: the desktop's, its own, or none.
struct WindowRow {
    std::function<void()> pop; // out of the desktop and back
    std::function<void(QPoint)> dropped; // where a drag inside the desktop ended
    std::function<TopFace()> top; // of a real object, which stays where it is in the desktop
    bool ownStrip = false; // leaves the view's first row of tools alone
};
void addWindowRow(QWidget& view, WindowRow row);

// Three lines in each lower corner of `window` to resize it by, `sides` in from its edges. Places them anew when called again.
void placeGrips(QWidget& window, const QMargins& sides = {});

// Gives a window the rim of its kind, which its layout then stays inside. The first call counts.
void setRim(QWidget& window, const QString& kind, std::function<TopFace()> top = {});
// The size of a window of its own that is to show as much as one of `inside` does in the window manager's frame.
QSize framedSize(const QSize& inside, const QString& kind = QStringLiteral("floating"));
// What is behind a window's title: the top of its housing around `opening`.
void drawWindowTop(QPainter& painter, const QRect& window, const QRect& bar, const QRect& opening);
// The nameplate within `room`, as wide as its `title` needs.
void drawWindowName(QPainter& painter, const QRect& room, const QString& title, bool active, bool centred);
