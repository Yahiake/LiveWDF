#include "sheetmetal.h"

#include "iconbutton.h"
#include "skin.h"
#include "solids.h"
#include "theme.h"

#include <QAbstractButton>
#include <QAbstractItemView>
#include <QApplication>
#include <QEvent>
#include <QLayout>
#include <QPainter>
#include <QScrollArea>
#include <QScrollBar>
#include <QTreeView>

#include <algorithm>
#include <vector>

namespace sheetmetal {
namespace {

const QColor lamp(0xff, 0xa8, 0x3c);

QColor faded(QColor colour, int alpha)
{
    colour.setAlpha(alpha);
    return colour;
}

// An edge turned to the light at the top left and away from it at the bottom right, or the other way round.
void edge(QPainter& painter, const QRectF& rect, qreal radius, const QColor& topLeft, const QColor& bottomRight)
{
    QLinearGradient light(rect.topLeft(), rect.topLeft() + QPointF(rect.height(), rect.height()) * 0.9);
    light.setColorAt(0, topLeft);
    light.setColorAt(0.5, faded(topLeft, topLeft.alpha() / 3));
    light.setColorAt(0.55, faded(bottomRight, bottomRight.alpha() / 2));
    light.setColorAt(1, bottomRight);
    painter.setPen(QPen(light, 1));
    painter.setBrush(Qt::NoBrush);
    painter.drawRoundedRect(rect.adjusted(0.5, 0.5, -0.5, -0.5), radius, radius);
}

// The plates under the sections of a page, each from a sectionLabel down to the next one or to a gap.
void sections(QPainter& painter, const QWidget& page)
{
    std::vector<std::pair<QRect, bool>> rows; // and whether it is a title
    for (const QWidget* child : page.findChildren<QWidget*>(Qt::FindDirectChildrenOnly))
        if (child->isVisible() && !child->isWindow() && !child->property("rim").isValid())
            rows.emplace_back(child->geometry(), child->property("section").toBool());
    std::ranges::sort(rows, {}, [](const auto& row) { return row.first.top(); });
    for (auto title = rows.begin(); title != rows.end(); ++title) {
        if (!title->second)
            continue;
        QRect area = title->first;
        for (auto row = title + 1; row != rows.end(); ++row) {
            if (row->first.left() > area.right() || row->first.right() < area.left())
                continue;
            if ((row->second && row->first.top() > title->first.top()) || row->first.top() > area.bottom() + 16)
                break;
            area |= row->first;
        }
        plate(painter, area.adjusted(-8, 0, 8, 5));
    }
}

// The light falling over a whole panel, and its edges.
void lie(QPainter& painter, const QRectF& rect)
{
    QLinearGradient light(rect.topLeft(), rect.topLeft() + QPointF(std::min(rect.width(), 500.0), std::min(rect.height(), 700.0)));
    light.setColorAt(0, QColor(255, 255, 255, 30));
    light.setColorAt(0.35, QColor(255, 255, 255, 8));
    light.setColorAt(1, QColor(0, 0, 0, 70));
    painter.fillRect(rect, light);
    edge(painter, rect, 0, QColor(255, 255, 255, 70), QColor(0, 0, 0, 210));
}

// Empty rows under the last one of a list that leaves room, so that its sheet goes on to the bottom.
void bed(QPainter& painter, const QWidget& viewport)
{
    const auto* list = qobject_cast<const QAbstractItemView*>(viewport.parentWidget());
    painter.fillRect(viewport.rect(), QColor(0x17, 0x17, 0x17));
    if (!list || !list->model() || list->verticalScrollBar()->maximum() > 0) // asking for the last row of a long list costs
        return;
    const auto* tree = qobject_cast<const QTreeView*>(list);
    QModelIndex last = list->rootIndex();
    do
        last = list->model()->index(list->model()->rowCount(last) - 1, 0, last);
    while (tree && last.isValid() && tree->isExpanded(last) && list->model()->hasChildren(last));
    const int row = theme().metric(QStringLiteral("control.height.md"));
    for (int y = last.isValid() ? std::max(0, list->visualRect(last).bottom() + 1) : 0; y < viewport.height(); y += row)
        drawListRow(painter, {0, y, viewport.width(), row}, false, false);
}

class Dresser : public QObject {
public:
    Dresser(QWidget& widget, Piece piece) : QObject(&widget), widget_(widget), piece_(piece) { widget.installEventFilter(this); }

protected:
    bool eventFilter(QObject*, QEvent* event) override
    {
        if (event->type() != QEvent::Paint)
            return false;
        QPainter painter(&widget_);
        painter.setRenderHint(QPainter::Antialiasing);
        const QRectF area = widget_.rect();
        switch (piece_) {
        case Piece::Panel:
            lie(painter, area);
            sections(painter, widget_);
            break;
        case Piece::Sections: sections(painter, widget_); break;
        case Piece::Bed: bed(painter, widget_); break;
        case Piece::Plate: plate(painter, area); break;
        case Piece::Recess: drawWell(painter, area); break;
        case Piece::Slot:
            drawSlot(painter, area);
            if (const QWidget* typing = QApplication::focusWidget(); typing && (typing == &widget_ || widget_.isAncestorOf(typing)))
                edge(painter, area, 3, lamp, lamp);
            break;
        case Piece::Display:
            drawGlassDisplay(painter, area, lamp);
            drawGlassEdge(painter, area);
            break;
        case Piece::Key:
        case Piece::LitKey: {
            const auto* button = qobject_cast<const QAbstractButton*>(&widget_);
            const bool chosen = button && button->isChecked();
            drawKeyCap(painter, area.adjusted(1, 1, -1, -1), {}, widget_.isEnabled() && piece_ == Piece::LitKey, chosen || (button && button->isDown()));
            if (const QColor tint = chosen ? theme().color(QStringLiteral("color.active.muted")) : widget_.underMouse() && widget_.isEnabled() ? theme().color(QStringLiteral("color.surface.hover")) : QColor(); tint.isValid())
                drawGlow(painter, area.adjusted(2, 2, -2, -2), tint);
        }
        }
        return false;
    }

private:
    QWidget& widget_;
    Piece piece_;
};

} // namespace

bool plate(QPainter& painter, const QRectF& rect)
{
    return drawHousing(painter, rect);
}

bool toggle(QPainter& painter, const QRectF& rect, bool on)
{
    if (!drawWell(painter, rect))
        return false;
    const qreal half = rect.width() / 2;
    if (on)
        painter.fillRect(rect.adjusted(2, 3, -half, -3), lamp);
    return drawBlock(painter, QRectF(on ? rect.left() + half : rect.left() + 1, rect.top() + 1, half - 1, rect.height() - 2), QColor(0xb4, 0xb2, 0xae), 2);
}

QPixmap glyph(const QString& icon, int side, const QColor& tint, qreal ratio)
{
    if (!Skin::current().real())
        return tintedIcon(icon, side, tint, ratio);
    static QHash<QString, QPixmap> cut;
    QPixmap& shown = cut[QStringLiteral("%1|%2|%3|%4").arg(icon).arg(side).arg(tint.rgba()).arg(ratio)];
    if (shown.isNull()) {
        QPixmap made(QSize(side, side) * ratio);
        made.setDevicePixelRatio(ratio);
        made.fill(Qt::transparent);
        QPainter on(&made);
        on.drawPixmap(0, -1, tintedIcon(icon, side, QColor(0, 0, 0, 220), ratio));
        on.drawPixmap(0, 1, tintedIcon(icon, side, QColor(255, 255, 255, 45), ratio));
        on.drawPixmap(0, 0, tintedIcon(icon, side, tint, ratio));
        on.end();
        shown = made;
    }
    return shown;
}

QPixmap star(bool lit, int side, qreal ratio)
{
    const QString name = QStringLiteral("favorite");
    const QColor tint = theme().color(lit ? QStringLiteral("color.icon.active") : QStringLiteral("color.icon.disabled"));
    if (!lit || !Skin::current().real())
        return glyph(name, side, tint, ratio);
    static QHash<std::pair<int, int>, QPixmap> lamps;
    QPixmap& shown = lamps[{side, qRound(ratio * 100)}];
    if (shown.isNull()) {
        QPixmap made(QSize(side, side) * ratio);
        made.setDevicePixelRatio(ratio);
        made.fill(Qt::transparent);
        QPainter on(&made);
        QRadialGradient halo(QPointF(side, side) / 2, side / 2.0);
        halo.setColorAt(0, faded(lamp, 200));
        halo.setColorAt(1, faded(lamp, 0));
        on.fillRect(0, 0, side, side, halo);
        on.drawPixmap(0, 0, tintedIcon(name, side, QColor(0xff, 0xdc, 0x8a), ratio));
        on.end();
        shown = made;
    }
    return shown;
}

void dress(QWidget& widget, Piece piece)
{
    if (!Skin::current().real() || widget.property("dressed").toBool())
        return;
    // The style reads it too, and leaves a field's own frame out.
    widget.setProperty("dressed", true);
    new Dresser(widget, piece);
}

void seeThrough(QScrollArea& area)
{
    if (!Skin::current().real())
        return;
    area.viewport()->setAutoFillBackground(false);
    area.widget()->setAutoFillBackground(false);
}

QString under(const QColor& flat)
{
    return Skin::current().real() ? QStringLiteral("transparent") : flat.name();
}

} // namespace sheetmetal
