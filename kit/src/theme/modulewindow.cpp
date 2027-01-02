#include "modulewindow.h"

#include "iconbutton.h"
#include "skin.h"
#include "solids.h"
#include "style.h"
#include "theme.h"

#include <QApplication>
#include <QDialog>
#include <QDockWidget>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QMainWindow>
#include <QMdiArea>
#include <QMdiSubWindow>
#include <QMouseEvent>
#include <QPainter>
#include <QPointer>
#include <QScreen>
#include <QSizeGrip>
#include <QStyleOption>
#include <QTimer>
#include <QWindow>

#include <algorithm>

namespace {

constexpr int cornerReach = 16;
constexpr int stripHeight = 18;
constexpr int gripSide = 14;
constexpr QMargins shadowRoom(12, 6, 12, 13);
constexpr const char* hasRow = "window-row";
bool slimInFlat = false;

bool isFixed(const QWidget& window)
{
    return window.minimumSize() == window.maximumSize();
}

void widen(QWidget& window, const QMargins& by)
{
    const bool fixed = isFixed(window);
    window.setContentsMargins(window.contentsMargins() + by);
    if (fixed)
        window.setFixedSize(window.size().grownBy(by));
}

void drawTopFace(QPainter& painter, const QRect& rect, const TopFace& look)
{
    const Skin::Scope hardware;
    const Skin& skin = Skin::current();
    if (skin.has(u"frames/" + look.picture + u".png"))
        return void(skin.drawFrame(painter, rect, look.picture));
    painter.drawPixmap(rect.topLeft(), keptPicture(QStringLiteral("top face %1").arg(look.edge.cacheKey()), rect.size(), painter.device()->devicePixelRatioF(), [&](QPainter& on, const QRectF& area) {
        on.setRenderHints(QPainter::Antialiasing | QPainter::SmoothPixmapTransform);
        qreal grey = 0.35;
        if (look.edge.isNull()) {
            on.drawTiledPixmap(area, skin.surface(QStringLiteral("housing")));
        } else {
            const QImage metal = look.edge.scaled(24, 1, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
            grey = metal.scaled(1, 1, Qt::IgnoreAspectRatio, Qt::SmoothTransformation).pixelColor(0, 0).lightnessF();
            on.drawImage(area, metal);
            on.setCompositionMode(QPainter::CompositionMode_Overlay);
            on.setOpacity(0.5);
            on.drawTiledPixmap(area, skin.material(QStringLiteral("steel-worn")));
            on.setOpacity(1);
            on.setCompositionMode(QPainter::CompositionMode_SourceOver);
        }
        // Turned from the light, darker to the back, and dark enough for the pale keys on it.
        const qreal shade = std::clamp(1 - 0.33 / std::max(grey, 0.01), 0.1, 0.7);
        QLinearGradient light(area.topLeft(), area.bottomLeft());
        light.setColorAt(0, QColor::fromRgbF(0, 0, 0, float(shade + 0.2)));
        light.setColorAt(1, QColor::fromRgbF(0, 0, 0, float(shade)));
        on.fillRect(area, light);
        on.fillRect(QRectF(area.left(), area.bottom() - 2, area.width(), 1), QColor(255, 255, 255, 36));
        on.fillRect(QRectF(area.left(), area.bottom() - 1, area.width(), 1), QColor(255, 255, 255, 120));
        // The sides run together to the back.
        const qreal in = std::min(area.height() * 0.6, 14.);
        on.setPen(Qt::NoPen);
        on.setBrush(Qt::black);
        on.setCompositionMode(QPainter::CompositionMode_DestinationOut);
        on.drawPolygon(QPolygonF({area.topLeft(), area.topLeft() + QPointF(in, 0), area.bottomLeft()}));
        on.drawPolygon(QPolygonF({area.topRight(), area.topRight() - QPointF(in, 0), area.bottomRight()}));
    }));
}

QHBoxLayout* firstRow(const QWidget& view)
{
    QLayout* layout = view.layout();
    const auto* grid = qobject_cast<QGridLayout*>(layout);
    QLayoutItem* first = grid ? grid->itemAtPosition(0, 0) : layout ? layout->itemAt(0) : nullptr;
    if (first && first->widget() && layout->count() == 1)
        return firstRow(*first->widget());
    return first ? qobject_cast<QHBoxLayout*>(first->layout()) : nullptr;
}

class Row : public QObject {
public:
    Row(QWidget& view, WindowRow does)
        : QObject(&view), view_(view), does_(std::move(does)), name_(new NameLabel), keys_(new QWidget)
    {
        QFont small = name_->font();
        small.setPixelSize(theme().metric(QStringLiteral("font.size.sm")));
        small.setWeight(QFont::DemiBold);
        name_->setFont(small);
        auto* keys = new QHBoxLayout(keys_);
        keys->setContentsMargins({});
        keys->setSpacing(0);
        const auto key = [keys](const char* icon) {
            auto* button = new IconButton(QString::fromLatin1(icon));
            button->setFixedSize(stripHeight + 4, stripHeight);
            button->setFocusPolicy(Qt::NoFocus);
            keys->addWidget(button);
            return button;
        };
        pop_ = key("detach"), minimise_ = key("minimize"), maximise_ = key("maximize");
        connect(pop_, &IconButton::clicked, this, [this] { does_.pop(); });
        connect(minimise_, &IconButton::clicked, this, [this] { frame_->showMinimized(); });
        connect(maximise_, &IconButton::clicked, this, [this] { frame_->isMaximized() ? frame_->showNormal() : frame_->showMaximized(); });
        connect(key("close"), &IconButton::clicked, this, [this] { frame_->close(); });
        view.installEventFilter(this);
        refresh();
    }

private:
    // A view that is built on its first show has no rows before that.
    void build()
    {
        if (area_ || (!does_.ownStrip && (!view_.layout() || !view_.layout()->count())))
            return;
        auto* row = new QHBoxLayout;
        row->setSpacing(theme().metric(QStringLiteral("space.3")));
        if (QHBoxLayout* tools = does_.ownStrip ? nullptr : firstRow(view_)) {
            area_ = tools->parentWidget();
            if (auto* grid = qobject_cast<QGridLayout*>(area_->layout())) {
                int at[4];
                grid->getItemPosition(grid->indexOf(tools), &at[0], &at[1], &at[2], &at[3]);
                grid->takeAt(grid->indexOf(tools));
                grid->addLayout(row, at[0], at[1], at[2], at[3]);
            } else {
                auto* column = static_cast<QBoxLayout*>(area_->layout());
                column->takeAt(0);
                column->insertLayout(0, row);
            }
            if (does_.top)
                row->setContentsMargins(stripHeight, 0, stripHeight, 0);
            row->addWidget(name_);
            row->addLayout(tools, 1);
            shared_ = row;
        } else {
            area_ = new QWidget(&view_);
            area_->setLayout(row);
            row->setContentsMargins(stripHeight, 0, does_.top ? stripHeight : theme().metric(QStringLiteral("space.1")), 0);
            row->addWidget(name_);
            row->addStretch();
        }
        row->addWidget(keys_);
        if (area_ != &view_)
            area_->installEventFilter(this);
    }

    void refresh()
    {
        build();
        if (!area_)
            return;
        QWidget* frame = &view_;
        while (!frame->isWindow() && !qobject_cast<QMdiSubWindow*>(frame))
            frame = frame->parentWidget();
        // In a zone, which has its own tabs, or a window that was given to another.
        if (frame != &view_ && (does_.ownStrip || qobject_cast<QMainWindow*>(frame)))
            frame = nullptr;
        if (frame != frame_) {
            if (frame_ && frame_ != &view_)
                frame_->removeEventFilter(this);
            if ((frame_ = frame) && frame != &view_)
                frame->installEventFilter(this);
        }
        if (!shared_ && std::exchange(hasStrip_, bool(frame)) != bool(frame)) {
            area_->setVisible(frame);
            widen(view_, QMargins(0, frame ? stripHeight : -stripHeight, 0, 0));
        }
        if (!shared_) {
            const QRect inside = view_.contentsRect();
            area_->setGeometry(inside.x(), inside.y() - stripHeight, inside.width(), stripHeight);
            area_->raise();
        }
        name_->setVisible(frame);
        keys_->setVisible(frame);
        if (!frame)
            return;
        const bool docked = qobject_cast<QMdiSubWindow*>(frame);
        name_->setText(frame->windowTitle());
        pop_->setVisible(bool(does_.pop));
        pop_->setPicture(docked ? QString() : QStringLiteral("dock"));
        pop_->setHint(docked ? QObject::tr("Detach") : QObject::tr("Dock"));
        minimise_->setVisible(docked || frame->windowFlags() & Qt::WindowMinimizeButtonHint);
        maximise_->setVisible(!isFixed(*frame));
        maximise_->setPicture(frame->isMaximized() ? QStringLiteral("restore") : QString());
        maximise_->setHint(frame->isMaximized() ? QObject::tr("Restore size") : QObject::tr("Maximize"));
    }

    QRect bar() const { return shared_ ? QRect(0, 0, area_->width(), shared_->geometry().bottom() + 1) : area_->rect(); }

    bool eventFilter(QObject* watched, QEvent* event) override
    {
        const QEvent::Type type = event->type();
        if (watched == &view_ && type == QEvent::LayoutRequest && !area_)
            refresh();
        if ((watched == &view_ || watched == frame_)
            && (type == QEvent::Show || type == QEvent::Resize || type == QEvent::WindowStateChange || type == QEvent::WindowTitleChange))
            refresh();
        if (watched != area_ || !frame_)
            return false;
        if (type == QEvent::Paint && does_.top) {
            QPainter painter(area_);
            drawTopFace(painter, bar(), does_.top());
        }
        if (type != QEvent::MouseButtonPress && type != QEvent::MouseMove && type != QEvent::MouseButtonRelease && type != QEvent::MouseButtonDblClick)
            return false;
        return drag(static_cast<const QMouseEvent&>(*event));
    }

    bool drag(const QMouseEvent& mouse)
    {
        auto* docked = qobject_cast<QMdiSubWindow*>(frame_.data());
        const QPoint at = mouse.globalPosition().toPoint();
        if (mouse.type() == QEvent::MouseMove) {
            if (!grabbed_)
                return false;
            if (!moving_ && (at - *grabbed_).manhattanLength() < QApplication::startDragDistance())
                return true;
            if (!docked) {
                // Only a real drag goes to the window manager, which would keep a double-click's second press for itself.
                grabbed_.reset();
                frame_->windowHandle()->startSystemMove();
                return true;
            }
            // Moving the backing store for every position stalls high-rate mice.
            if (!std::exchange(moving_, true) || to_ == docked->pos())
                QTimer::singleShot(0, docked, [this, docked] {
                    if (moving_)
                        docked->move(to_);
                });
            to_ = from_ + at - *grabbed_;
            return true;
        }
        if (mouse.button() != Qt::LeftButton)
            return false;
        if (mouse.type() == QEvent::MouseButtonRelease) {
            const bool held = grabbed_.has_value();
            grabbed_.reset();
            if (std::exchange(moving_, false) && does_.dropped) {
                docked->move(to_);
                does_.dropped(at);
            }
            return held;
        }
        if (!bar().contains(mouse.position().toPoint()))
            return false;
        if (docked)
            docked->mdiArea()->setActiveSubWindow(docked);
        if (mouse.type() == QEvent::MouseButtonDblClick) {
            if (maximise_->isVisible())
                maximise_->click();
        } else if (!docked || (!does_.top && !docked->isMaximized())) {
            grabbed_ = at;
            from_ = frame_->pos();
        }
        return true;
    }

    QWidget& view_;
    const WindowRow does_;
    QPointer<QWidget> area_, frame_;
    QHBoxLayout* shared_ = nullptr; // with the view's tools
    NameLabel* name_;
    QWidget* keys_;
    IconButton *pop_, *minimise_, *maximise_;
    std::optional<QPoint> grabbed_;
    QPoint from_, to_;
    bool moving_ = false, hasStrip_ = false;
};

class Grip : public QSizeGrip {
public:
    Grip(QWidget& window, bool left) : QSizeGrip(&window), left(left) { resize(gripSide, gripSide); }
    const bool left;

protected:
    void paintEvent(QPaintEvent*) override
    {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        if (left) {
            painter.translate(width(), 0);
            painter.scale(-1, 1);
        }
        const qreal edge = gripSide - 2.5;
        for (const auto& [shift, ink] : {std::pair(1., QColor(0, 0, 0, 150)), {0., QColor(255, 255, 255, 110)}}) {
            painter.setPen(QPen(ink, 1));
            for (const int out : {3, 6, 9})
                painter.drawLine(QPointF(edge - out, edge + shift), QPointF(edge, edge - out + shift));
        }
    }
};

int barHeight()
{
    return theme().metric(QStringLiteral("layout.titleBarHeight"));
}

// The nameplate and the keys, drawn and hit as the style's own title bar.
class NameBar : public QWidget {
public:
    explicit NameBar(QWidget& window) : QWidget(&window)
    {
        setProperty("rim", QStringLiteral("bar"));
        setMouseTracking(true);
    }

protected:
    void paintEvent(QPaintEvent*) override
    {
        QPainter painter(this);
        const QStyleOptionTitleBar bar = option();
        style()->drawComplexControl(QStyle::CC_TitleBar, &bar, &painter, this);
    }
    void mousePressEvent(QMouseEvent* event) override
    {
        if (event->button() != Qt::LeftButton)
            return event->ignore();
        pressed_ = keyAt(event->position().toPoint());
        if (!pressed_)
            grabbed_ = event->position().toPoint();
        update();
    }
    void mouseMoveEvent(QMouseEvent* event) override
    {
        // Only a real drag goes to the window manager, which would keep a double-click's second press for itself.
        if (grabbed_ && (event->position().toPoint() - *grabbed_).manhattanLength() >= QApplication::startDragDistance()) {
            grabbed_.reset();
            window()->windowHandle()->startSystemMove();
        }
        if (const QStyle::SubControl over = keyAt(event->position().toPoint()); over != hovered_) {
            hovered_ = over;
            update();
        }
    }
    void mouseReleaseEvent(QMouseEvent* event) override
    {
        grabbed_.reset();
        const QStyle::SubControl key = std::exchange(pressed_, QStyle::SC_None);
        update();
        if (event->button() != Qt::LeftButton || !key || key != keyAt(event->position().toPoint()))
            return;
        QWidget* window = this->window();
        switch (key) {
        case QStyle::SC_TitleBarCloseButton: window->close(); break;
        case QStyle::SC_TitleBarMinButton: window->showMinimized(); break;
        case QStyle::SC_TitleBarMaxButton: window->showMaximized(); break;
        default: window->showNormal();
        }
    }
    void mouseDoubleClickEvent(QMouseEvent* event) override
    {
        if (keyAt(event->position().toPoint()))
            return mousePressEvent(event);
        if (event->button() == Qt::LeftButton && window()->windowFlags() & Qt::WindowMaximizeButtonHint)
            window()->isMaximized() ? window()->showNormal() : window()->showMaximized();
    }
    void leaveEvent(QEvent*) override
    {
        hovered_ = QStyle::SC_None;
        update();
    }

private:
    QStyleOptionTitleBar option() const
    {
        QStyleOptionTitleBar bar;
        bar.initFrom(this);
        bar.state.setFlag(QStyle::State_Active, window()->isActiveWindow());
        bar.state.setFlag(QStyle::State_Sunken, pressed_);
        bar.text = window()->windowTitle();
        bar.subControls = QStyle::SC_TitleBarLabel | QStyle::SC_TitleBarMinButton | QStyle::SC_TitleBarMaxButton | QStyle::SC_TitleBarNormalButton | QStyle::SC_TitleBarCloseButton;
        bar.activeSubControls = pressed_ ? pressed_ : hovered_;
        bar.titleBarFlags = window()->windowFlags() | Qt::WindowTitleHint | Qt::WindowSystemMenuHint;
        bar.titleBarState = int(window()->windowState());
        return bar;
    }
    QStyle::SubControl keyAt(QPoint at) const
    {
        const QStyleOptionTitleBar bar = option();
        const QStyle::SubControl hit = style()->hitTestComplexControl(QStyle::CC_TitleBar, &bar, at, this);
        return hit == QStyle::SC_TitleBarLabel || !(bar.subControls & hit) ? QStyle::SC_None : hit;
    }

    std::optional<QPoint> grabbed_;
    QStyle::SubControl pressed_ = QStyle::SC_None, hovered_ = QStyle::SC_None;
};

// One side of the window to resize it by, its ends taking the corners. It shows nothing of its own.
class Side : public QWidget {
public:
    Side(QWidget& window, Qt::Edge edge) : QWidget(&window), edge_(edge)
    {
        setProperty("rim", QStringLiteral("side"));
        setMouseTracking(true);
    }
    Qt::Edge edge() const { return edge_; }

protected:
    void mouseMoveEvent(QMouseEvent* event) override
    {
        const Qt::Edges edges = edgesAt(event->position().toPoint());
        const bool falling = edges == (Qt::TopEdge | Qt::LeftEdge) || edges == (Qt::BottomEdge | Qt::RightEdge);
        setCursor(edges == edge_ ? upright() ? Qt::SizeHorCursor : Qt::SizeVerCursor : falling ? Qt::SizeFDiagCursor : Qt::SizeBDiagCursor);
    }
    void mousePressEvent(QMouseEvent* event) override
    {
        if (event->button() == Qt::LeftButton)
            window()->windowHandle()->startSystemResize(edgesAt(event->position().toPoint()));
    }

private:
    bool upright() const { return edge_ == Qt::LeftEdge || edge_ == Qt::RightEdge; }
    Qt::Edges edgesAt(QPoint at) const
    {
        const int along = upright() ? at.y() : at.x(), length = upright() ? height() : width();
        Qt::Edges edges = edge_;
        if (along < cornerReach)
            edges |= upright() ? Qt::TopEdge : Qt::LeftEdge;
        else if (along >= length - cornerReach)
            edges |= upright() ? Qt::BottomEdge : Qt::RightEdge;
        return edges;
    }

    const Qt::Edge edge_;
};

QList<QWidget*> handles(const QWidget& window)
{
    QList<QWidget*> found;
    for (QWidget* child : window.findChildren<QWidget*>(Qt::FindDirectChildrenOnly))
        if (dynamic_cast<NameBar*>(child) || dynamic_cast<Side*>(child) || dynamic_cast<Grip*>(child))
            found.append(child);
    return found;
}

QMargins framedRim(const QString& kind)
{
    if (slimWindows())
        return kind == u"device" ? shadowRoom : QMargins(4, 1, 4, 4);
    QMargins sides = Skin::current().rim(kind);
    sides.setTop(barHeight());
    return sides;
}

void place(QWidget& window)
{
    const QMargins sides = window.property("rimmed").value<QMargins>();
    const bool fixed = isFixed(window) || window.isMaximized();
    const int w = window.width(), h = window.height();
    for (QWidget* child : handles(window)) {
        if (const auto* side = dynamic_cast<Side*>(child)) {
            const bool right = side->edge() == Qt::RightEdge, bottom = side->edge() == Qt::BottomEdge;
            child->setGeometry(side->edge() == Qt::TopEdge ? QRect(0, 0, w, slimWindows() ? std::max(4, sides.top()) : 4) : bottom ? QRect(0, h - sides.bottom(), w, sides.bottom())
                                                                                       : QRect(right ? w - sides.right() : 0, sides.top(), right ? sides.right() : sides.left(), h - sides.top()));
            child->setVisible(!fixed);
            child->raise();
        } else if (dynamic_cast<Grip*>(child)) {
            continue;
        } else {
            child->setGeometry(0, 0, w, sides.top());
            child->show();
        }
    }
    if (slimWindows() && !handles(window).isEmpty())
        placeGrips(window, sides);
}

// Fits the rim to what the window is now: on its own, inside another, or over the whole screen.
void fit(QWidget& window)
{
    const QString kind = window.property("rim").toString();
    const QMargins had = window.property("rimmed").value<QMargins>();
    const bool slim = slimWindows();
    const bool alone = window.isWindow() && kind != u"main" && kind != u"dock";
    QMargins sides = alone ? framedRim(kind) : slim ? QMargins() : Skin::current().rim(kind);
    if (window.isFullScreen() || (slim && window.isMaximized()) || (kind == u"floating" && !alone))
        sides = {};
    if (alone && !(window.windowFlags() & Qt::FramelessWindowHint)) {
        // setWindowFlags would hide a window that is just being shown.
        window.overrideWindowFlags(window.windowFlags() | Qt::FramelessWindowHint);
        if (QWindow* handle = window.windowHandle())
            handle->setFlag(Qt::FramelessWindowHint);
    }
    if (const bool framed = alone && !window.isFullScreen(); framed == handles(window).isEmpty()) {
        qDeleteAll(handles(window));
        if (framed) {
            if (!slim)
                new NameBar(window);
            for (const Qt::Edge edge : {Qt::LeftEdge, Qt::RightEdge, Qt::BottomEdge, Qt::TopEdge})
                new Side(window, edge);
        }
    }
    if (sides != had) {
        window.setProperty("rimmed", QVariant::fromValue(sides));
        widen(window, sides - had);
    }
    place(window);
}

class Housing : public QObject {
    bool eventFilter(QObject* watched, QEvent* event) override
    {
        auto* window = static_cast<QWidget*>(watched);
        const QString kind = window->property("rim").toString();
        switch (event->type()) {
        // Most widgets are windows until they get their parent, and the style may have met this one before that.
        case QEvent::Show:
            if (const QWidget* owner = window->parentWidget(); slimWindows() && kind == u"floating" && owner && window->isWindow() && !window->testAttribute(Qt::WA_Moved)) {
                const QRect screen = window->screen()->availableGeometry();
                QRect at(QPoint(), window->size());
                at.moveCenter(owner->window()->geometry().center());
                window->move(std::max(screen.left(), std::min(at.left(), screen.right() + 1 - at.width())), std::max(screen.top(), std::min(at.top(), screen.bottom() + 1 - at.height())));
            }
            [[fallthrough]];
        case QEvent::ParentChange:
        case QEvent::WindowStateChange: fit(*window); break;
        case QEvent::Resize:
            if (const auto* dock = qobject_cast<QDockWidget*>(window); dock && dock->widget()) {
                // In a dock squeezed below its content's minimum the rim gives way.
                const QMargins full = Skin::current().rim(kind);
                const int spare = window->width() - dock->widget()->minimumSizeHint().expandedTo(dock->widget()->minimumSize()).width();
                const int side = std::clamp(spare / 2, 0, full.left());
                window->setContentsMargins(side, full.top(), side, full.bottom());
            }
            place(*window);
            break;
        case QEvent::WindowTitleChange:
        case QEvent::WindowActivate:
        case QEvent::WindowDeactivate:
            for (QWidget* handle : handles(*window))
                handle->update();
            break;
        case QEvent::Paint: {
            QPainter painter(window);
            const QMargins sides = window->property("rimmed").value<QMargins>();
            if (slimWindows()) {
                const QRect inside = window->rect().marginsRemoved(sides);
                if (kind == u"device") {
                    const Skin::Scope hardware;
                    drawContactShadow(painter, inside.adjusted(0, stripHeight / 2, 0, 0), 7, 3, true);
                    painter.fillRect(inside.adjusted(0, stripHeight, 0, 0), window->palette().window());
                } else if (!sides.isNull()) {
                    painter.setPen(theme().color(QStringLiteral("color.border.strong")));
                    painter.drawRect(window->rect().adjusted(0, 0, -1, -1));
                }
            } else if (kind == u"main")
                Skin::current().drawRim(painter, window->rect());
            else if (!sides.isNull())
                drawHousing(painter, window->rect(), window->rect().marginsRemoved(sides));
            break;
        }
        default: break;
        }
        return false;
    }
};

} // namespace

bool slimWindows()
{
    return (slimInFlat || Skin::current().photographed()) && !Skin::current().chrome();
}

void useSlimWindows()
{
    slimInFlat = true;
}

void addWindowRow(QWidget& view, WindowRow row)
{
    view.setProperty(hasRow, true);
    new Row(view, std::move(row));
}

void placeGrips(QWidget& window, const QMargins& sides)
{
    for (const bool left : {true, false}) {
        Grip* grip = nullptr;
        for (QWidget* child : handles(window))
            if (auto* there = dynamic_cast<Grip*>(child); there && there->left == left)
                grip = there;
        if (!grip)
            grip = new Grip(window, left);
        grip->move(left ? sides.left() : window.width() - sides.right() - gripSide, window.height() - sides.bottom() - gripSide);
        grip->setVisible(!isFixed(window) && !window.isMaximized() && !window.isMinimized());
        grip->raise();
    }
}

void setRim(QWidget& window, const QString& kind, std::function<TopFace()> top)
{
    const bool slim = slimWindows();
    if (slim && kind == u"main") // which the style would take for a floating one
        window.setProperty("rim", kind);
    // A dialog keeps the window manager's frame, as in Flat.
    if (window.property("rim").isValid() || (slim ? kind == u"dock" || qobject_cast<QDialog*>(&window) : Skin::current().rim(kind).isNull()))
        return;
    if (slim && top)
        window.setAttribute(Qt::WA_TranslucentBackground); // for its shadow
    if (slim && !window.property(hasRow).isValid())
        addWindowRow(window, {.pop = {}, .dropped = {}, .top = std::move(top), .ownStrip = true});
    static Housing housing;
    window.setProperty("rim", kind);
    window.installEventFilter(&housing);
    fit(window);
}

QSize framedSize(const QSize& inside, const QString& kind)
{
    return !slimWindows() && Skin::current().rim(kind).isNull() ? inside : inside.grownBy(framedRim(kind));
}

void drawWindowTop(QPainter& painter, const QRect& window, const QRect& bar, const QRect& opening)
{
    painter.save();
    painter.setClipRect(bar, Qt::IntersectClip);
    drawHousing(painter, window, opening);
    painter.restore();
}

void drawWindowName(QPainter& painter, const QRect& room, const QString& title, bool active, bool centred)
{
    if (title.isEmpty() || room.width() < 24)
        return;
    QFont font = painter.font();
    font.setPixelSize(theme().metric(QStringLiteral("font.size.md")));
    font.setWeight(QFont::Bold);
    font.setCapitalization(QFont::AllUppercase);
    font.setLetterSpacing(QFont::PercentageSpacing, 104);
    painter.setFont(font);
    QRect plate(room.left(), room.top(), std::min(room.width(), painter.fontMetrics().horizontalAdvance(title) + 24), room.height());
    if (centred)
        plate.moveLeft(std::max(room.left(), std::min(room.right() + 1 - plate.width(), painter.window().center().x() - plate.width() / 2)));
    drawNameplate(painter, plate, title);
    if (!active) // out of the light
        painter.fillRect(plate.adjusted(1, 1, -1, -1), QColor(0, 0, 0, 70));
}
