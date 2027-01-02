#include "style.h"

#include "iconbutton.h"
#include "theme.h"
#include "theme/modulewindow.h"
#include "theme/sheetmetal.h"
#include "theme/skin.h"
#include "theme/solids.h"

#include <QAbstractSpinBox>
#include <QApplication>
#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDockWidget>
#include <QRegularExpression>
#include <QHash>
#include <QPainter>
#include <QStyleFactory>
#include <QStyleOption>
#include <QtMath>
#include <QAbstractItemView>
#include <QAbstractScrollArea>
#include <QComboBox>
#include <QCoreApplication>
#include <QFileDialog>
#include <QFileIconProvider>
#include <QFormLayout>
#include <QGridLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMdiSubWindow>
#include <QMenu>
#include <QToolBar>
#include <QToolButton>
#include <QWidgetAction>

#include <algorithm>
#include <tuple>

namespace {

QColor color(const char* key)
{
    static QHash<const char*, QColor> cache;
    const auto cached = cache.constFind(key);
    return cached != cache.cend() ? *cached : *cache.insert(key, theme().color(QStringLiteral("color.") + QLatin1StringView(key)));
}

int metric(const char* key)
{
    static QHash<const char*, int> cache;
    const auto cached = cache.constFind(key);
    return cached != cache.cend() ? *cached : *cache.insert(key, theme().metric(QLatin1StringView(key)));
}

void roundedRect(QPainter& painter, const QRectF& rect, const QColor& fill, const QColor& border = {})
{
    const qreal radius = metric("radius.md");
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(border.isValid() ? QPen(border, 1) : Qt::NoPen);
    painter.setBrush(fill);
    painter.drawRoundedRect(border.isValid() ? rect.adjusted(0.5, 0.5, -0.5, -0.5) : rect, radius, radius);
    painter.restore();
}

// A place to type in.
void field(QPainter& painter, const QRectF& rect, bool focused)
{
    if (!drawSlot(painter, rect))
        roundedRect(painter, rect, color("bg.inset"), color(focused ? "border.focus" : "border.default"));
    else if (focused)
        roundedRect(painter, rect, Qt::transparent, color("border.focus"));
}

void drawIcon(QPainter& painter, const char* name, const QRect& area, const QColor& tint)
{
    const int side = std::min({area.width(), area.height(), metric("icon.size.sm")});
    painter.drawPixmap(area.x() + (area.width() - side) / 2, area.y() + (area.height() - side) / 2,
                       tintedIcon(QString::fromLatin1(name), side, tint, painter.device()->devicePixelRatioF()));
}

// A bar across a window: its region's material, lit along the top edge and dark along the bottom one.
void strip(QPainter& painter, const QRect& rect, const QString& region, const QColor& flat)
{
    if (!Skin::current().fill(painter, rect, region)) {
        painter.fillRect(rect, flat);
        painter.fillRect(rect.x(), rect.bottom(), rect.width(), 1, color("border.subtle"));
        return;
    }
    painter.fillRect(rect.x(), rect.y(), rect.width(), 1, QColor(255, 255, 255, 45));
    painter.fillRect(rect.x(), rect.bottom(), rect.width(), 1, QColor(0, 0, 0, 150));
}

// Text on a material reads as cut into it.
void titleText(QPainter& painter, const QRect& rect, const QString& text, const QColor& ink)
{
    const QString fitted = painter.fontMetrics().elidedText(text, Qt::ElideRight, rect.width());
    if (Skin::current().real()) {
        painter.setPen(QColor(0, 0, 0, 200));
        painter.drawText(rect.translated(0, -1), Qt::AlignVCenter | Qt::AlignLeft, fitted);
    }
    painter.setPen(ink);
    painter.drawText(rect, Qt::AlignVCenter | Qt::AlignLeft, fitted);
}

// What a docked window's housing leaves open below its title.
QRect moduleOpening(const QRect& window)
{
    const int rim = Skin::current().layoutMetric(QStringLiteral("windowFrame"));
    return window.adjusted(rim, metric("layout.titleBarHeight"), -rim, -rim);
}

// The `part` of a docked window's housing, with the chassis it is mounted on around it.
void drawMounted(QPainter& painter, const QRect& window, const QRect& part, const QRect& opening)
{
    painter.save();
    painter.setClipRect(part, Qt::IntersectClip);
    Skin::current().fill(painter, part, QStringLiteral("desk"));
    drawContactShadow(painter, window.adjusted(2, 1, -3, -3), 1.5, 1);
    Skin::current().fill(painter, opening, QStringLiteral("housing")); // for content that leaves its ground to the window
    painter.restore();
    drawWindowTop(painter, window.adjusted(2, 1, -2, -2), part, opening);
}

void drawTitleBar(const QStyle& style, const QStyleOptionTitleBar& bar, QPainter& painter, const QWidget* widget)
{
    const bool active = bar.state & QStyle::State_Active;
    const auto* docked = qobject_cast<const QMdiSubWindow*>(widget);
    if (docked && slimWindows() && !docked->isMinimized())
        return;
    const bool real = !Skin::current().rim(QStringLiteral("floating")).isNull();
    if (!real)
        strip(painter, bar.rect, QStringLiteral("window"), color(active ? "chrome.titleActive" : "chrome.title"));
    else if (docked)
        drawMounted(painter, docked->rect(), bar.rect, docked->isMinimized() ? QRect() : moduleOpening(docked->rect()));

    const auto rectOf = [&](QStyle::SubControl sub) { return style.subControlRect(QStyle::CC_TitleBar, &bar, sub, widget); };
    if (bar.subControls & QStyle::SC_TitleBarSysMenu && bar.titleBarFlags & Qt::WindowSystemMenuHint) {
        painter.setOpacity(active ? 1 : 0.6);
        bar.icon.paint(&painter, rectOf(QStyle::SC_TitleBarSysMenu).adjusted(metric("space.1"), metric("space.1"), -metric("space.1"), -metric("space.1")));
        painter.setOpacity(1);
    }
    const QRect name = rectOf(QStyle::SC_TitleBarLabel).adjusted(metric("space.2"), 0, -metric("space.2"), 0);
    if (real) {
        drawWindowName(painter, QRect(name.x(), bar.rect.y() + 5, name.width(), bar.rect.height() - 8), bar.text, active, !docked);
    } else {
        QFont font = painter.font();
        font.setPixelSize(metric("font.size.md"));
        font.setWeight(QFont::DemiBold);
        painter.setFont(font);
        titleText(painter, name, bar.text, color(active ? "text.primary" : "text.secondary"));
    }

    const bool minimized = bar.titleBarState & Qt::WindowMinimized;
    const bool maximized = bar.titleBarState & Qt::WindowMaximized;
    const struct {
        QStyle::SubControl sub;
        bool shown;
        const char* icon;
    } buttons[] = {
        {QStyle::SC_TitleBarMinButton, bar.titleBarFlags & Qt::WindowMinimizeButtonHint && !minimized, "minimize"},
        {QStyle::SC_TitleBarNormalButton,
         (bar.titleBarFlags & Qt::WindowMinimizeButtonHint && minimized) || (bar.titleBarFlags & Qt::WindowMaximizeButtonHint && maximized),
         "restore"},
        {QStyle::SC_TitleBarMaxButton, bar.titleBarFlags & Qt::WindowMaximizeButtonHint && !maximized, "maximize"},
        {QStyle::SC_TitleBarCloseButton, bool(bar.titleBarFlags & Qt::WindowSystemMenuHint), "close"},
    };
    for (const auto& button : buttons) {
        if (!(bar.subControls & button.sub) || !button.shown)
            continue;
        const QRect area = rectOf(button.sub);
        const bool hovered = bar.activeSubControls & button.sub;
        const bool closing = button.sub == QStyle::SC_TitleBarCloseButton;
        const bool key = Skin::current().drawKey(painter, area, hovered && bar.state & QStyle::State_Sunken, hovered ? color(closing ? "record.default" : "surface.hover") : QColor());
        if (!key && hovered)
            roundedRect(painter, QRectF(area).adjusted(1, 1, -1, -1), color(closing ? "record.muted" : "surface.hover"));
        drawIcon(painter, button.icon, key ? area.adjusted(4, 4, -4, -4) : area,
                 color(key ? "text.primary" : hovered ? (closing ? "record.ready" : "icon.hover") : active ? "icon.default" : "icon.disabled"));
    }
}

bool primary(const QStyleOption* option)
{
    const auto* button = qstyleoption_cast<const QStyleOptionButton*>(option);
    return button && button->features & QStyleOptionButton::DefaultButton;
}

// A labelled check box is a setting and shows as a switch; one without a label picks a row and keeps its mark.
bool isSwitch(const QWidget* widget)
{
    const auto* box = qobject_cast<const QCheckBox*>(widget);
    return box && !box->text().isEmpty();
}

// The accent line under a latched button.
void latchLine(QPainter& painter, const QRect& rect)
{
    painter.fillRect(rect.adjusted(metric("space.1"), rect.height() - metric("space.1"), -metric("space.1"), 0), color("active.default"));
}

QIcon tintedIconOf(const char* name, const char* tint = "icon.default")
{
    return QIcon(tintedIcon(QString::fromLatin1(name), metric("icon.size.sm"), color(tint), 2));
}

void chevron(QPainter& painter, const QRectF& area, qreal degrees, const QColor& ink)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    painter.translate(area.center());
    painter.rotate(degrees);
    const qreal arm = std::min(area.width(), area.height()) / 5;
    painter.setPen(QPen(ink, 1.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    painter.drawPolyline(QPolygonF{{-arm / 2, -arm}, {arm / 2, 0}, {-arm / 2, arm}});
    painter.restore();
}

void checkMark(QPainter& painter, const QRectF& box, bool on, bool partial, bool hovered, bool enabled, bool round)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    const qreal side = std::min({box.width(), box.height(), qreal(metric("icon.size.sm")) - 2});
    const QRectF mark(box.center() - QPointF(side, side) / 2, QSizeF(side, side));
    const bool filled = on || partial;
    painter.setOpacity(enabled ? 1 : 0.4);
    if (round && Skin::current().drawPart(painter, mark, on ? QStringLiteral("lamp-amber-on") : QStringLiteral("lamp-amber-off"))) {
        painter.restore();
        return;
    }
    if (!round && Skin::current().drawKey(painter, mark, true, filled ? color("active.default") : hovered ? color("surface.hover") : QColor()) && !filled) {
        painter.restore();
        return;
    }
    const bool key = !round && Skin::current().real();
    painter.setPen(filled ? Qt::NoPen : QPen(color(hovered ? "border.strong" : "border.default"), 1));
    painter.setBrush(filled ? color(hovered ? "accent.hover" : "accent.default") : color("bg.inset"));
    const qreal radius = round ? side / 2 : metric("radius.sm");
    if (!key)
        painter.drawRoundedRect(filled ? mark : mark.adjusted(0.5, 0.5, -0.5, -0.5), radius, radius);
    painter.setPen(QPen(color("text.onAccent"), 1.6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    painter.setBrush(color("text.onAccent"));
    const QPointF c = mark.center();
    const qreal u = side / 14;
    if (round && on)
        painter.drawEllipse(c, 2.5 * u, 2.5 * u);
    else if (partial)
        painter.drawLine(c - QPointF(3.5 * u, 0), c + QPointF(3.5 * u, 0));
    else if (on)
        painter.drawPolyline(QPolygonF{c + QPointF(-3.5 * u, 0), c + QPointF(-1 * u, 2.5 * u), c + QPointF(3.5 * u, -3 * u)});
    painter.restore();
}

// The non-native file dialog takes its folder and file icons from the desktop theme, orange folders included.
class FileIcons : public QFileIconProvider {
public:
    QIcon icon(IconType type) const override { return tintedIconOf(type == File ? "sample" : type == Folder ? "folder" : "memory"); }
    QIcon icon(const QFileInfo& info) const override { return tintedIconOf(info.isDir() ? "folder" : "sample"); }
};

// A slider of brushed metal, brighter while it is held.
bool drawThumb(QPainter& painter, const QRectF& rect, bool lit)
{
    if (!drawNameplate(painter, rect, {}))
        return false;
    if (!lit)
        painter.fillRect(rect.adjusted(1, 1, -1, -1), QColor(0, 0, 0, 110));
    return true;
}

QRect scrollBarPart(const QStyleOptionSlider& bar, QStyle::SubControl sub)
{
    const bool horizontal = bar.orientation == Qt::Horizontal;
    const QRect area = bar.rect;
    const int length = horizontal ? area.width() : area.height();
    const int range = bar.maximum - bar.minimum;
    const int minimum = std::min(length, metric("layout.scrollBarSliderMin"));
    const int handle = range > 0 ? std::clamp(int(qint64(length) * bar.pageStep / (range + bar.pageStep)), minimum, length) : length;
    const int start = QStyle::sliderPositionFromValue(bar.minimum, bar.maximum, bar.sliderPosition, length - handle, bar.upsideDown);
    const auto span = [&](int from, int size) {
        return horizontal ? QRect(area.x() + from, area.y(), size, area.height()) : QRect(area.x(), area.y() + from, area.width(), size);
    };
    switch (sub) {
    case QStyle::SC_ScrollBarGroove: return area;
    case QStyle::SC_ScrollBarSlider: return span(start, handle);
    case QStyle::SC_ScrollBarSubPage: return span(0, start);
    case QStyle::SC_ScrollBarAddPage: return span(start + handle, length - start - handle);
    default: return {};
    }
}

} // namespace

Style::Style()
    : QProxyStyle(QStyleFactory::create(QStringLiteral("Fusion")))
{
}

void Style::polish(QWidget* widget)
{
    const Skin::Scope scope(*widget); // whoever made it, such as a click on the console that opens a dialog
    QProxyStyle::polish(widget);
    if (qobject_cast<QDockWidget*>(widget))
        setRim(*widget, QStringLiteral("dock"));
    else if (const Qt::WindowType type = widget->windowType(); widget->layout() && !(widget->windowFlags() & Qt::FramelessWindowHint)
             && (type == Qt::Window || type == Qt::Dialog || type == Qt::Tool))
        setRim(*widget, QStringLiteral("floating"));
    if (auto* form = qobject_cast<QFormLayout*>(widget->layout())) {
        form->setHorizontalSpacing(metric("space.6"));
        form->setVerticalSpacing(metric("space.4"));
        for (int row = 0; row < form->rowCount(); ++row) {
            if (QLayoutItem* label = form->itemAt(row, QFormLayout::LabelRole); label && qobject_cast<QLabel*>(label->widget())) {
                QPalette text = label->widget()->palette();
                text.setColor(QPalette::WindowText, color("text.secondary"));
                label->widget()->setPalette(text);
            }
            if (QLayoutItem* field = form->itemAt(row, QFormLayout::FieldRole);
                field && (qobject_cast<QLineEdit*>(field->widget()) || qobject_cast<QAbstractScrollArea*>(field->widget()))) {
                field->widget()->setMaximumWidth(metric("size.browserWidth"));
                if (qobject_cast<QAbstractScrollArea*>(field->widget()))
                    field->widget()->setMaximumHeight(6 * metric("control.height.md"));
            }
            // Pages fill their combo boxes after the first show, which is when the default policy sizes them.
            if (QLayoutItem* field = form->itemAt(row, QFormLayout::FieldRole); field && qobject_cast<QComboBox*>(field->widget()))
                static_cast<QComboBox*>(field->widget())->setSizeAdjustPolicy(QComboBox::AdjustToContents);
        }
    }
    if (auto* list = qobject_cast<QAbstractItemView*>(widget); list && list->viewport()->autoFillBackground() && !list->inherits("QComboBoxListView"))
        sheetmetal::dress(*list->viewport(), sheetmetal::Piece::Bed);
    if (auto* files = qobject_cast<QFileDialog*>(widget)) {
        static FileIcons icons;
        files->setIconProvider(&icons);
    }
    if (qobject_cast<QDialog*>(widget)) {
        QPalette surface = widget->palette();
        surface.setBrush(QPalette::Window, Skin::current().brush(QStringLiteral("dialog"), color("bg.raised")));
        widget->setPalette(surface);
        sheetmetal::dress(*widget, sheetmetal::Piece::Panel);
    } else if (widget->objectName() == u"qt_msgbox_label") {
        QFont title = widget->font();
        title.setPixelSize(metric("font.size.lg"));
        title.setWeight(QFont::DemiBold);
        widget->setFont(title);
    }
}

int Style::pixelMetric(PixelMetric metric, const QStyleOption* option, const QWidget* widget) const
{
    switch (metric) {
    case PM_TitleBarHeight:
        if (const auto* docked = qobject_cast<const QMdiSubWindow*>(widget); docked && slimWindows() && !docked->isMinimized())
            return pixelMetric(PM_MdiSubWindowFrameWidth, option, widget); // so that its edges stay to resize it by
        return ::metric("layout.titleBarHeight");
    case PM_MdiSubWindowFrameWidth: return Skin::current().layoutMetric(QStringLiteral("windowFrame"));
    case PM_ScrollBarExtent: return ::metric("layout.scrollBarExtent");
    case PM_ScrollBarSliderMin: return ::metric("layout.scrollBarSliderMin");
    case PM_ToolBarSeparatorExtent: return ::metric("space.5");
    case PM_ToolBarItemSpacing: return ::metric("space.1");
    case PM_ToolBarFrameWidth: return 0;
    case PM_ToolBarItemMargin: return ::metric("space.2");
    case PM_DockWidgetTitleMargin: return ::metric(slimWindows() ? "space.1" : "space.3");
    case PM_DockWidgetSeparatorExtent: return ::metric("layout.windowFrame");
    case PM_MenuPanelWidth: return 1;
    case PM_MenuHMargin:
    case PM_MenuVMargin: return ::metric("space.2");
    case PM_ToolTipLabelFrameWidth: return ::metric("space.3");
    case PM_IndicatorWidth:
    case PM_IndicatorHeight:
        if (isSwitch(widget))
            return ::metric("size.switchHeight") * (metric == PM_IndicatorWidth ? 2 : 1);
        return QProxyStyle::pixelMetric(metric, option, widget);
    default: return QProxyStyle::pixelMetric(metric, option, widget);
    }
}

int Style::styleHint(StyleHint hint, const QStyleOption* option, const QWidget* widget, QStyleHintReturn* returned) const
{
    switch (hint) {
    case SH_TitleBar_NoBorder: return 1;
    case SH_Workspace_FillSpaceOnMaximize: return slimWindows() || QProxyStyle::styleHint(hint, option, widget, returned); // else its buttons go in the menu bar too
    case SH_ScrollBar_MiddleClickAbsolutePosition:
    case SH_ScrollBar_LeftClickAbsolutePosition: return 1;
    case SH_ToolTipLabel_Opacity: return 255;
    case SH_DialogButtonLayout: return QDialogButtonBox::GnomeLayout;
    case SH_DialogButtonBox_ButtonsHaveIcons: return 0;
    case SH_FormLayoutFieldGrowthPolicy: return QFormLayout::ExpandingFieldsGrow;
    case SH_FormLayoutLabelAlignment: return Qt::AlignLeft | Qt::AlignVCenter;
    case SH_FormLayoutFormAlignment: return Qt::AlignLeft | Qt::AlignTop;
    case SH_FormLayoutWrapPolicy: return QFormLayout::DontWrapRows;
    case SH_ItemView_ShowDecorationSelected: return 1;
    default: return QProxyStyle::styleHint(hint, option, widget, returned);
    }
}

QRect Style::subControlRect(ComplexControl control, const QStyleOptionComplex* option, SubControl sub, const QWidget* widget) const
{
    if (control == CC_ScrollBar)
        if (const auto* bar = qstyleoption_cast<const QStyleOptionSlider*>(option))
            return scrollBarPart(*bar, sub);
    // The title bar is the frame's top rail.
    if (const auto* bar = qstyleoption_cast<const QStyleOptionTitleBar*>(option); control == CC_TitleBar && bar) {
        QStyleOptionTitleBar between = *bar;
        const int rim = Skin::current().rim(QStringLiteral("floating")).left();
        between.rect.adjust(rim, 0, -rim, 0);
        return QProxyStyle::subControlRect(control, &between, sub, widget);
    }
    const QRect rect = QProxyStyle::subControlRect(control, option, sub, widget);
    return control == CC_ComboBox && sub == SC_ComboBoxEditField && Skin::current().real() ? rect.adjusted(metric("space.2"), 0, 0, 0) : rect;
}

QSize Style::sizeFromContents(ContentsType type, const QStyleOption* option, const QSize& size, const QWidget* widget) const
{
    QSize result = QProxyStyle::sizeFromContents(type, option, size, widget);
    if (const auto* item = qstyleoption_cast<const QStyleOptionMenuItem*>(option);
        type == CT_MenuItem && item && item->menuItemType != QStyleOptionMenuItem::Separator)
        result.setHeight(metric("size.menuItem"));
    if (const auto* combo = qobject_cast<const QComboBox*>(widget); type == CT_ComboBox && combo) {
        if (Skin::current().real())
            result.rwidth() += metric("space.2"); // the key's edge
        // Its popup draws the items with drawMenuItem, in the menu font behind a check column; Qt sizes the popup from this.
        QFont font = QGuiApplication::font();
        font.setPixelSize(metric("font.size.md"));
        for (int i = 0; i < combo->count(); ++i)
            result.setWidth(std::max(result.width(), QFontMetrics(font).horizontalAdvance(combo->itemText(i)) + 2 * metric("space.4") +
                                                         metric("icon.size.sm") + metric("space.3") + 2 * pixelMetric(PM_DefaultFrameWidth, option, widget)));
    }
    return result;
}

QIcon Style::standardIcon(StandardPixmap icon, const QStyleOption* option, const QWidget* widget) const
{
    const auto tinted = [](const char* name) {
        return QIcon(tintedIcon(QString::fromLatin1(name), metric("icon.size.sm"), color("icon.default"), 2));
    };
    switch (icon) {
    case SP_TitleBarCloseButton:
    case SP_DockWidgetCloseButton: return tinted("close");
    case SP_TitleBarNormalButton: return tinted("detach");
    case SP_TitleBarMinButton: return tinted("minimize");
    case SP_TitleBarMaxButton: return tinted("maximize");
    case SP_MessageBoxQuestion: return tinted("help");
    case SP_MessageBoxInformation: return tinted("info");
    case SP_MessageBoxWarning:
    case SP_MessageBoxCritical: return tinted("warning");
    case SP_DirIcon:
    case SP_DirOpenIcon:
    case SP_DirClosedIcon:
    case SP_DirLinkIcon: return tinted("folder");
    case SP_FileIcon:
    case SP_FileLinkIcon: return tinted("sample");
    case SP_DriveHDIcon:
    case SP_ComputerIcon: return tinted("memory");
    case SP_ArrowBack: return tinted("previous");
    case SP_ArrowForward: return tinted("next");
    case SP_FileDialogToParent: return QIcon(tintedIcon(QStringLiteral("next"), metric("icon.size.sm"), color("icon.default"), 2).transformed(QTransform().rotate(-90)));
    case SP_FileDialogNewFolder: return tinted("add");
    case SP_FileDialogListView: return tinted("menu");
    case SP_FileDialogDetailedView: return tinted("properties");
    default: return QProxyStyle::standardIcon(icon, option, widget);
    }
}

void Style::drawPrimitive(PrimitiveElement element, const QStyleOption* option, QPainter* painter, const QWidget* widget) const
{
    const bool hovered = option->state & State_MouseOver && option->state & State_Enabled;
    const bool down = option->state & (State_Sunken | State_On);
    switch (element) {
    case PE_FrameWindow:
        if (Skin::current().real()) {
            drawMounted(*painter, option->rect, option->rect, moduleOpening(option->rect));
            return;
        }
        painter->setPen(color(option->state & State_Active ? "border.strong" : "border.default"));
        painter->setBrush(Qt::NoBrush);
        painter->drawRect(QRect(option->rect).adjusted(0, 0, -1, -1));
        return;
    case PE_FrameDockWidget:
    case PE_FrameStatusBarItem:
    case PE_FrameFocusRect: return;
    case PE_PanelStatusBar:
        if (!Skin::current().fill(*painter, option->rect, QStringLiteral("dialog")))
            painter->fillRect(option->rect, color("bg.panel"));
        painter->fillRect(option->rect.x(), option->rect.y(), option->rect.width(), 1, color("border.subtle"));
        return;
    case PE_IndicatorToolBarSeparator: {
        const QRect area = option->rect;
        const bool vertical = option->state & State_Horizontal;
        painter->fillRect(vertical ? QRect(area.center().x(), area.y() + metric("space.3"), 1, area.height() - 2 * metric("space.3"))
                                   : QRect(area.x() + metric("space.3"), area.center().y(), area.width() - 2 * metric("space.3"), 1),
                          color("border.default"));
        return;
    }
    case PE_IndicatorDockWidgetResizeHandle:
        if (Skin::current().fill(*painter, option->rect, QStringLiteral("desk"))) {
            drawRecess(*painter, option->rect); // the seam between two modules
            return;
        }
        painter->fillRect(option->rect, color("bg.base"));
        return;
    case PE_PanelTipLabel:
        if (drawPlate(*painter, option->rect, QStringLiteral("housing")))
            return;
        painter->fillRect(option->rect, color("bg.raised"));
        painter->setPen(color("border.strong"));
        painter->drawRect(QRect(option->rect).adjusted(0, 0, -1, -1));
        return;
    case PE_PanelMenu:
    case PE_FrameMenu:
        if (drawHousing(*painter, option->rect))
            return;
        painter->fillRect(option->rect, color("bg.raised"));
        painter->setPen(color("border.default"));
        painter->drawRect(QRect(option->rect).adjusted(0, 0, -1, -1));
        return;
    case PE_PanelLineEdit:
        if (const auto* frame = qstyleoption_cast<const QStyleOptionFrame*>(option); frame && frame->lineWidth > 0 && !(widget && widget->property("dressed").toBool()))
            field(*painter, option->rect, option->state & State_HasFocus);
        return;
    case PE_PanelButtonCommand:
    case PE_PanelButtonBevel:
        if (Skin::current().drawKey(*painter, QRect(option->rect).adjusted(1, 1, -1, -1), option->state & State_Sunken,
                                    option->state & State_On ? color("active.default") : hovered ? color("surface.hover") : QColor())) {
            if (primary(option))
                latchLine(*painter, option->rect);
            return;
        }
        if (!(option->state & State_Enabled)) {
            roundedRect(*painter, option->rect, Qt::transparent, color("border.subtle"));
            return;
        }
        roundedRect(*painter, option->rect, color(down ? "surface.pressed" : hovered ? "surface.hover" : "surface.default"),
                    color("border.default"));
        if (primary(option))
            latchLine(*painter, option->rect);
        return;
    case PE_IndicatorCheckBox:
    case PE_IndicatorItemViewItemCheck:
    case PE_IndicatorRadioButton:
        if (isSwitch(widget)) {
            painter->save();
            painter->setOpacity(option->state & State_Enabled ? 1 : 0.4);
            drawSwitch(*painter, option->rect, option->state & State_On, {}, {});
            painter->restore();
            return;
        }
        checkMark(*painter, option->rect, option->state & State_On, option->state & State_NoChange, hovered, option->state & State_Enabled,
                  element == PE_IndicatorRadioButton);
        return;
    case PE_Frame:
    case PE_FrameLineEdit:
        if (Skin::current().real()) {
            painter->fillRect(option->rect.x(), option->rect.y(), option->rect.width(), 1, QColor(0, 0, 0, 220));
            painter->fillRect(option->rect.x(), option->rect.y(), 1, option->rect.height(), QColor(0, 0, 0, 220));
            painter->fillRect(option->rect.x(), option->rect.bottom(), option->rect.width(), 1, QColor(255, 255, 255, 50));
            painter->fillRect(option->rect.right(), option->rect.y(), 1, option->rect.height(), QColor(255, 255, 255, 50));
            return;
        }
        painter->setPen(color("border.subtle"));
        painter->setBrush(Qt::NoBrush);
        painter->drawRect(QRect(option->rect).adjusted(0, 0, -1, -1));
        return;
    case PE_PanelItemViewRow:
        if (!drawListRow(*painter, option->rect, option->state & State_Selected, false))
            QProxyStyle::drawPrimitive(element, option, painter, widget);
        return;
    case PE_PanelItemViewItem:
        if (const auto* item = qstyleoption_cast<const QStyleOptionViewItem*>(option)) {
            const bool selected = option->state & State_Selected;
            const bool first = item->viewItemPosition == QStyleOptionViewItem::Beginning || item->viewItemPosition == QStyleOptionViewItem::OnlyOne
                || item->viewItemPosition == QStyleOptionViewItem::Invalid;
            if (!drawListRow(*painter, option->rect, selected, hovered) && (selected || hovered))
                painter->fillRect(option->rect, color(selected ? "selection.row" : "surface.hover"));
            if (selected && first && !Skin::current().real())
                painter->fillRect(option->rect.x(), option->rect.y(), metric("space.1"), option->rect.height(), color("accent.default"));
        }
        return;
    case PE_IndicatorBranch:
        if (option->state & State_Children)
            chevron(*painter, option->rect, option->state & State_Open ? 90 : 0, color("icon.default"));
        return;
    case PE_IndicatorHeaderArrow:
        if (const auto* header = qstyleoption_cast<const QStyleOptionHeader*>(option))
            chevron(*painter, option->rect, header->sortIndicator == QStyleOptionHeader::SortUp ? -90 : 90, color("text.muted"));
        return;
    case PE_FrameTabWidget:
        painter->fillRect(option->rect.x(), option->rect.y(), option->rect.width(), 1, color("border.subtle"));
        return;
    case PE_PanelButtonTool:
        if ((down || hovered || !(option->state & State_AutoRaise) || (widget && qobject_cast<const QDockWidget*>(widget->parentWidget())))
            && Skin::current().drawKey(*painter, option->rect, down, option->state & State_On ? color("active.muted") : hovered ? color("surface.hover") : QColor())) {
            if (option->state & State_On)
                latchLine(*painter, option->rect);
            return;
        }
        if (down || hovered)
            roundedRect(*painter, option->rect, color(option->state & State_Sunken ? "surface.pressed" : "surface.hover"));
        if (option->state & State_On)
            latchLine(*painter, option->rect);
        return;
    default: QProxyStyle::drawPrimitive(element, option, painter, widget);
    }
}

void Style::drawControl(ControlElement element, const QStyleOption* option, QPainter* painter, const QWidget* widget) const
{
    switch (element) {
    case CE_ToolBar:
        if (!drawHousing(*painter, option->rect)) {
            strip(*painter, option->rect, QStringLiteral("transport"), color("bg.panel"));
            return;
        }
        // Displays side by side stand behind one pane.
        for (const QWidget* one : widget ? widget->findChildren<QWidget*>(Qt::FindDirectChildrenOnly) : QList<QWidget*>())
            if (const QRect window = sharedDisplay(*one); one->isVisible() && one->property("display").toBool() && window.left() == 0)
                drawDisplay(*painter, window.translated(one->pos()));
        return;
    case CE_MenuBarEmptyArea:
        if (!Skin::current().fill(*painter, option->rect, QStringLiteral("housing")))
            painter->fillRect(option->rect, color("bg.panel"));
        return;
    case CE_MenuItem:
        if (const auto* item = qstyleoption_cast<const QStyleOptionMenuItem*>(option)) {
            if (!Skin::current().real()) // there the sheet under all of them shows
                painter->fillRect(option->rect, color("bg.raised"));
            if (item->menuItemType == QStyleOptionMenuItem::Separator) {
                if (Skin::current().real())
                    painter->fillRect(option->rect.x() + metric("space.4"), option->rect.center().y() - 1, option->rect.width() - 2 * metric("space.4"), 1, Qt::black);
                painter->fillRect(option->rect.x() + metric("space.4"), option->rect.center().y(), option->rect.width() - 2 * metric("space.4"), 1,
                                  color("border.default"));
                return;
            }
            const qsizetype tab = item->text.indexOf(u'\t');
            drawMenuItem(*painter, option->rect, item->icon, item->text.left(tab).replace(QRegularExpression(QStringLiteral("&(.)")), QStringLiteral("\\1")), tab < 0 ? QString() : item->text.mid(tab + 1),
                         option->state & State_Selected, item->checkType != QStyleOptionMenuItem::NotCheckable && item->checked,
                         option->state & State_Enabled, item->menuItemType == QStyleOptionMenuItem::SubMenu);
        }
        return;
    case CE_MenuBarItem:
        if (const auto* item = qstyleoption_cast<const QStyleOptionMenuItem*>(option); item && Skin::current().fill(*painter, option->rect, QStringLiteral("housing"))) {
            const bool open = option->state & (State_Selected | State_Sunken) && option->state & State_Enabled;
            if (open)
                Skin::current().drawKey(*painter, QRect(option->rect).adjusted(2, 1, -2, -1), option->state & State_Sunken, color("active.default"));
            painter->setPen(open ? keyCapInk({}, true) : color(option->state & State_Enabled ? "text.primary" : "text.disabled"));
            const int flags = Qt::AlignCenter | (styleHint(SH_UnderlineShortcut, option, widget, nullptr) ? Qt::TextShowMnemonic : Qt::TextHideMnemonic);
            open ? painter->drawText(option->rect, flags, item->text) : drawEngravedText(*painter, option->rect, flags, item->text);
            return;
        }
        painter->fillRect(option->rect, color("bg.panel"));
        QProxyStyle::drawControl(element, option, painter, widget);
        return;
    case CE_DockWidgetTitle:
        if (const auto* dock = qstyleoption_cast<const QStyleOptionDockWidget*>(option)) {
            QRect bar = option->rect;
            if (widget)
                bar.setWidth(widget->width()); // Qt leaves the rim's width free beside it
            if (Skin::current().real() && widget) {
                drawWindowTop(*painter, widget->rect(), bar, widget->contentsRect().adjusted(0, bar.bottom() + 1, 0, 0));
                const QRect name = subElementRect(SE_DockWidgetTitleBarText, option, widget);
                drawWindowName(*painter, QRect(8, bar.y() + 4, name.right() - 12, bar.height() - 7), dock->title, true, false);
                return;
            }
            strip(*painter, bar, QStringLiteral("dock"), color("chrome.title"));
            QFont font = painter->font();
            font.setPixelSize(metric("font.size.md"));
            font.setWeight(QFont::DemiBold);
            painter->setFont(font);
            titleText(*painter, subElementRect(SE_DockWidgetTitleBarText, option, widget), dock->title, color("text.primary"));
        }
        return;
    case CE_ToolButtonLabel:
        // Fusion puts an icon and its text at the left of a button wider than both.
        if (const auto* button = qstyleoption_cast<const QStyleOptionToolButton*>(option); button && button->toolButtonStyle == Qt::ToolButtonTextBesideIcon) {
            QStyleOptionToolButton centred = *button;
            const int spare = button->rect.width() - sizeFromContents(CT_ToolButton, button, QSize(button->iconSize.width() + metric("space.3") + button->fontMetrics.horizontalAdvance(button->text), 0), widget).width();
            centred.rect.adjust(std::max(0, spare / 2), 0, 0, 0);
            QProxyStyle::drawControl(element, &centred, painter, widget);
            return;
        }
        QProxyStyle::drawControl(element, option, painter, widget);
        return;
    case CE_HeaderLabel:
        if (const auto* header = qstyleoption_cast<const QStyleOptionHeader*>(option); header && header->icon.isNull()) {
            painter->setFont(captionFont(painter->font()));
            painter->setPen(color("text.muted"));
            painter->drawText(header->rect.adjusted(metric("space.2"), 0, -metric("space.2"), 0), int(header->textAlignment) | Qt::AlignVCenter,
                              header->text);
            return;
        }
        QProxyStyle::drawControl(element, option, painter, widget);
        return;
    case CE_PushButtonLabel:
        if (const auto* button = qstyleoption_cast<const QStyleOptionButton*>(option); button && Skin::current().real()) {
            QStyleOptionButton printed = *button;
            if (button->state & State_On && button->state & State_Enabled)
                printed.palette.setColor(QPalette::ButtonText, keyCapInk({}, true));
            if (button->state & State_Sunken)
                printed.rect.translate(0, 1);
            QProxyStyle::drawControl(element, &printed, painter, widget);
            return;
        }
        QProxyStyle::drawControl(element, option, painter, widget);
        return;
    case CE_Splitter:
        if (Skin::current().fill(*painter, option->rect, QStringLiteral("housing"))) {
            drawRecess(*painter, option->rect);
            return;
        }
        QProxyStyle::drawControl(element, option, painter, widget);
        return;
    case CE_TabBarTabShape:
        if (Skin::current().drawKey(*painter, QRect(option->rect).adjusted(1, 2, -1, -1), false, option->state & State_Selected ? color("active.default") : option->state & State_MouseOver ? color("surface.hover") : QColor()))
            return;
        if (option->state & State_Selected)
            painter->fillRect(option->rect.x() + metric("space.2"), option->rect.bottom() - 1, option->rect.width() - 2 * metric("space.2"), 2,
                              color("accent.default"));
        return;
    case CE_TabBarTabLabel:
        if (const auto* tab = qstyleoption_cast<const QStyleOptionTab*>(option)) {
            QStyleOptionTab label = *tab;
            label.palette.setColor(QPalette::WindowText, Skin::current().real() ? keyCapInk({}, option->state & State_Selected)
                                                                                : color(option->state & State_Selected ? "text.primary" : "text.muted"));
            QProxyStyle::drawControl(element, &label, painter, widget);
        }
        return;
    case CE_HeaderSection:
        if (!Skin::current().fill(*painter, option->rect, QStringLiteral("dialog")))
            painter->fillRect(option->rect, color("bg.panel"));
        painter->fillRect(option->rect.right(), option->rect.y() + 4, 1, option->rect.height() - 8, color("border.subtle"));
        painter->fillRect(option->rect.x(), option->rect.bottom(), option->rect.width(), 1, color("border.default"));
        return;
    case CE_ProgressBarGroove:
        if (!Skin::current().drawFrame(*painter, option->rect, QStringLiteral("slot")))
            roundedRect(*painter, option->rect, color("bg.inset"));
        return;
    case CE_ProgressBarContents:
        // A bar without a range is busy and has no share to show, so all of it is lit dimly.
        if (const auto* bar = qstyleoption_cast<const QStyleOptionProgressBar*>(option)) {
            const bool busy = bar->maximum == bar->minimum;
            const double share = busy ? 1 : std::clamp(double(bar->progress - bar->minimum) / (bar->maximum - bar->minimum), 0.0, 1.0);
            if (Skin::current().real()) {
                painter->save();
                painter->setOpacity(busy ? 0.45 : 1);
                drawLedBar(*painter, bar->rect.adjusted(2, 2, -2, -2), share, 0, 2); // amber all along, this is no meter
                painter->restore();
                return;
            }
            const QRectF filled(bar->rect.x(), bar->rect.y(), bar->rect.width() * share, bar->rect.height());
            if (share > 0)
                roundedRect(*painter, filled, busy ? color("meter.green").darker(220) : color("meter.green"));
        }
        return;
    case CE_ProgressBarLabel:
        if (const auto* bar = qstyleoption_cast<const QStyleOptionProgressBar*>(option); bar && bar->textVisible && Skin::current().real()) {
            QRect window = painter->fontMetrics().boundingRect(bar->text).adjusted(-6, 0, 6, 0);
            window.moveCenter(bar->rect.center());
            painter->fillRect(window.intersected(bar->rect.adjusted(2, 2, -2, -2)), QColor(0x07, 0x07, 0x06));
            painter->setPen(color("text.primary"));
            painter->drawText(bar->rect, Qt::AlignCenter, bar->text);
            return;
        }
        QProxyStyle::drawControl(element, option, painter, widget);
        return;
    default: QProxyStyle::drawControl(element, option, painter, widget);
    }
}

void Style::drawComplexControl(ComplexControl control, const QStyleOptionComplex* option, QPainter* painter, const QWidget* widget) const
{
    switch (control) {
    case CC_TitleBar:
        if (const auto* bar = qstyleoption_cast<const QStyleOptionTitleBar*>(option)) {
            painter->save();
            drawTitleBar(*this, *bar, *painter, widget);
            painter->restore();
        }
        return;
    case CC_ScrollBar:
        if (const auto* bar = qstyleoption_cast<const QStyleOptionSlider*>(option)) {
            if (!drawSlot(*painter, bar->rect))
                painter->fillRect(bar->rect, color("bg.panel"));
            if (bar->maximum == bar->minimum)
                return;
            const bool lit = bar->activeSubControls & SC_ScrollBarSlider && bar->state & (State_MouseOver | State_Sunken);
            const int inset = std::max(2, metric("layout.scrollBarExtent") / 4);
            const QRectF handle = scrollBarPart(*bar, SC_ScrollBarSlider);
            if (!drawThumb(*painter, handle.adjusted(1, 1, -1, -1), lit))
                roundedRect(*painter, handle.adjusted(inset, inset, -inset, -inset), color(lit ? "border.strong" : "surface.active"));
            else if (const bool across = bar->orientation == Qt::Horizontal; (across ? handle.width() : handle.height()) > 30)
                for (const int at : {-3, 0, 3}) // ridges for the finger
                    painter->fillRect(across ? QRectF(handle.center().x() + at, handle.top() + 3, 1, handle.height() - 6)
                                             : QRectF(handle.left() + 3, handle.center().y() + at, handle.width() - 6, 1), QColor(0, 0, 0, 200));
        }
        return;
    case CC_ComboBox:
        if (const auto* box = qstyleoption_cast<const QStyleOptionComboBox*>(option)) {
            const bool hovered = box->state & State_MouseOver && box->state & State_Enabled;
            const bool open = box->state & State_On;
            if (!drawGlassDisplay(*painter, box->rect, open || hovered ? color("active.default") : QColor()))
                roundedRect(*painter, box->rect, color(open ? "surface.pressed" : hovered ? "surface.hover" : "surface.default"),
                            color(box->state & State_HasFocus ? "border.focus" : "border.default"));
            chevron(*painter, subControlRect(CC_ComboBox, box, SC_ComboBoxArrow, widget), 90,
                    color(box->state & State_Enabled ? "icon.default" : "icon.disabled"));
        }
        return;
    case CC_SpinBox:
        if (const auto* box = qstyleoption_cast<const QStyleOptionSpinBox*>(option)) {
            if (box->frame)
                field(*painter, box->rect, box->state & State_HasFocus);
            if (box->buttonSymbols == QAbstractSpinBox::NoButtons)
                return;
            for (const auto& [sub, enabled, degrees] : {std::tuple{SC_SpinBoxUp, bool(box->stepEnabled & QAbstractSpinBox::StepUpEnabled), -90},
                                                        std::tuple{SC_SpinBoxDown, bool(box->stepEnabled & QAbstractSpinBox::StepDownEnabled), 90}}) {
                const QRect area = subControlRect(CC_SpinBox, box, sub, widget);
                const bool over = box->activeSubControls & sub && box->state & State_MouseOver && enabled;
                if (!Skin::current().drawKey(*painter, area, over && box->state & State_Sunken, over ? color("surface.hover") : QColor()) && over)
                    roundedRect(*painter, QRectF(area).adjusted(1, 1, -1, -1), color("surface.hover"));
                chevron(*painter, area, degrees, color(enabled && box->state & State_Enabled ? "icon.default" : "icon.disabled"));
            }
        }
        return;
    case CC_ToolButton:
        if (const auto* button = qstyleoption_cast<const QStyleOptionToolButton*>(option); button && Skin::current().real() && widget && qobject_cast<const QToolBar*>(widget->parentWidget())) {
            QStyleOptionToolButton key = *button;
            key.state &= ~State_AutoRaise; // Qt leaves the panel out of a flat button at rest
            return QProxyStyle::drawComplexControl(control, &key, painter, widget);
        }
        return QProxyStyle::drawComplexControl(control, option, painter, widget);
    case CC_Slider:
        if (const auto* bar = qstyleoption_cast<const QStyleOptionSlider*>(option); bar && Skin::current().real()) {
            const bool across = bar->orientation == Qt::Horizontal;
            const QRectF area = bar->rect, handle = subControlRect(CC_Slider, bar, SC_SliderHandle, widget);
            const QRectF groove = across ? QRectF(area.left(), area.center().y() - 3, area.width(), 6) : QRectF(area.center().x() - 3, area.top(), 6, area.height());
            drawSlot(*painter, groove, 2);
            const QRectF lit = across ? QRectF(groove.topLeft(), QPointF(handle.center().x(), groove.bottom())) : QRectF(QPointF(groove.left(), handle.center().y()), groove.bottomRight());
            painter->fillRect(lit.adjusted(2, 2, -2, -2), color("active.default"));
            drawThumb(*painter, handle, true);
            painter->fillRect(across ? QRectF(handle.center().x() - 0.5, handle.top() + 4, 1, handle.height() - 8) : QRectF(handle.left() + 4, handle.center().y() - 0.5, handle.width() - 8, 1), QColor(0x14, 0x12, 0x10));
            return;
        }
        [[fallthrough]];
    default: QProxyStyle::drawComplexControl(control, option, painter, widget);
    }
}

static bool drawRealKnob(QPainter& painter, const QRectF& dial, double position, KnobState state)
{
    const Skin& skin = Skin::current();
    if (!skin.real())
        return false;
    const bool pictured = skin.has(QStringLiteral("parts/knob-house.png"));
    const double turn = (position - 0.5) * 270;
    painter.setOpacity(painter.opacity() * (state == KnobState::Disabled ? 0.45 : 1));
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(0, 0, 0, 70));
    for (const qreal out : {1.5, 0.5, -0.5})
        painter.drawEllipse(dial.adjusted(-out, -out, out, out).translated(dial.width() * 0.05, dial.width() * 0.09));
    skin.drawPart(painter, dial, QStringLiteral("knob-house-shadow"));
    if (!pictured)
        hardware::knob(painter, dial);
    skin.drawPart(painter, dial, QStringLiteral("knob-house"), turn);
    const double angle = qDegreesToRadians(turn - 90);
    const QPointF direction(std::cos(angle), std::sin(angle));
    const qreal radius = dial.width() / 2;
    // The cap's sheen turns with it and takes the eye from its pointer: a still machined face, and the pointer over that.
    QLinearGradient face(dial.topLeft(), dial.bottomRight());
    const int cover = dial.width() < 40 ? 235 : 130;
    face.setColorAt(0.2, QColor(0x8c, 0x87, 0x7f, cover));
    face.setColorAt(0.5, QColor(0x55, 0x52, 0x4d, cover));
    face.setColorAt(0.8, QColor(0x2b, 0x29, 0x27, cover));
    painter.setPen(Qt::NoPen);
    painter.setBrush(face);
    painter.drawEllipse(dial.center(), radius * 0.72, radius * 0.72);
    const QLineF pointer(dial.center() + direction * radius * 0.15, dial.center() + direction * radius * 0.82);
    const qreal line = std::max(2.0, radius / 7);
    painter.setPen(QPen(QColor(0, 0, 0, 200), line + 2, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(pointer);
    painter.setPen(QPen(QColor(0xff, 0xf6, 0xe2), line, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(pointer);
    if (state == KnobState::Hover || state == KnobState::Drag) {
        painter.setPen(QPen(color(state == KnobState::Drag ? "accent.default" : "knob.value"), 1.5, Qt::SolidLine, Qt::FlatCap));
        painter.drawArc(dial.adjusted(0.75, 0.75, -0.75, -0.75), 225 * 16, int(-position * 270 * 16));
    }
    return true;
}

void drawKnob(QPainter& painter, const QRectF& dial, double position, bool bipolar, KnobState state)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    const qreal track = std::max(1.5, dial.width() / 10);
    const QRectF ring = dial.adjusted(track / 2, track / 2, -track / 2, -track / 2);
    if (drawRealKnob(painter, dial, position, state)) {
        painter.restore();
        return;
    }
    // Qt counts angles counter-clockwise from three o'clock; the range is 270 degrees clockwise
    // from bottom left, and a bipolar knob's arc grows from the top.
    const double start = bipolar ? 90 : 225;
    const double sweep = (position - (bipolar ? 0.5 : 0)) * 270;
    painter.setPen(QPen(color("knob.track"), track, Qt::SolidLine, Qt::FlatCap));
    painter.drawArc(ring, 225 * 16, -270 * 16);
    const char* value = state == KnobState::Drag ? "accent.default" : state == KnobState::Hover ? "knob.pointer"
                      : state == KnobState::Disabled ? "text.disabled" : "knob.value";
    painter.setPen(QPen(color(value), track, Qt::SolidLine, Qt::FlatCap));
    painter.drawArc(ring, int(start * 16), int(-sweep * 16));

    const QRectF cap = ring.adjusted(track, track, -track, -track);
    painter.setPen(Qt::NoPen);
    painter.setBrush(color("knob.cap"));
    painter.drawEllipse(cap);
    const double pointer = qDegreesToRadians(start - sweep);
    const QPointF direction(std::cos(pointer), -std::sin(pointer));
    painter.setPen(QPen(color(state == KnobState::Disabled ? "text.disabled" : "knob.pointer"), std::max(1.5, track * 0.8), Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(cap.center(), cap.center() + direction * (ring.width() / 2));
    painter.restore();
}

void paintKnob(QPainter& painter, const QRect& rect, double position, bool bipolar, KnobState state)
{
    static QHash<qint64, QPixmap> cache;
    const int notch = int(std::lround(std::clamp(position, 0.0, 1.0) * 100));
    const qreal ratio = painter.device()->devicePixelRatioF();
    const qint64 key = ((((qint64(rect.width()) * 101 + notch) * 2 + bipolar) * 8 + int(ratio * 2)) * 4 + int(state)) * 2 + Skin::current().real();
    auto knob = cache.find(key);
    if (knob == cache.end()) {
        QPixmap pixmap(rect.size() * ratio);
        pixmap.setDevicePixelRatio(ratio);
        pixmap.fill(Qt::transparent);
        QPainter knobPainter(&pixmap);
        drawKnob(knobPainter, QRectF(QPointF(), rect.size()).adjusted(1, 1, -1, -1), notch / 100.0, bipolar, state);
        knob = cache.insert(key, pixmap);
    }
    painter.drawPixmap(rect.topLeft(), *knob);
}

void drawLed(QPainter& painter, const QRectF& rect, bool lit)
{
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    const qreal side = std::min(rect.width(), rect.height()) - 1;
    if (Skin::current().drawPart(painter, rect, lit ? QStringLiteral("lamp-green-on") : QStringLiteral("lamp-green-off"))) {
        painter.restore();
        return;
    }
    painter.setPen(lit ? Qt::NoPen : QPen(color("led.off"), 1));
    painter.setBrush(lit ? color("led.on") : Qt::NoBrush);
    painter.drawEllipse(QRectF(rect.center() - QPointF(side, side) / 2, QSizeF(side, side)));
    painter.restore();
}

void drawStep(QPainter& painter, const QRect& rect, const QColor& fill)
{
    // Antialiased rounded steps cost more than a whole rack row, so each kind is drawn once.
    static QHash<std::pair<QRgb, int>, QPixmap> cache;
    const qreal ratio = painter.device()->devicePixelRatioF();
    const std::pair key(fill.rgb(), rect.width() * 8 + int(ratio * 2));
    auto step = cache.find(key);
    if (step == cache.end()) {
        QPixmap pixmap(rect.size() * ratio);
        pixmap.setDevicePixelRatio(ratio);
        pixmap.fill(Qt::transparent);
        QPainter stepPainter(&pixmap);
        stepPainter.setRenderHint(QPainter::Antialiasing);
        stepPainter.setPen(Qt::NoPen);
        stepPainter.setBrush(fill);
        stepPainter.drawRoundedRect(QRectF(QPointF(), rect.size()), metric("radius.sm"), metric("radius.sm"));
        step = cache.insert(key, pixmap);
    }
    painter.drawPixmap(rect.topLeft(), *step);
}

void drawMeter(QPainter& painter, const QRect& bar, int level, int warnFrom, int peakFrom)
{
    painter.fillRect(bar, color("meter.background"));
    painter.fillRect(bar.x(), std::max(level, warnFrom), bar.width(), bar.bottom() + 1 - std::max(level, warnFrom), color("meter.green"));
    if (level < warnFrom)
        painter.fillRect(bar.x(), std::max(level, peakFrom), bar.width(), warnFrom - std::max(level, peakFrom), color("meter.yellow"));
    if (level < peakFrom)
        painter.fillRect(bar.x(), level, bar.width(), peakFrom - level, color("meter.red"));
    if (!Skin::current().real())
        return;
    for (int y = bar.bottom(); y >= bar.y(); y -= 3)
        painter.fillRect(bar.x(), y, bar.width(), 1, QColor(0, 0, 0, 170));
    Skin::current().drawGlare(painter, bar);
}

void drawFaderCap(QPainter& painter, const QRect& cap, bool selected)
{
    // A real cap stands higher than the line it is set by.
    if (const double more = std::max(0., 24. - cap.height()) / 2; Skin::current().real())
        return hardware::faderCap(painter, QRectF(cap).adjusted(0, -more, 0, more), selected);
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    QLinearGradient shade(cap.topLeft(), cap.bottomLeft());
    shade.setColorAt(0, color("fader.capTop"));
    shade.setColorAt(1, color("fader.capBottom"));
    painter.setPen(QPen(color("bg.inset"), 1));
    painter.setBrush(shade);
    painter.drawRoundedRect(QRectF(cap).adjusted(0.5, 0.5, -0.5, -0.5), metric("radius.sm"), metric("radius.sm"));
    painter.restore();
    painter.fillRect(cap.x() + 2, cap.center().y(), cap.width() - 4, 1, color(selected ? "accent.default" : "bg.inset"));
}

QSize NameLabel::minimumSizeHint() const
{
    return {::metric("icon.size.lg"), QLabel::minimumSizeHint().height()};
}

void NameLabel::paintEvent(QPaintEvent*)
{
    const int room = width() - fontMetrics().horizontalAdvance(lead);
    const bool whole = room >= std::min(fontMetrics().horizontalAdvance(text()), ::metric("icon.size.lg") * 2);
    const QString shown = (whole ? lead : QString()) + fontMetrics().elidedText(text(), elide, whole ? room : width());
    QPainter painter(this);
    Skin::current().real() ? drawEngravedText(painter, rect(), alignment(), shown) : painter.drawText(rect(), alignment(), shown);
}

QSize NameLabel::sizeHint() const
{
    return QLabel::sizeHint() + QSize(fontMetrics().horizontalAdvance(lead), 0);
}

namespace {

// A section title cut into the panel, with a groove to the panel's edge.
class EngravedLabel : public QLabel {
public:
    using QLabel::QLabel;

protected:
    void paintEvent(QPaintEvent*) override
    {
        QPainter painter(this);
        const QRect area = contentsRect();
        titleText(painter, area, text(), color("text.secondary"));
        const int from = area.x() + fontMetrics().horizontalAdvance(text()) + ::metric("space.4"), y = area.center().y();
        painter.fillRect(from, y, area.right() - from, 1, QColor(0, 0, 0, 170));
        painter.fillRect(from, y + 1, area.right() - from, 1, QColor(255, 255, 255, 30));
    }
};

} // namespace

QLabel* sectionLabel(const QString& text)
{
    auto* label = Skin::current().real() ? new EngravedLabel(text) : new QLabel(text);
    label->setProperty("section", true); // sheetmetal lays a plate under it
    label->setFont(captionFont(label->font()));
    QPalette muted = label->palette();
    muted.setColor(QPalette::WindowText, color("text.muted"));
    label->setPalette(muted);
    label->setContentsMargins(0, metric("space.4"), 0, 0);
    label->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
    return label;
}

void offerTrackColours(QMenu& menu, QWidget* parent, QRgb current, std::function<void(const QColor&)> pick)
{
    static const char* const names[] = {QT_TRANSLATE_NOOP("Style", "Red"),    QT_TRANSLATE_NOOP("Style", "Orange"), QT_TRANSLATE_NOOP("Style", "Ochre"),
                                        QT_TRANSLATE_NOOP("Style", "Lime"),   QT_TRANSLATE_NOOP("Style", "Green"),  QT_TRANSLATE_NOOP("Style", "Teal"),
                                        QT_TRANSLATE_NOOP("Style", "Sky"),    QT_TRANSLATE_NOOP("Style", "Blue"),   QT_TRANSLATE_NOOP("Style", "Violet"),
                                        QT_TRANSLATE_NOOP("Style", "Magenta")};
    menu.setObjectName(QStringLiteral("trackColours"));
    auto* swatches = new QWidget;
    auto* grid = new QGridLayout(swatches);
    grid->setContentsMargins(metric("space.2"), metric("space.2"), metric("space.2"), metric("space.2"));
    grid->setSpacing(metric("space.1"));
    const int side = metric("size.step");
    // The palette, then each of its hues brighter and paler.
    constexpr int hues = int(std::size(names));
    for (int i = 0; i < 3 * hues; ++i) {
        const QColor tone = theme().color(QStringLiteral("color.clip.%1").arg(i % hues + 1, 2, 10, QChar(u'0')));
        const QColor body = i < hues ? tone : QColor::fromHslF(tone.hslHueF(), i < 2 * hues ? 0.65f : 0.25f, i < 2 * hues ? 0.33f : 0.42f);
        QPixmap pixmap(QSize(side, side) * 2);
        pixmap.setDevicePixelRatio(2);
        pixmap.fill(Qt::transparent);
        QPainter painter(&pixmap);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.setPen((body.rgb() & 0xffffff) == (current & 0xffffff) ? QPen(color("text.primary"), 2) : Qt::NoPen);
        painter.setBrush(clipHeader(body));
        painter.drawRoundedRect(QRectF(1, 1, side - 2, side - 2), metric("radius.sm"), metric("radius.sm"));
        painter.end();
        auto* swatch = new QToolButton;
        swatch->setAutoRaise(true);
        swatch->setIconSize(QSize(side, side));
        swatch->setIcon(QIcon(pixmap));
        const QString name = QCoreApplication::translate("Style", names[i % hues]);
        swatch->setToolTip(i < hues ? name : (i < 2 * hues ? QCoreApplication::translate("Style", "Bright %1") : QCoreApplication::translate("Style", "Pale %1")).arg(name.toLower()));
        swatch->setStatusTip(swatch->toolTip());
        QObject::connect(swatch, &QToolButton::clicked, &menu, [pick, body] {
            while (QWidget* open = QApplication::activePopupWidget())
                open->close();
            pick(body);
        });
        grid->addWidget(swatch, i / hues, i % hues);
    }
    auto* swatchRow = new QWidgetAction(&menu);
    swatchRow->setDefaultWidget(swatches);
    menu.addAction(swatchRow);
    menu.addAction(QCoreApplication::translate("Style", "Custom colour..."), parent, [parent, current, pick] {
        if (const QColor picked = QColorDialog::getColor(QColor::fromRgb(current), parent); picked.isValid())
            pick(picked);
    });
}

QColor pickTrackColour(QWidget* parent, const QPoint& at, QRgb current)
{
    QMenu menu(parent);
    QColor picked;
    offerTrackColours(menu, parent, current, [&picked](const QColor& colour) { picked = colour; });
    menu.exec(at);
    return picked;
}
