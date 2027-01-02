#include "iconbutton.h"

#include "style.h"
#include "theme.h"
#include "theme/skin.h"

#include <QFile>
#include <QHash>
#include <QJsonArray>
#include <QPainter>
#include <QSet>
#include <QShortcut>
#include <QShortcutEvent>
#include <QSvgRenderer>

namespace {

QJsonObject iconEntry(const QString& name)
{
    static const QHash<QString, QJsonObject> index = [] {
        QHash<QString, QJsonObject> byName;
        for (const QJsonValue& entry : readJsonObject(uiFile(QStringLiteral("icons/index.json")))[u"icons"].toArray())
            byName.insert(entry[u"name"].toString(), entry.toObject());
        return byName;
    }();
    return index.value(name);
}

void drawPlaceholder(QPainter& painter, const QString& name, const QRectF& area)
{
    static QSet<QString> reported;
    if (!reported.contains(name)) {
        reported.insert(name);
        qWarning("icon missing: %s", qPrintable(name));
    }
    painter.setPen(QPen(Qt::black, area.width() / 10));
    painter.drawRoundedRect(area.adjusted(area.width() / 5, area.height() / 5, -area.width() / 5, -area.height() / 5),
                            area.width() / 10, area.height() / 10);
}

} // namespace

QPixmap tintedIcon(const QString& name, int size, const QColor& tint, qreal devicePixelRatio)
{
    static QHash<QString, QPixmap> cache;
    const QString key = name + u'|' + QString::number(size) + u'|' + tint.name(QColor::HexArgb) + u'|'
        + QString::number(devicePixelRatio);
    if (const auto it = cache.constFind(key); it != cache.cend())
        return *it;

    QImage image(QSize(size, size) * devicePixelRatio, QImage::Format_ARGB32_Premultiplied);
    image.fill(Qt::transparent);
    QPainter painter(&image);
    painter.setRenderHint(QPainter::Antialiasing);
    const QString path = uiFile(QStringLiteral("icons/%1.svg").arg(name));
    QSvgRenderer svg;
    if (QFile::exists(path))
        svg.load(path);
    if (svg.isValid())
        svg.render(&painter);
    else
        drawPlaceholder(painter, name, image.rect());
    painter.setCompositionMode(QPainter::CompositionMode_SourceIn);
    painter.fillRect(image.rect(), tint);
    painter.end();

    QPixmap pixmap = QPixmap::fromImage(std::move(image));
    pixmap.setDevicePixelRatio(devicePixelRatio);
    cache.insert(key, pixmap);
    return pixmap;
}

IconButton::IconButton(const QString& iconName, QWidget* parent)
    : QAbstractButton(parent)
{
    setObjectName(iconName);
    setFocusPolicy(Qt::NoFocus);
    const QJsonObject entry = iconEntry(iconName);
    const QKeySequence shortcut(entry.value(QStringLiteral("shortcut")).toString());
    setHint(tr(entry.value(QStringLiteral("hint")).toString(iconName).toUtf8().constData()), shortcut);
    // As in FL, a tool's key only acts in the window with focus; transport, window and edit keys act everywhere.
    const QString group = entry.value(QStringLiteral("group")).toString();
    inFocusedWindow_ = group == u"tools" || group == u"piano";
    if (inFocusedWindow_)
        scoped_ = shortcut;
    else
        setShortcut(shortcut);
}

// Qt holds a shortcut's click back for a 100 ms animation, and keys typed meanwhile miss the window it opens.
bool IconButton::event(QEvent* event)
{
    if (event->type() != QEvent::Shortcut || static_cast<QShortcutEvent*>(event)->isAmbiguous())
        return QAbstractButton::event(event);
    click();
    return true;
}

void IconButton::showEvent(QShowEvent* event)
{
    bindScoped();
    QAbstractButton::showEvent(event);
}

// The key of a button the mode leaves out is free for another command.
void IconButton::hideEvent(QHideEvent* event)
{
    if (scopedShortcut_)
        scopedShortcut_->setEnabled(false);
    QAbstractButton::hideEvent(event);
}

void IconButton::bindScoped()
{
    if (scopedShortcut_)
        scopedShortcut_->setKey(scoped_);
    else if (!scoped_.isEmpty() && parentWidget())
        scopedShortcut_ = new QShortcut(scoped_, parentWidget(), [this] { click(); }, Qt::WidgetWithChildrenShortcut);
    if (scopedShortcut_)
        scopedShortcut_->setEnabled(isVisible());
}

void IconButton::setKey(const QKeySequence& key, bool inOwnWindow)
{
    const bool scoped = inFocusedWindow_ || inOwnWindow;
    scoped_ = scoped ? key : QKeySequence();
    bindScoped();
    everywhere_ ? everywhere_->setKey(scoped ? QKeySequence() : key) : setShortcut(scoped ? QKeySequence() : key);
    setHint(hint_, key);
}

void IconButton::actEverywhere(QWidget& window)
{
    everywhere_ = new QShortcut(shortcut(), &window, [this] { click(); }, Qt::ApplicationShortcut);
    everywhere_->setAutoRepeat(false);
    setShortcut({});
}

void IconButton::setHint(const QString& hint, const QKeySequence& shortcut)
{
    setAccessibleName(hint);
    hint_ = hint;
    key_ = shortcut;
    showHint();
}

void IconButton::showHint()
{
    const bool plays = lettersPlayNotes_ && !key_.isEmpty() && key_[0].keyboardModifiers() == Qt::NoModifier && key_[0].key() < Qt::Key_nobreakspace && QChar(char16_t(key_[0].key())).isLetterOrNumber();
    const QString label = key_.isEmpty() ? hint_ : QStringLiteral("%1 (%2)").arg(hint_, key_.toString(QKeySequence::NativeText));
    setStatusTip(plays ? hint_ : label);
    setToolTip(plays ? tr("%1 — %2 turns off typing piano").arg(label, typingKey_) : label);
}

void IconButton::setLettersPlayNotes(bool on, QWidget& window)
{
    lettersPlayNotes_ = on;
    if (const auto* typing = window.findChild<IconButton*>(QStringLiteral("typing-piano")))
        typingKey_ = typing->hintShortcut().toString(QKeySequence::NativeText);
    for (IconButton* button : window.findChildren<IconButton*>())
        button->showHint();
}

QSize IconButton::sizeHint() const
{
    const int side = theme().metric(QStringLiteral("control.height.toolbar"));
    return {side, side};
}

void IconButton::paintEvent(QPaintEvent*)
{
    QPainter painter(this);
    drawIconButton(painter, QRectF(rect()).adjusted(1, 1, -1, -1), picture(),
                   !isEnabled()                ? ButtonLook::Disabled
                       : isChecked() || isDown() ? ButtonLook::Active
                       : underMouse()            ? ButtonLook::Hover
                                                 : ButtonLook::Normal);
}

void IconButton::enterEvent(QEnterEvent* event)
{
    QAbstractButton::enterEvent(event);
    update();
}

void IconButton::leaveEvent(QEvent* event)
{
    QAbstractButton::leaveEvent(event);
    update();
}

void PowerButton::paintEvent(QPaintEvent*)
{
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    const QRectF box = QRectF(rect()).adjusted(1, 1, -1, -1);
    const bool key = Skin::current().drawKey(painter, box, isChecked() || isDown(), isChecked() ? theme().color(QStringLiteral("color.active.default")) : underMouse() ? theme().color(QStringLiteral("color.surface.hover")) : QColor());
    if (!key && (underMouse() || isChecked())) {
        painter.setPen(Qt::NoPen);
        painter.setBrush(theme().color(QLatin1StringView(underMouse() ? "color.surface.hover" : "color.surface.default")));
        painter.drawRoundedRect(box, theme().metric(QStringLiteral("radius.md")), theme().metric(QStringLiteral("radius.md")));
    }
    if (!key && isChecked())
        painter.fillRect(QRectF(box.left() + 3, box.bottom() - 2, box.width() - 6, 2), theme().color(QStringLiteral("color.accent.default")));
    const int side = theme().metric(QStringLiteral("icon.size.sm"));
    painter.drawPixmap(QPointF(box.center().x() - side / 2.0, box.center().y() - side / 2.0),
                       tintedIcon(QStringLiteral("bypass"), side, theme().color(QLatin1StringView(key && isChecked() ? "color.text.onActive" : isChecked() ? "color.meter.green" : "color.icon.default")),
                                  devicePixelRatioF()));
}
