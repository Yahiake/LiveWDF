#include "theme.h"

#include "style.h"
#include "theme/skin.h"

#include <QApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QFont>
#include <QFontDatabase>
#include <QJsonDocument>
#include <QPalette>
#include <QSet>

QString uiFile(const QString& relativePath)
{
    // A build result run from elsewhere points LIVEWDF_UI_DIR at its own copy of ui/.
    return qEnvironmentVariable("LIVEWDF_UI_DIR", QStringLiteral(LIVEWDF_UI_DIR)) + u'/' + relativePath;
}

namespace {

void flatten(const QJsonValue& value, const QString& path, QHash<QString, QJsonValue>& out)
{
    if (!value.isObject()) {
        out.insert(path, value);
        return;
    }
    const QJsonObject object = value.toObject();
    for (auto it = object.begin(); it != object.end(); ++it)
        flatten(it.value(), path.isEmpty() ? it.key() : path + u'.' + it.key(), out);
}

} // namespace

QJsonObject readJsonObject(const QString& path)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly))
        return {};
    return QJsonDocument::fromJson(file.readAll()).object();
}

Theme::Theme()
{
    flatten(readJsonObject(QStringLiteral(":/theme-fallback.json")), {}, tokens_);
    const QString tokens = uiFile(QStringLiteral("theme/tokens.json"));
    if (!QFileInfo::exists(tokens))
        qFatal("theme file missing: %s; LIVEWDF_UI_DIR names the ui folder to use", qPrintable(tokens));
    flatten(readJsonObject(tokens), {}, tokens_);
    for (auto it = tokens_.cbegin(); it != tokens_.cend(); ++it) {
        const QString value = it->toString();
        // Tokens put alpha last, #RRGGBBAA, where Qt reads eight digits as #AARRGGBB.
        const QColor color = QColor::fromString(value.size() == 9 ? u'#' + value.sliced(7) + value.sliced(1, 6) : value);
        colors_.insert(it.key(), color.isValid() ? color : QColor(Qt::magenta));
        metrics_.insert(it.key(), it->toInt());
    }
}

QJsonValue Theme::token(const QString& key) const
{
    const auto it = tokens_.constFind(key);
    if (it != tokens_.cend())
        return *it;
    static QSet<QString> reported;
    if (!reported.contains(key)) {
        reported.insert(key);
        qWarning("theme token missing: %s", qPrintable(key));
    }
    return {};
}

QColor Theme::color(const QString& key) const
{
    const auto it = colors_.constFind(key);
    if (it != colors_.cend())
        return *it;
    token(key);
    return Qt::magenta;
}

int Theme::metric(const QString& key) const
{
    const auto it = metrics_.constFind(key);
    return it != metrics_.cend() ? *it : token(key).toInt();
}

QStringList Theme::families(const QString& key) const
{
    QStringList families = token(key).toString().split(u',');
    for (QString& family : families)
        family = family.trimmed().remove(u'\'');
    return families;
}

void Theme::apply(QApplication& app) const
{
    app.setStyle(new Style);
    // The desktop's native file dialogs ignore the theme and open light.
    app.setAttribute(Qt::AA_DontUseNativeDialogs);
    QPalette palette;
    palette.setBrush(QPalette::Window, Skin::current().brush(QStringLiteral("dialog"), color(QStringLiteral("color.bg.panel"))));
    palette.setColor(QPalette::WindowText, color(QStringLiteral("color.text.primary")));
    palette.setColor(QPalette::Base, color(QStringLiteral("color.bg.inset")));
    palette.setColor(QPalette::AlternateBase, color(QStringLiteral("color.surface.default")));
    palette.setColor(QPalette::Text, color(QStringLiteral("color.text.primary")));
    palette.setColor(QPalette::PlaceholderText, color(QStringLiteral("color.text.muted")));
    palette.setColor(QPalette::Button, color(QStringLiteral("color.surface.default")));
    palette.setColor(QPalette::ButtonText, color(QStringLiteral("color.text.primary")));
    palette.setColor(QPalette::Highlight, color(QStringLiteral("color.selection.row")));
    palette.setColor(QPalette::HighlightedText, color(QStringLiteral("color.text.primary")));
    palette.setColor(QPalette::Link, color(QStringLiteral("color.accent.default")));
    palette.setColor(QPalette::ToolTipBase, color(QStringLiteral("color.bg.raised")));
    palette.setColor(QPalette::ToolTipText, color(QStringLiteral("color.text.primary")));
    palette.setColor(QPalette::Mid, color(QStringLiteral("color.border.default")));
    palette.setColor(QPalette::Light, color(QStringLiteral("color.border.strong")));
    palette.setColor(QPalette::Midlight, color(QStringLiteral("color.border.default")));
    palette.setColor(QPalette::Shadow, color(QStringLiteral("color.bg.inset")));
    palette.setColor(QPalette::Dark, color(QStringLiteral("color.bg.base")));
    // A key is lighter than the flat panel, so what is written on one that is off needs more light.
    const QColor off = color(QStringLiteral("color.text.disabled")).lighter(Skin::current().real() ? 145 : 100);
    palette.setColor(QPalette::Disabled, QPalette::Text, off);
    palette.setColor(QPalette::Disabled, QPalette::ButtonText, off);
    app.setPalette(palette);

    for (const QFileInfo& file : QDir(uiFile(QStringLiteral("fonts"))).entryInfoList({QStringLiteral("*.ttf")}))
        QFontDatabase::addApplicationFont(file.filePath());
    QFont font;
    font.setFamilies(families(QStringLiteral("font.family.ui")));
    font.setPixelSize(metric(QStringLiteral("font.size.md")));
    app.setFont(font);
}

const Theme& theme()
{
    static const Theme instance;
    return instance;
}
