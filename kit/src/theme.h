#pragma once

#include <QColor>
#include <QHash>
#include <QJsonObject>
#include <QJsonValue>
#include <QString>
#include <QStringList>

class QApplication;

QString uiFile(const QString& relativePath);
QJsonObject readJsonObject(const QString& path);

// Design tokens from ui/theme/tokens.json over built-in defaults with the same keys plus the
// app's own layout sizes, addressed by dotted path such as "color.pianoRoll.keyWhite".
class Theme {
public:
    Theme();
    QColor color(const QString& key) const;
    int metric(const QString& key) const;
    // A font token's comma-separated family list, unquoted, for QFont::setFamilies.
    QStringList families(const QString& key) const;
    void apply(QApplication& app) const;

private:
    QJsonValue token(const QString& key) const;
    QHash<QString, QJsonValue> tokens_;
    // Every token read once as a colour and as a size, as painting asks for them all the time.
    QHash<QString, QColor> colors_;
    QHash<QString, int> metrics_;
};

const Theme& theme();
