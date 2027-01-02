#pragma once

#include <QRect>
#include <QString>

#include <functional>

class QLineEdit;
class QWidget;

// A name field over `area` of `host`. Enter, clicking anywhere else, scrolling or
// losing focus hand a changed, non-empty name to `commit`; Escape or an unchanged name close it with no edit.
// A host has one at a time: opening another finishes the first.
QLineEdit* editInline(QWidget& host, const QRect& area, const QString& text, std::function<void(const QString&)> commit,
                      const QString& placeholder = {});
