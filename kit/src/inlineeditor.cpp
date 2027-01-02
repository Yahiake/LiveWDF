#include "inlineeditor.h"

#include <QApplication>
#include <QKeyEvent>
#include <QLineEdit>

namespace {

class InlineEditor : public QLineEdit {
public:
    InlineEditor(QWidget& host, const QString& text, std::function<void(const QString&)> commit)
        : QLineEdit(text, &host)
        , original_(text)
        , commit_(std::move(commit))
    {
        setObjectName(QStringLiteral("inlineEditor"));
        qApp->installEventFilter(this);
        connect(this, &QLineEdit::editingFinished, this, [this] { finish(true); });
    }

    void finish(bool keep)
    {
        if (finished_)
            return;
        finished_ = true;
        qApp->removeEventFilter(this);
        const QString name = text().trimmed();
        const bool focused = hasFocus();
        hide();
        if (focused)
            parentWidget()->setFocus();
        deleteLater();
        if (keep && !name.isEmpty() && name != original_)
            commit_(name);
    }

protected:
    bool eventFilter(QObject* watched, QEvent* event) override
    {
        const auto outside = [&] { return watched->isWidgetType() && watched != this; };
        switch (event->type()) {
        case QEvent::MouseButtonPress:
        case QEvent::NonClientAreaMouseButtonPress:
        case QEvent::Wheel:
            if (outside())
                finish(true);
            break;
        case QEvent::KeyPress:
            if (watched == this && static_cast<QKeyEvent*>(event)->key() == Qt::Key_Escape) {
                finish(false);
                return true;
            }
            break;
        default: break;
        }
        return false;
    }

private:
    QString original_;
    std::function<void(const QString&)> commit_;
    bool finished_ = false;
};

} // namespace

QLineEdit* editInline(QWidget& host, const QRect& area, const QString& text, std::function<void(const QString&)> commit, const QString& placeholder)
{
    for (QLineEdit* open : host.findChildren<QLineEdit*>(QStringLiteral("inlineEditor"), Qt::FindDirectChildrenOnly))
        static_cast<InlineEditor*>(open)->finish(true);
    auto* editor = new InlineEditor(host, text, std::move(commit));
    editor->setPlaceholderText(placeholder);
    editor->setGeometry(area);
    editor->selectAll();
    editor->show();
    editor->setFocus();
    return editor;
}
