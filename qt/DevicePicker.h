#pragma once

// What "+" opens: the types of device, then the devices of one type. Lies over the whole window, so a click beside it closes it.

#include "RigLibrary.h"

#include <QButtonGroup>
#include <QFrame>
#include <QListWidget>
#include <QPushButton>

namespace livewdf::app {

/// A flat button that stays down, lettered in the accent colour while it is.
QPushButton* makeChoice(const QString& text);

class DevicePicker final : public QWidget {
    Q_OBJECT

public:
    DevicePicker(const RigLibrary& library, QWidget* window);

    /// Hanging from `anchor`, in the window's pixels.
    void open(QPoint anchor);
    void showType(int type);

    QButtonGroup& types() { return *types_; }
    QListWidget& devices() { return *devices_; }

Q_SIGNALS:
    void picked(const std::string& look);

protected:
    void keyPressEvent(QKeyEvent* event) override;
    void mousePressEvent(QMouseEvent*) override { hide(); }
    void hideEvent(QHideEvent*) override { parentWidget()->setFocus(); }
    void paintEvent(QPaintEvent*) override;

private:
    void pick(const QListWidgetItem* item);

    const RigLibrary& library_;
    QFrame* panel_;
    QButtonGroup* types_;
    QListWidget* devices_;
};

}  // namespace livewdf::app
