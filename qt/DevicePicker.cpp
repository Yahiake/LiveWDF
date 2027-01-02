#include "DevicePicker.h"

#include "theme.h"

#include <QGridLayout>
#include <QKeyEvent>
#include <QPainter>

#include <algorithm>

namespace livewdf::app {

QPushButton* makeChoice(const QString& text) {
    auto* choice = new QPushButton(text);
    choice->setCheckable(true);
    choice->setFocusPolicy(Qt::NoFocus);
    QObject::connect(choice, &QPushButton::toggled, choice, [choice](bool on) {
        QPalette palette;
        if (on)
            palette.setColor(QPalette::ButtonText, theme().color("color.accent.default"));
        choice->setPalette(palette);
    });
    return choice;
}

DevicePicker::DevicePicker(const RigLibrary& library, QWidget* window) : QWidget(window), library_(library) {
    panel_ = new QFrame(this);
    panel_->setAutoFillBackground(true);
    panel_->setFixedSize(420, 470);
    types_ = new QButtonGroup(this);
    auto* wall = new QGridLayout;
    wall->setSpacing(6);
    constexpr int across = 4;
    for (int i = 0; i < int(library.types().size()); ++i) {
        auto* type = makeChoice(library.types()[std::size_t(i)].name);
        type->setFixedHeight(40);
        types_->addButton(type, i);
        wall->addWidget(type, i / across, i % across);
    }
    devices_ = new QListWidget;
    auto* rows = new QVBoxLayout(panel_);
    rows->setContentsMargins(10, 10, 10, 10);
    rows->addLayout(wall);
    rows->addWidget(devices_);
    connect(types_, &QButtonGroup::idClicked, this, &DevicePicker::showType);
    connect(devices_, &QListWidget::itemClicked, this, &DevicePicker::pick);
    showType(0);
    hide();
}

void DevicePicker::showType(int type) {
    types_->button(type)->setChecked(true);
    devices_->clear();
    for (const std::string& look : library_.types()[std::size_t(type)].looks) {
        auto* item = new QListWidgetItem(library_.name(look), devices_);
        item->setSizeHint({0, theme().metric("size.browserRow")});
        item->setData(Qt::UserRole, QString::fromStdString(look));
    }
    devices_->setCurrentRow(0);
}

void DevicePicker::open(QPoint anchor) {
    setGeometry(parentWidget()->rect());
    const int furthest = width() - panel_->width() - 8;
    panel_->move(std::clamp(anchor.x() - panel_->width() / 2, 8, std::max(8, furthest)), anchor.y());
    show();
    raise();
    devices_->setFocus();
}

void DevicePicker::paintEvent(QPaintEvent*) {
    QPainter g(this);
    g.setPen(theme().color("color.border.strong"));
    g.drawRect(panel_->geometry().adjusted(-1, -1, 0, 0));
}

void DevicePicker::pick(const QListWidgetItem* item) {
    hide();
    Q_EMIT picked(item->data(Qt::UserRole).toString().toStdString());
}

void DevicePicker::keyPressEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_Escape)
        return hide();
    if ((event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) && devices_->currentItem())
        return pick(devices_->currentItem());
    const int step = event->key() == Qt::Key_Left ? -1 : event->key() == Qt::Key_Right ? 1 : 0;
    if (const int type = types_->checkedId() + step; step != 0 && type >= 0 && type < int(library_.types().size()))
        showType(type);
}

}  // namespace livewdf::app
