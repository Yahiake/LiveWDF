#pragma once

// A chain of devices as it stands in a room, every one of them in working order. The chain itself is the app's.

#include "DeviceWidget.h"
#include "core/RigScene.h"

#include <QScrollBar>

namespace livewdf::view {

struct RigDevice {
    Look look;
    std::vector<ControlInfo> controls;
    RigKind kind = RigKind::Other;
    Jacks jacks{};
    Front front{};
};

class RigView final : public QWidget {
    Q_OBJECT

public:
    explicit RigView(QWidget* parent = nullptr);

    void setChain(std::vector<RigDevice> chain);
    void setFirstPedalAt(PedalEnd end) { firstPedalAt_ = end, arrange(); }
    /// Scrolls it into view; -1 for none.
    void select(int index);
    int current() const { return selected_; }

    DeviceWidget& device(int index) const { return *devices_[std::size_t(index)]; }
    const RigScene& scene() const { return scene_; }

    QSize sizeHint() const override { return {1600, 1000}; }

Q_SIGNALS:
    void selected(int index);

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;
    void paintEvent(QPaintEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

private:
    void arrange();
    void reveal();

    std::vector<RigUnit> chain_;
    std::vector<DeviceWidget*> devices_;
    RigScene scene_;
    QScrollBar back_{Qt::Horizontal, this}, board_{Qt::Horizontal, this}, down_{Qt::Vertical, this};
    QPixmap room_;  // behind the devices, which repaint at every turn of a knob
    PedalEnd firstPedalAt_ = PedalEnd::Left;
    int selected_ = -1;
};

}  // namespace livewdf::view
