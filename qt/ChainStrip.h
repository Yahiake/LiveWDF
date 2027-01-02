#pragma once

// The chain as a row of chips: what is in it, in which order, what it costs and how it is played.

#include "RigModel.h"

#include <QAbstractScrollArea>

namespace livewdf::app {

class ChainStrip final : public QAbstractScrollArea {
    Q_OBJECT

public:
    explicit ChainStrip(RigModel& rig, QWidget* parent = nullptr);

    void select(int at);

    enum class Part { None, Chip, Bypass, Remove, Mode, Add };
    /// In viewport pixels; `at` is a chip, or for Add the place the new unit takes.
    QRect partRect(Part part, int at, int mode = 0) const;

    QSize sizeHint() const override { return {1000, 88}; }

Q_SIGNALS:
    void chosen(int at);
    void addRequested(int at);

protected:
    bool viewportEvent(QEvent* event) override;
    void paintEvent(QPaintEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void leaveEvent(QEvent* event) override;

private:
    struct Target {
        Part part = Part::None;
        int at = -1, mode = 0;
        bool operator==(const Target&) const = default;
    };
    int count() const { return int(rig_.units().size()); }
    int chipWidth() const;
    Target targetAt(QPoint at) const;
    void fit();
    /// Where the dragged chip would land.
    int landing() const;
    void drawChip(QPainter& g, const QRect& chip, int at) const;

    RigModel& rig_;
    int selected_ = -1;
    Target pressed_, hovered_;
    QPoint pressedAt_, pointer_;
    bool dragging_ = false;
};

}  // namespace livewdf::app
