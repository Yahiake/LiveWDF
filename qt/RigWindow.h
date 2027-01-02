#pragma once

// The rig: a bar, the presets at the side, the chain as chips, and the devices themselves below.

#include "ChainStrip.h"
#include "DevicePicker.h"
#include "PresetBrowser.h"

#include <QLabel>

namespace livewdf::app {

class ModeSwitch;
class LevelMeter;

class RigWindow final : public QWidget {
    Q_OBJECT

public:
    RigWindow(RigModel& rig, PresetModel& presets, RigLibrary& library, std::function<QWidget*()> makeSettings, QWidget* parent = nullptr);
    ~RigWindow() override;

    void loadPreset(int preset);
    void select(int at);
    int selected() const;

    ChainStrip& strip() { return *strip_; }
    view::RigView& scene() { return *scene_; }
    DevicePicker& picker() { return *picker_; }
    void openPicker(int at);

    /// Wide enough for the chips of eight units; the scene below scrolls where its units need more to stay readable.
    QSize sizeHint() const override { return {1890, 1000}; }

protected:
    void keyPressEvent(QKeyEvent* event) override;
    void resizeEvent(QResizeEvent*) override;

private:
    QWidget* makeBar();
    void rebuild();
    void showUnit(int at);
    void showTotals();

    RigModel& rig_;
    PresetModel& presets_;
    RigLibrary& library_;
    std::function<QWidget*()> makeSettings_;
    std::unique_ptr<QWidget> settings_;

    QLabel *preset_, *reading_, *cpu_;
    ModeSwitch* modes_;
    LevelMeter *in_, *out_;
    PresetBrowser* browser_;
    bool browserChosen_ = false;  // shown or hidden by hand, which a resize leaves
    ChainStrip* strip_;
    view::RigView* scene_;
    QLabel* empty_;
    DevicePicker* picker_;
    std::vector<int> ids_;  // of the units as last shown
    int selectedId_ = 0, addAt_ = 0;
};

}  // namespace livewdf::app
