#pragma once

// The rig presets at the side. MemoryPresets holds a few made-up ones until there is a store.

#include <QButtonGroup>
#include <QLineEdit>
#include <QTreeWidget>

#include <string>
#include <vector>

namespace livewdf::app {

struct Preset {
    QString name, section, tag;
    bool favourite = false;
    std::vector<std::string> looks{};
};

class PresetModel {
public:
    virtual ~PresetModel() = default;
    virtual const std::vector<Preset>& presets() const = 0;
    virtual void setFavourite(int preset, bool favourite) = 0;
};

class MemoryPresets final : public PresetModel {
public:
    MemoryPresets();
    const std::vector<Preset>& presets() const override { return presets_; }
    void setFavourite(int preset, bool favourite) override { presets_.at(std::size_t(preset)).favourite = favourite; }

private:
    std::vector<Preset> presets_;
};

class PresetBrowser final : public QWidget {
    Q_OBJECT

public:
    explicit PresetBrowser(PresetModel& presets, QWidget* parent = nullptr);

    /// Loads the one `step` rows from the current one, of those that show.
    void go(int step);
    int current() const { return current_; }
    void setCurrent(int preset);

Q_SIGNALS:
    void chosen(int preset);

private:
    void fill();

    PresetModel& presets_;
    QLineEdit* search_;
    QButtonGroup* tags_;
    QTreeWidget* tree_;
    std::vector<int> shown_;
    int current_ = -1;
};

}  // namespace livewdf::app
