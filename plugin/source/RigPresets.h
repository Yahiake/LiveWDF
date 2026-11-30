#pragma once

#include <juce_gui_basics/juce_gui_basics.h>

#include <functional>
#include <vector>

namespace livewdf {

/// The rig presets to pick from: the factory ones grouped by player or band, then the player's own, with a search.
class RigPresetPanel final : public juce::Component, private juce::ListBoxModel {
public:
    /// The player's own rig presets, beside their circuits.
    static juce::File userFolder();

    RigPresetPanel();
    std::function<void(const juce::File&)> onChosen;
    std::function<void()> onSave;

    void paint(juce::Graphics& g) override;
    void resized() override;

private:
    struct Row {
        juce::String group, name;
        juce::File file; // none on a group's heading
    };
    std::vector<Row> presets_, shown_;
    juce::TextEditor search_;
    juce::TextButton save_{"Save rig preset..."};
    juce::ListBox list_{"Rig presets", this};

    void filter();
    /// Close the box and load `file`, or save when there is none.
    void choose(const juce::File& file);
    int getNumRows() override { return static_cast<int>(shown_.size()); }
    void paintListBoxItem(int row, juce::Graphics& g, int width, int height, bool selected) override;
    void listBoxItemClicked(int row, const juce::MouseEvent&) override;
};

} // namespace livewdf
