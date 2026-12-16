#pragma once

#include <juce_gui_basics/juce_gui_basics.h>

#include <functional>
#include <vector>

namespace livewdf {

/// The rig presets to pick from: the factory ones grouped by player or band, then the player's own, with a search.
class RigPresetPanel final : public juce::Component {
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
    // Rows of their own heights: a heading, a preset, a preset with its player beneath.
    struct Rows final : juce::Component {
        explicit Rows(RigPresetPanel& panel) : panel_(panel) {}
        void paint(juce::Graphics& g) override;
        void mouseUp(const juce::MouseEvent& event) override;
        RigPresetPanel& panel_;
    } rows_{*this};
    juce::Viewport viewport_;
    int rowHeight(size_t row) const;
    juce::String subtitle(size_t row) const;

    void filter();
    /// Close the box and load `file`, or save when there is none.
    void choose(const juce::File& file);
};

} // namespace livewdf
