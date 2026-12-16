#pragma once

#include "ModalCard.h"
#include "format/ControlGroups.h"
#include "format/Document.h"

#include <functional>
#include <string>
#include <vector>

namespace livewdf::editor {

class PluginLayoutDialog : public ModalCard {
public:
    explicit PluginLayoutDialog(const wdf::LiveWDFDocument& doc);
    ~PluginLayoutDialog() override = default;

    /// Callback when user applies layout changes: (potOrder, switchOrder)
    std::function<void(std::vector<std::string>, std::vector<std::string>)> onApply;

    void paint(juce::Graphics& g) override;
    void resized() override;

    struct Item {
        std::string name;
        std::string memberInfo;
    };

private:
    // One reorderable list: the pots or the switches.
    struct Column : juce::ListBoxModel {
        std::vector<Item> items;
        juce::ListBox list;
        juce::TextButton up { "^ UP" };
        juce::TextButton down { "v DOWN" };

        void fill(const std::vector<wdf::LiveControlGroup>& groups);
        void move(int delta);
        std::vector<std::string> order() const;
        void place(int x, int y, int width, int height);
        int getNumRows() override { return static_cast<int>(items.size()); }
        void paintListBoxItem(int row, juce::Graphics& g, int width, int height, bool sel) override;
    };

    Column pots_;
    Column switches_;
    juce::TextButton applyBtn_ { "APPLY LAYOUT" };
    juce::TextButton resetBtn_ { "RESET DEFAULT" };
    juce::TextButton closeBtn_ { "CANCEL" };

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(PluginLayoutDialog)
};

}  // namespace livewdf::editor
