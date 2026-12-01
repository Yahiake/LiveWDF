#include "RigPresets.h"
#include "FactorySchematics.h"
#include "Fonts.h"
#include "glow/SchematicConstants.h"

#include <algorithm>

namespace livewdf {

juce::File RigPresetPanel::userFolder() {
    return FactorySchematics::folder().getSiblingFile("Rigs");
}

RigPresetPanel::RigPresetPanel() {
    for (const auto& entry : juce::RangedDirectoryIterator(FactorySchematics::folder().getChildFile("rigs"), false, "*.rig"))
        if (const auto xml = juce::parseXML(entry.getFile()))
            presets_.push_back({xml->getStringAttribute("artist"), entry.getFile().getFileNameWithoutExtension(), entry.getFile()});
    std::sort(presets_.begin(), presets_.end(), [](const Row& a, const Row& b) {
        return a.group != b.group ? a.group.compareNatural(b.group) < 0 : a.name.compareNatural(b.name) < 0;
    });
    for (const auto& entry : juce::RangedDirectoryIterator(userFolder(), false, "*.rig"))
        presets_.push_back({"Your rigs", entry.getFile().getFileNameWithoutExtension(), entry.getFile()});

    search_.setFont(editor::Fonts::medium(13.0f));
    search_.setIndents(9, 0);
    search_.setTextToShowWhenEmpty("Search rig presets...", glow::getColourTextSecondary());
    search_.setColour(juce::TextEditor::backgroundColourId, glow::getColourBackground());
    search_.setColour(juce::TextEditor::textColourId, glow::getColourTextPrimary());
    search_.setColour(juce::TextEditor::outlineColourId, glow::getColourBorder());
    search_.setColour(juce::TextEditor::focusedOutlineColourId, glow::getColourAccent());
    search_.onTextChange = [this] { filter(); };
    search_.onReturnKey = [this] {
        if (const auto first = std::find_if(shown_.begin(), shown_.end(), [](const Row& row) { return row.file != juce::File(); });
            first != shown_.end())
            choose(first->file);
    };
    addAndMakeVisible(search_);
    save_.onClick = [this] { choose({}); };
    addAndMakeVisible(save_);
    list_.setRowHeight(48);
    list_.setColour(juce::ListBox::backgroundColourId, juce::Colours::transparentBlack);
    addAndMakeVisible(list_);
    filter();
    setSize(380, 480);
}

void RigPresetPanel::filter() {
    const auto search = search_.getText().trim();
    shown_.clear();
    const auto matches = [&](const Row& preset) { return preset.name.containsIgnoreCase(search) || preset.group.containsIgnoreCase(search); };
    // A player with one preset has it as a row of its own, the player beneath its name; several share a heading.
    for (auto preset = presets_.begin(); preset != presets_.end(); ++preset) {
        if (!matches(*preset))
            continue;
        const bool first = shown_.empty() || shown_.back().group != preset->group;
        if (first && std::count_if(preset, presets_.end(), [&](const Row& other) { return other.group == preset->group && matches(other); }) > 1)
            shown_.push_back({preset->group, preset->group, {}});
        shown_.push_back(*preset);
    }
    list_.updateContent();
    list_.repaint();
}

void RigPresetPanel::paint(juce::Graphics& g) {
    g.fillAll(glow::getColourPanel());
}

void RigPresetPanel::resized() {
    auto bounds = getLocalBounds().reduced(9);
    auto top = bounds.removeFromTop(26);
    save_.setBounds(top.removeFromRight(130));
    search_.setBounds(top.withTrimmedRight(6));
    list_.setBounds(bounds.withTrimmedTop(6));
}

void RigPresetPanel::paintListBoxItem(int row, juce::Graphics& g, int width, int height, bool selected) {
    if (row < 0 || row >= getNumRows())
        return;
    const auto& entry = shown_[static_cast<size_t>(row)];
    auto area = juce::Rectangle<int>(0, 0, width, height).reduced(12, 6);
    if (entry.file == juce::File()) {
        g.setColour(glow::getColourTextSecondary());
        g.setFont(editor::Fonts::semiBold(11.0f));
        g.drawText(entry.group.toUpperCase(), area.withTrimmedLeft(-10), juce::Justification::bottomLeft, true);
        return;
    }
    if (selected) {
        g.setColour(glow::getColourElevated());
        g.fillRect(0, 0, width, height);
    }
    const bool grouped = row > 0 && shown_[static_cast<size_t>(row) - 1].group == entry.group;
    g.setColour(glow::getColourTextPrimary());
    g.setFont(editor::Fonts::semiBold(14.0f));
    g.drawText(entry.name, grouped ? area : area.removeFromTop(height / 2 - 4), juce::Justification::centredLeft, true);
    if (!grouped) {
        g.setColour(glow::getColourTextSecondary());
        g.setFont(editor::Fonts::medium(11.5f));
        g.drawText(entry.group, area, juce::Justification::centredLeft, true);
    }
}

void RigPresetPanel::listBoxItemClicked(int row, const juce::MouseEvent&) {
    if (row >= 0 && row < getNumRows() && shown_[static_cast<size_t>(row)].file != juce::File())
        choose(shown_[static_cast<size_t>(row)].file);
}

void RigPresetPanel::choose(const juce::File& file) {
    if (auto* box = findParentComponentOfClass<juce::CallOutBox>())
        box->dismiss();
    if (file == juce::File() && onSave)
        onSave();
    else if (file != juce::File() && onChosen)
        onChosen(file);
}

} // namespace livewdf
