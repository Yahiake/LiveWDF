#include "RigPresets.h"
#include "ChainSlots.h"
#include "FactorySchematics.h"
#include "Fonts.h"
#include "glow/SchematicConstants.h"
#include "UiLookAndFeel.h"

#include <algorithm>

namespace livewdf {

juce::File RigPresetPanel::userFolder() {
    return FactorySchematics::userFolder().getChildFile(chain::synth ? "Synth presets" : "Rigs");
}

RigPresetPanel::RigPresetPanel() {
    for (const auto& entry : juce::RangedDirectoryIterator(FactorySchematics::folder().getChildFile(chain::synth ? "synths" : "rigs"), false, "*.rig"))
        if (const auto xml = juce::parseXML(entry.getFile()))
            presets_.push_back({xml->getStringAttribute("artist"), entry.getFile().getFileNameWithoutExtension(), entry.getFile()});
    // By the title shown: a player's heading when it has several presets, else the preset's name.
    const auto title = [this](const Row& row) {
        return std::count_if(presets_.begin(), presets_.end(), [&](const Row& other) { return other.group == row.group; }) > 1 ? row.group : row.name;
    };
    std::sort(presets_.begin(), presets_.end(), [&](const Row& a, const Row& b) {
        const auto order = title(a).compareNatural(title(b));
        return order != 0 ? order < 0 : a.name.compareNatural(b.name) < 0;
    });
    for (const auto& entry : juce::RangedDirectoryIterator(userFolder(), false, "*.rig"))
        presets_.push_back({chain::synth ? "Your presets" : "Your rigs", entry.getFile().getFileNameWithoutExtension(), entry.getFile()});

    search_.setFont(editor::Fonts::medium(editor::Ui::bodyFont));
    search_.setIndents(editor::Ui::gap, 0);
    search_.setJustification(juce::Justification::centredLeft);
    search_.setTextToShowWhenEmpty(chain::synth ? "Search presets..." : "Search rig presets...", glow::getColourTextSecondary());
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
    if (chain::synth)
        save_.setButtonText("Save preset...");
    save_.onClick = [this] { choose({}); };
    addAndMakeVisible(save_);
    viewport_.setViewedComponent(&rows_, false);
    viewport_.setScrollBarsShown(true, false);
    viewport_.setScrollOnDragMode(juce::Viewport::ScrollOnDragMode::all);
    addAndMakeVisible(viewport_);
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
    int height = 0;
    for (size_t row = 0; row < shown_.size(); ++row)
        height += rowHeight(row);
    rows_.setSize(viewport_.getMaximumVisibleWidth(), height);
    rows_.repaint();
}

void RigPresetPanel::paint(juce::Graphics& g) {
    const auto bounds = getLocalBounds().toFloat().reduced(0.5f);
    g.setColour(glow::getColourPanel());
    g.fillRoundedRectangle(bounds, editor::Ui::corner);
    g.setColour(glow::getColourBorder());
    g.drawRoundedRectangle(bounds, editor::Ui::corner, 1.0f);
}

void RigPresetPanel::resized() {
    auto bounds = getLocalBounds().reduced(editor::Ui::gap);
    auto top = bounds.removeFromTop(editor::Ui::deviceButton);
    save_.setBounds(top.removeFromRight(130));
    search_.setBounds(top.withTrimmedRight(editor::Ui::gap));
    viewport_.setBounds(bounds.withTrimmedTop(editor::Ui::gap));
    filter();
}

// The player beneath a preset's name, when no heading names it and it says more than the name.
juce::String RigPresetPanel::subtitle(size_t row) const {
    const auto& entry = shown_[row];
    if (row > 0 && shown_[row - 1].group == entry.group)
        return {};
    // "Band (Player)": the part that is not the title.
    const auto band = entry.group.upToFirstOccurrenceOf(" (", false, false).trim();
    const auto player = entry.group.fromFirstOccurrenceOf("(", false, false).upToLastOccurrenceOf(")", false, false).trim();
    if (entry.name.equalsIgnoreCase(band))
        return player;
    if (entry.name.equalsIgnoreCase(player))
        return band;
    return entry.group.equalsIgnoreCase(entry.name) ? juce::String() : entry.group;
}

int RigPresetPanel::rowHeight(size_t row) const {
    return shown_[row].file == juce::File() ? 28 : subtitle(row).isEmpty() ? 44 : 52;
}

void RigPresetPanel::Rows::paint(juce::Graphics& g) {
    int y = 0;
    for (size_t row = 0; row < panel_.shown_.size(); ++row) {
        const auto& entry = panel_.shown_[row];
        auto area = juce::Rectangle<int>(0, y, getWidth(), panel_.rowHeight(row)).reduced(editor::Ui::gap, 6);
        y += panel_.rowHeight(row);
        if (!area.expanded(editor::Ui::gap, 6).intersects(g.getClipBounds()))
            continue;
        if (entry.file == juce::File()) {
            g.setColour(glow::getColourTextSecondary());
            g.setFont(editor::Fonts::semiBold(editor::Ui::smallFont));
            g.drawText(entry.group.toUpperCase(), area, juce::Justification::bottomLeft, true);
            continue;
        }
        const auto subtitle = panel_.subtitle(row);
        g.setColour(glow::getColourTextPrimary());
        g.setFont(editor::Fonts::semiBold(editor::Ui::bodyFont));
        g.drawText(entry.name, subtitle.isEmpty() ? area : area.removeFromTop(area.getHeight() / 2 + 2), juce::Justification::centredLeft, true);
        g.setColour(glow::getColourTextSecondary());
        g.setFont(editor::Fonts::medium(editor::Ui::smallFont));
        g.drawText(subtitle, area, juce::Justification::centredLeft, true);
    }
}

void RigPresetPanel::Rows::mouseUp(const juce::MouseEvent& event) {
    if (!event.mouseWasClicked())
        return;
    for (size_t row = 0, y = 0; row < panel_.shown_.size(); y += static_cast<size_t>(panel_.rowHeight(row++)))
        if (event.y < static_cast<int>(y) + panel_.rowHeight(row)) {
            if (panel_.shown_[row].file != juce::File())
                panel_.choose(panel_.shown_[row].file);
            return;
        }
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
