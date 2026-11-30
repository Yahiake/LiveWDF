#pragma once

#include <juce_audio_processors/juce_audio_processors.h>
#include "gui/VintageKnob.h"
#include "ChainSlots.h"

#include <array>
#include <functional>
#include <memory>
#include <vector>

namespace livewdf {

/// The rig as one signal path from IN to OUT in the player's order, under a strip of the chain-level controls.
/// Blocks are dragged into place (a long press first on touch). The amp and its cab are one unit; a block dropped on
/// it lands in the amp's effects loop, drawn between the two. Narrow widths wrap the path onto two rows.
class ChainView final : public juce::Component, public juce::TooltipClient {
public:
    enum Slot { compressor, overdrive, distortion, gate, amp, modulation, eq, wah, delay, cab, echo, reverb, slotCount };
    using Models = std::array<juce::String, slotCount>; // empty: nothing in a circuit slot

    explicit ChainView(juce::AudioProcessorValueTreeState& parameters);
    ~ChainView() override;

    void setModels(const Models& models, int selected);
    /// A circuit's live share of a block, its peak and its budget, drawn along the bottom of its block.
    struct Load { float level = 0, peak = 0, budget = 0; };
    void setLoads(const std::array<Load, slotCount>& loads);
    /// Why an empty slot cannot take anything now; its "+" greys out and says so.
    void setFull(const std::array<juce::String, slotCount>& reasons);
    juce::String getTooltip() override;
    void setOrder(const chain::Order& order);
    std::function<void(const chain::Order&)> onOrder;
    /// Follow the bypass parameters, which hosts and the detail view also move.
    void refresh();
    std::function<void(int)> onSelect;
    /// Empties a pedal slot from the cross on its block.
    std::function<void(int)> onClear;

    static constexpr int stripHeight = 112, slimStripHeight = 76;
    /// Landscape phones: a one-row strip with small knobs at its right, the editor's header on its left.
    void setSlimStrip(bool slim);
    int topStrip() const { return slim_ ? slimStripHeight : stripHeight; }
    static int heightFor(int width);
    /// Above zero the knobs end this far from the right edge, so the editor can group its quick rigs left of them.
    int knobsRightInset = 0;
    int knobsLeft() const { return inputKnob_.getX(); }
    static constexpr const char* titles[slotCount] = {"COMP", "DRIVE", "DIST", "GATE", "AMP", "MOD", "EQ", "WAH", "DELAY", "CAB", "ECHO", "REVERB"};

    void paint(juce::Graphics& g) override;
    void resized() override;
    void mouseDown(const juce::MouseEvent& event) override;
    void mouseDrag(const juce::MouseEvent& event) override;
    void mouseUp(const juce::MouseEvent& event) override;

private:
    static constexpr int blockHeight = 122;
    /// Below a desktop window's width the chain wraps onto rows and is played by touch.
    static bool narrow(int width) { return width < 1000; }
    /// Where each row of blocks starts, then the end.
    std::vector<int> rowStarts(const chain::Order& order) const;
    float loopHeader() const { return narrow(getWidth()) ? 34.0f : 18.0f; }
    /// The loop level knob, with its value beside it on touch.
    float loopKnobWidth() const { return loopHeader() + (narrow(getWidth()) ? 56.0f : 0.0f); }
    juce::Rectangle<float> blockBounds(int at, const chain::Order& order) const;
    juce::Rectangle<float> loopRow(const chain::Order& order) const;
    int nearest(juce::Point<float> point) const;
    chain::Order dropped(int slot, juce::Point<float> point) const;
    juce::Rectangle<float> bypassBounds(juce::Rectangle<float> block) const;
    juce::Rectangle<float> clearBounds(juce::Rectangle<float> block) const;
    static juce::Rectangle<float> cpuRingBounds(juce::Rectangle<float> block) { return {block.getX() + 4.0f, block.getBottom() - 22.0f, 18.0f, 18.0f}; }
    bool clearable(int slot) const { return slot < cab && slot != amp && models_[static_cast<size_t>(slot)].isNotEmpty(); }
    bool bypassed(int slot) const;
    void toggleBypass(int slot);

    juce::AudioProcessorValueTreeState& parameters_;
    VintageKnob inputKnob_{"INPUT", " dB"}, outputKnob_{"OUTPUT", " dB"};
    VintageKnob echoKnob_{"ECHO", " %"}, reverbKnob_{"REVERB", " %"};
    std::array<std::unique_ptr<juce::AudioProcessorValueTreeState::SliderAttachment>, 4> knobAttachments_;
    juce::Slider loopLevel_{juce::Slider::RotaryHorizontalVerticalDrag, juce::Slider::NoTextBox};
    std::unique_ptr<juce::AudioProcessorValueTreeState::SliderAttachment> loopLevelAttachment_;
    void placeLoopLevel();
    Models models_;
    std::array<Load, slotCount> loads_{};
    std::array<juce::String, slotCount> full_{};
    int selected_ = -1;
    chain::Order order_ = chain::defaultOrder, shown_ = chain::defaultOrder; // shown_: order_ with the drag dropped
    int pressed_ = -1, dragged_ = -1;
    bool slim_ = false;
    std::array<bool, slotCount> bypassed_{};
    std::array<float, 2> restoreLevels_{20.0f, 20.0f};
};

} // namespace livewdf
