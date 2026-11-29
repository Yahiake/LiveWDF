#pragma once

#include <juce_audio_processors/juce_audio_processors.h>
#include "gui/VintageKnob.h"

#include <array>
#include <functional>
#include <memory>

namespace livewdf {

/// The rig as one signal path, IN -> Comp -> Drive -> Dist -> Gate -> Amp -> Mod -> EQ -> Cab -> Echo -> Reverb -> OUT,
/// under a strip of the chain-level controls. Narrow widths wrap the path onto
/// two rows, the circuits up to the amp first, joined by a return line.
class ChainView final : public juce::Component {
public:
    enum Slot { compressor, overdrive, distortion, gate, amp, modulation, eq, cab, echo, reverb, slotCount };
    using Models = std::array<juce::String, slotCount>; // empty: nothing in a circuit slot

    explicit ChainView(juce::AudioProcessorValueTreeState& parameters);
    ~ChainView() override;

    void setModels(const Models& models, int selected);
    /// Follow the bypass parameters, which hosts and the detail view also move.
    void refresh();
    std::function<void(int)> onSelect;

    static constexpr int stripHeight = 80;
    static int heightFor(int width) { return stripHeight + (narrow(width) ? 2 * blockHeight + 90 : blockHeight + 16); }
    static constexpr const char* titles[slotCount] = {"COMP", "DRIVE", "DIST", "GATE", "AMP", "MOD", "EQ", "CAB", "ECHO", "REVERB"};

    void paint(juce::Graphics& g) override;
    void resized() override;
    void mouseUp(const juce::MouseEvent& event) override;

private:
    static constexpr int blockHeight = 104;
    static bool narrow(int width) { return width < 600; }
    juce::Rectangle<float> blockBounds(int slot) const;
    static juce::Rectangle<float> bypassBounds(juce::Rectangle<float> block);
    bool bypassed(int slot) const;
    void toggleBypass(int slot);

    juce::AudioProcessorValueTreeState& parameters_;
    VintageKnob inputKnob_{"INPUT", " dB"}, outputKnob_{"OUTPUT", " dB"};
    VintageKnob echoKnob_{"ECHO", " %"}, reverbKnob_{"REVERB", " %"};
    juce::TextButton cabButton_{"CAB"};
    std::array<std::unique_ptr<juce::AudioProcessorValueTreeState::SliderAttachment>, 4> knobAttachments_;
    std::unique_ptr<juce::AudioProcessorValueTreeState::ButtonAttachment> cabAttachment_;
    Models models_;
    int selected_ = -1;
    std::array<bool, slotCount> bypassed_{};
    std::array<float, 2> restoreLevels_{20.0f, 20.0f};
};

} // namespace livewdf
