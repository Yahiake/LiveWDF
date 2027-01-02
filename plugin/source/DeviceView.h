#pragma once

// A device's front panel, played: its look from DevicePicture, each `control` bound to the circuit's knob or switch of
// that label. `placesPot` and `placesSwitch` tell which controls the panel has, so the host component shows the others.

#include "PluginProcessor.h"

#include <functional>
#include <memory>
#include <utility>
#include <vector>

namespace livewdf {

class DeviceView final : public juce::Component, public juce::TooltipClient {
public:
    DeviceView() { setBufferedToImage(true); }
    ~DeviceView() override { releaseNote(); }

    std::function<void(int group, int position)> throwSwitch;
    std::function<int(int group)> switchPosition;
    LiveMidi::Fifo* midi = nullptr;

    /// Binds `name`'s panel to the circuit's controls; false for a device without a playable panel.
    bool show(const juce::String& name, const LiveWDFPluginProcessor& circuit, const wdf::LiveWDFDocument& doc,
              juce::AudioProcessorValueTreeState& parameters);
    void clear();
    bool placesPot(int group) const;
    bool placesSwitch(int group) const;
    /// The panel's knob for this pot reads and resets as its card does.
    void readAs(int pot, const juce::Slider& card);
    /// Writes the recalled preset's number on the panel's display, blank for -1.
    void showPreset(int index);
    /// Draws the controls where the circuit has them.
    void refresh();

    void paint(juce::Graphics& g) override;
    void resized() override;
    void mouseDown(const juce::MouseEvent& event) override;
    void mouseDrag(const juce::MouseEvent& event) override;
    void mouseUp(const juce::MouseEvent&) override { releaseNote(); }
    juce::String getTooltip() override;

private:
    struct Control {
        juce::var item;
        juce::String type, caption;
        int pot = -1, throws = 2;
        bool bend = false, flip = false;  // flip: the first option lies at the top or right
        std::vector<int> switches;
        std::vector<std::pair<int, int>> sets;  // switch groups and the positions a press puts them in
        juce::StringArray steps;
        /// Where an option lies on the drawn switch, and back.
        int place(int position) const { return flip ? throws - 1 - position : position; }
        std::unique_ptr<juce::Slider> knob;
        std::unique_ptr<juce::AudioProcessorValueTreeState::SliderAttachment> attachment;
    };
    void addKnob(Control& control, const LiveWDFPluginProcessor& circuit, juce::AudioProcessorValueTreeState& parameters);
    juce::Rectangle<float> boundsOf(const Control& control) const;
    Control* controlAt(juce::Point<float> at);
    bool met(const Control& control) const;
    void set(Control& control, const char* property, const juce::var& value);
    void playNote(Control& control, int note);
    void releaseNote();

    juce::var look_;
    std::vector<Control> controls_;
    int note_ = -1;
};

}  // namespace livewdf
