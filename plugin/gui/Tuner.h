#pragma once

#include <juce_dsp/juce_dsp.h>
#include "DualOscilloscope.h"

#include <array>
#include <functional>
#include <memory>
#include <vector>

namespace livewdf {

/// A pedal tuner on the DI input. The audio thread only copies the input into the FIFO while the tuner is open; the
/// pitch is found here on the message thread with McLeod's normalised square difference function over ~85 ms.
class Tuner final : public juce::Component, private juce::Timer {
public:
    explicit Tuner(const ScopeAudioBuffer& input);
    void setSampleRate(double rate) { if (rate > 0.0) sampleRate_ = rate; }
    std::function<void()> onClose;

    void paint(juce::Graphics& g) override;
    void resized() override;
    bool keyPressed(const juce::KeyPress& key) override;
    void visibilityChanged() override;

private:
    void timerCallback() override;
    float detectHz();
    double midi() const;

    const ScopeAudioBuffer& input_;
    double sampleRate_ = 48000.0;
    std::vector<float> samples_, correlation_;
    std::unique_ptr<juce::dsp::FFT> fft_;
    std::array<double, 3> recent_{};
    int recentCount_ = 0, silentFrames_ = 0;
    double note_ = -1.0; // MIDI note at A4 = 440 Hz, fractional; below zero: no pitch
    float strobe_ = 0.0f;
    juce::Slider reference_{juce::Slider::IncDecButtons, juce::Slider::TextBoxLeft};
};

} // namespace livewdf
