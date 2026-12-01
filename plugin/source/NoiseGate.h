#pragma once

#include <juce_dsp/juce_dsp.h>

#include <algorithm>
#include <array>
#include <cmath>

namespace livewdf {

/// A guitar noise gate as plain DSP, with no lookahead: the detector high-passes each channel at 100 Hz and follows the
/// louder one's peak. The gate opens above the threshold and closes once the peak has stayed 6 dB below it for the hold;
/// the gain rises in about a millisecond and falls in a straight line in dB to the range, so it never steps.
class NoiseGate {
public:
    void prepare(double sampleRate) {
        rate_ = static_cast<float>(std::max(sampleRate, 1.0));
        highPass_ = std::exp(-juce::MathConstants<float>::twoPi * 100.0f / rate_);
        peakFall_ = std::exp(-1.0f / (rate_ * 0.02f));
        rise_ = 1.0f - std::exp(-1.0f / (rate_ * 0.0005f));
        holdSamples_ = static_cast<int>(rate_ * 0.04f);
        previous_ = filtered_ = {};
        peak_ = 0.0f;
        gain_ = 1.0f;
        open_ = true;
        held_ = 0;
    }

    /// Release is the time the gain takes to fall 60 dB; range is how far it falls when closed.
    void process(juce::dsp::AudioBlock<float> block, float thresholdDb, float releaseMs, float rangeDb) noexcept {
        const size_t channels = std::min<size_t>(block.getNumChannels(), 2);
        const float openAt = juce::Decibels::decibelsToGain(thresholdDb), closeAt = openAt * 0.5f;
        const float floor = juce::Decibels::decibelsToGain(-rangeDb, -200.0f);
        const float fall = std::pow(0.001f, 1.0f / (rate_ * std::max(releaseMs, 1.0f) * 0.001f));
        for (size_t i = 0; i < block.getNumSamples(); ++i) {
            float level = 0.0f;
            for (size_t ch = 0; ch < channels; ++ch) {
                const float x = block.getChannelPointer(ch)[i];
                filtered_[ch] = highPass_ * (filtered_[ch] + x - previous_[ch]);
                previous_[ch] = x;
                level = std::max(level, std::abs(filtered_[ch]));
            }
            peak_ = std::max(level, peak_ * peakFall_);
            if (peak_ > (open_ ? closeAt : openAt)) {
                open_ = true;
                held_ = holdSamples_;
            } else if (held_ > 0) {
                --held_;
            } else {
                open_ = false;
            }
            const float target = open_ ? 1.0f : floor;
            gain_ = gain_ < target ? gain_ + rise_ * (target - gain_) : std::max(target, gain_ * fall);
            for (size_t ch = 0; ch < channels; ++ch)
                block.getChannelPointer(ch)[i] *= gain_;
        }
    }

private:
    std::array<float, 2> previous_{}, filtered_{};
    float rate_ = 48000.0f, highPass_ = 0.0f, peakFall_ = 0.0f, rise_ = 0.0f, peak_ = 0.0f, gain_ = 1.0f;
    int holdSamples_ = 0, held_ = 0;
    bool open_ = true;
};

} // namespace livewdf
