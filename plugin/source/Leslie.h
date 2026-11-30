#pragma once

#include <juce_dsp/juce_dsp.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace livewdf {

/// Rational tanh, unity slope at zero.
inline float softClip(float x) noexcept {
    x = std::clamp(x, -3.0f, 3.0f);
    return x * (27.0f + x * x) / (27.0f + 9.0f * x * x);
}

/// A rotary speaker as plain DSP: a crossover feeds a horn and a drum, each turning at its own speed; a rotor reaches the
/// two virtual mics as amplitude modulation and a Doppler delay, and the mics are the left and right outputs.
class Leslie {
public:
    void prepare(double sampleRate) {
        rate_ = static_cast<float>(std::max(sampleRate, 1.0));
        const int size = juce::nextPowerOfTwo(static_cast<int>(rate_ * 0.004f) + 4);
        mask_ = size - 1;
        for (size_t r = 0; r < rotors_.size(); ++r) {
            rotors_[r] = {std::vector<float>(static_cast<size_t>(size), 0.0f), 0.0f, slowHz[r]};
            rise_[r] = 1.0f - std::exp(-3.0f / (rate_ * spinSeconds[r]));
            fall_[r] = 1.0f - std::exp(-2.0f / (rate_ * spinSeconds[r]));
        }
        crossover_ = 1.0f - std::exp(-juce::MathConstants<float>::twoPi * 800.0f / rate_);
        low_ = {};
        position_ = 0;
    }

    void process(juce::dsp::AudioBlock<float> block, bool fast, float drive, float mix) noexcept {
        const size_t channels = std::min<size_t>(block.getNumChannels(), 2);
        const float gain = 1.0f + 5.0f * drive;
        for (size_t i = 0; i < block.getNumSamples(); ++i) {
            float input = 0.0f;
            for (size_t ch = 0; ch < channels; ++ch)
                input += block.getChannelPointer(ch)[i];
            const float driven = softClip(input / static_cast<float>(channels) * gain) / gain;
            low_[0] += crossover_ * (driven - low_[0]);
            low_[1] += crossover_ * (low_[0] - low_[1]);
            const std::array<float, 2> band{driven - low_[1], low_[1]};
            std::array<float, 2> wet{};
            for (size_t r = 0; r < rotors_.size(); ++r) {
                auto& rotor = rotors_[r];
                const float target = fast ? fastHz[r] : slowHz[r];
                rotor.speed += (target > rotor.speed ? rise_[r] : fall_[r]) * (target - rotor.speed);
                if ((rotor.phase += rotor.speed / rate_) >= 1.0f) rotor.phase -= 1.0f;
                const float angle = juce::MathConstants<float>::twoPi * rotor.phase, c = std::cos(angle), s = std::sin(angle);
                rotor.ring[static_cast<size_t>(position_)] = band[r];
                for (size_t mic = 0; mic < channels; ++mic) {
                    const float facing = 0.70710678f * (mic == 0 ? c + s : c - s);
                    const float read = static_cast<float>(position_ + mask_ + 1)
                        - (1.0f + delayMs[r] * 0.001f * rate_ * (1.0f - facing));
                    const int index = static_cast<int>(read);
                    const float earlier = rotor.ring[static_cast<size_t>(index & mask_)];
                    const float delayed = earlier + (read - static_cast<float>(index))
                        * (rotor.ring[static_cast<size_t>((index + 1) & mask_)] - earlier);
                    wet[mic] += (1.0f + depth[r] * facing) * delayed;
                }
            }
            position_ = (position_ + 1) & mask_;
            for (size_t ch = 0; ch < channels; ++ch) {
                auto& sample = block.getChannelPointer(ch)[i];
                sample += mix * (wet[ch] - sample);
            }
        }
    }

private:
    // Horn, then drum.
    static constexpr std::array<float, 2> slowHz{0.8f, 0.7f}, fastHz{6.7f, 5.8f}, spinSeconds{1.0f, 4.0f},
        delayMs{0.5f, 0.4f}, depth{0.7f, 0.3f};
    struct Rotor {
        std::vector<float> ring;
        float phase = 0.0f, speed = 0.0f;
    };
    std::array<Rotor, 2> rotors_;
    std::array<float, 2> rise_{}, fall_{}, low_{};
    float rate_ = 48000.0f, crossover_ = 0.0f;
    int mask_ = 0, position_ = 0;
};

} // namespace livewdf
