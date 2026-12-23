#pragma once

#include <juce_dsp/juce_dsp.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>

namespace livewdf {

/// The Boss NS-2's suppressor as plain DSP, built from its circuit (ET 7510452000) with the diode, leak and level
/// constants fitted to that circuit's renders. The detector is IC2a: a 72 Hz coupling high-pass, then a gain of
/// 1 + Zf/Zg with the Threshold rheostat and 100 pF in Zf, so a low threshold also weights the highs less, and its
/// output stops at about 2 V. Its full-wave peak charges C19 through a 1SS133 and 220 ohms, the Decay rheostat drains C19
/// towards a rail under the VCA's zero and a diode to a rail above it rounds the top. The VCA's gain is linear in C19's
/// voltage, so the gain falls with the level to nothing about 12 dB under fully open and then it shuts, and a louder
/// note takes longer to decay shut.
class NoiseGate {
public:
    /// Threshold as the 1 kHz sine peak in dBFS where the gate starts to open, at mid Decay.
    static float thresholdDb(float threshold) noexcept {
        constexpr double w = juce::MathConstants<double>::twoPi * 1e3;
        const double rf = feedbackOhms(threshold);
        const auto zf = rf / std::complex<double>(1.0, w * rf * 100e-12), zg = std::complex<double>(220.0, -1.0 / (w * 10e-6));
        return static_cast<float>(20.0 * std::log10(0.530 / (inputVolts * std::abs(1.0 + zf / zg))));
    }

    /// Decay as C19's release time constant in ms.
    static float decayMs(float decay) noexcept { return static_cast<float>(1e3 * c19 / (1.0 / decayOhms(decay) + leakSiemens)); }

    void prepare(double sampleRate) {
        rate_ = std::max(sampleRate, 1.0);
        static const auto table = [] {
            std::array<float, 1024> amps{};
            for (size_t i = 0; i < amps.size(); ++i)
                amps[i] = chargeAmps(maxDrop * static_cast<double>(i) / static_cast<double>(amps.size() - 1));
            return amps;
        }();
        charge_ = table;
        coupling_ = ground_ = feedback_ = {};
        held_ = floorVolts;
        muted_ = 0.0f;
    }

    void process(juce::dsp::AudioBlock<float> block, float threshold, float decay, bool mute) noexcept {
        const size_t channels = std::min<size_t>(block.getNumChannels(), 2);
        const auto warp = [&](double ohms, double farads) {
            return static_cast<float>(std::tan(std::min(0.5 / (ohms * farads * rate_), 1.4)));
        };
        const double rf = feedbackOhms(threshold), dt = 1.0 / rate_, drain = 1.0 / decayOhms(decay) + leakSiemens;
        const float couplingG = warp(47e3, 47e-9), groundG = warp(220.0, 10e-6), feedbackG = warp(rf, 100e-12);
        const float gain = static_cast<float>(rf / 220.0), step = static_cast<float>(dt / c19);
        const float toTable = static_cast<float>(static_cast<double>(charge_.size() - 1) / maxDrop);
        const float fall = static_cast<float>(std::exp(-dt * drain / c19));
        const float settle = static_cast<float>((floorVolts / decayOhms(decay) + leakVolts * leakSiemens) / drain);
        const float ceilingStep = static_cast<float>(diodeAmps * dt / (c19 * diodeVolts));
        const float muteFall = static_cast<float>(std::exp(-dt / 0.01));  // switches in 10 ms, without a click
        const auto lowPass = [](float x, float g, float& s) {
            const float v = (g * x + s) / (1.0f + g);
            s = 2.0f * v - s;
            return v;
        };
        for (size_t i = 0; i < block.getNumSamples(); ++i) {
            float peak = 0.0f;
            for (size_t ch = 0; ch < channels; ++ch) {
                const float x = inputVolts * block.getChannelPointer(ch)[i];
                const float coupled = x - lowPass(x, couplingG, coupling_[ch]);
                const float grounded = coupled - lowPass(coupled, groundG, ground_[ch]);
                peak = std::max(peak, std::min(std::abs(coupled + gain * lowPass(grounded, feedbackG, feedback_[ch])), clipVolts));
            }
            if (const float drop = (peak - held_) * toTable; drop > 0.0f) {
                const size_t at = std::min(static_cast<size_t>(drop), charge_.size() - 2);
                held_ += step * (charge_[at] + (drop - static_cast<float>(at)) * (charge_[at + 1] - charge_[at]));
            }
            held_ = settle + (held_ - settle) * fall;
            if (held_ > ceilingVolts - 0.3f)  // the ceiling diode alone over one sample, solved exactly
                held_ = ceilingVolts - diodeVolts * std::log(std::exp((ceilingVolts - held_) / diodeVolts) + ceilingStep);
            muted_ = (mute ? 1.0f : 0.0f) + (muted_ - (mute ? 1.0f : 0.0f)) * muteFall;
            const float g = openGain * std::clamp(held_, 1e-5f, 1.6f) * (1.0f - muted_);
            for (size_t ch = 0; ch < channels; ++ch)
                block.getChannelPointer(ch)[i] *= g;
        }
    }

private:
    static constexpr double c19 = 4.7e-6, maxDrop = 4.0, leakSiemens = 3.961e-6, diodeAmps = 6.15e-11;
    // Volts from the VCA's zero; the leak is fitted, the rails are 4.2 and 5.05 V against the 4.5 V reference.
    static constexpr float inputVolts = 0.8232f, floorVolts = -0.3096f, ceilingVolts = 0.5963f, leakVolts = 0.1727f;
    static constexpr float diodeVolts = 0.04048f, openGain = 0.8330f, clipVolts = 2.0f;

    static double taper(double p) noexcept {  // the factory pots' track, 15 % at half travel
        if (p <= 0.0 || p >= 1.0)
            return std::clamp(p, 0.0, 1.0);
        const double odds = std::pow(p / (1.0 - p), 1.78);
        return 0.15 * odds / (0.85 + 0.15 * odds);
    }
    /// 2.2k and the 1MC Threshold rheostat (clockwise is less), with the 1.82M the circuit's IC2a shows across them.
    static double feedbackOhms(float threshold) noexcept {
        const double r = 2.2e3 + std::max(taper(1.0 - threshold), 1e-4) * 1e6;
        return r * 1.82e6 / (r + 1.82e6);
    }
    /// R29 and the 250KA Decay rheostat.
    static double decayOhms(float decay) noexcept { return 4.7e3 + std::max(taper(decay), 1e-4) * 250e3; }
    /// The current through the rectifier's diode and 220 ohms with `volts` across both.
    static float chargeAmps(double volts) noexcept {
        double low = 0.0, high = volts / 220.0;
        for (int i = 0; i < 50; ++i) {
            const double mid = 0.5 * (low + high);
            (mid * 220.0 + diodeVolts * std::log1p(mid / diodeAmps) > volts ? high : low) = mid;
        }
        return static_cast<float>(low);
    }

    std::array<float, 1024> charge_{};
    std::array<float, 2> coupling_{}, ground_{}, feedback_{};
    double rate_ = 48000.0;
    float held_ = floorVolts, muted_ = 0.0f;
};

} // namespace livewdf
