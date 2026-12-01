#pragma once

#include <array>
#include <string>
#include <vector>

namespace livewdf {

/// A dynamics device's fitted sidechain. Light keeps the audio path and the gain element exact and drops the
/// heavy sidechain circuit; this drives the rail left on the gain element's control pin from the sense pin's
/// voltage one sample earlier: high-pass and peak biquads, gain into a tanh clip, a full-wave rectifier with a
/// soft diode drop, an attack/release peak detector and a monotone piecewise-linear map to control volts.
class DynamicsLight {
public:
    bool load(const std::string& json);
    void prepare(double sampleRate) noexcept;
    void reset() noexcept;
    double process(double input) noexcept;
    int knobIndex(const std::string& name) const noexcept;
    void setKnob(int index, float position) noexcept;

    double quiescentVolts() const noexcept { return quiescent_; }

    double sense = 0.;
    std::vector<std::string> removed;
    std::string controlPart, sensePart;
    int controlPin = 0, sensePin = 0;

private:
    static constexpr int tablePoints = 17;
    struct Biquad {
        double b0 = 1., b1 = 0., b2 = 0., a1 = 0., a2 = 0., z1 = 0., z2 = 0.;
        double process(double x) noexcept;
    };
    /// Attack and release seconds, sidechain gain or peak gain, sampled at evenly spaced positions of the knob
    /// that sets it.
    struct Law {
        std::string knob;
        std::array<double, tablePoints> values{};
        int points = 1;
        float position = 0.f;
        double at() const noexcept;
    };

    Biquad highPass_, peak_;
    double highPassHz_ = 30., highPassQ_ = .707, peakHz_ = 1000., peakQ_ = .7;
    double clip_ = 1., diode_ = .6, sharpness_ = 20., quiescent_ = 0.;
    std::vector<double> knots_, slopes_;
    std::array<Law, 4> laws_{};
    double rate_ = 48000., attackMix_ = 1., releaseMix_ = 1., gain_ = 1., level_ = 0.;
    void update() noexcept;
};

} // namespace livewdf
