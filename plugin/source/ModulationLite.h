#pragma once

#include "FittedRate.h"

#include <array>
#include <atomic>
#include <string>
#include <vector>

namespace livewdf {

/// A modulation device's Lite: the circuit's own LFO part keeps running exactly (the processor solves it as a small
/// circuit cut from the document) and its control voltage drives a fitted audio path. Input biquad and per-Color gain,
/// first-order stages whose coefficients follow the control through a table, a delay-free feedback loop from the tap
/// stage, a dry tap after the in-loop highpass (stage 0), the LFO thump, output biquad.
class ModulationLite {
public:
    bool load(const std::string& json, double rate = fittedRate);
    void prepare(double sampleRate);
    void reset() noexcept;
    void bindKnob(const std::string& part, const std::atomic<float>* position);
    /// x in full-scale input units, control in volts, color 0 or 1; returns full-scale output units.
    double process(double x, double control, int color) noexcept;

    static constexpr int colors = 2;
    std::vector<std::string> lfoParts;
    std::string lfoOutput, colorSwitch;

private:
    static constexpr int tableSize = 256;
    struct Biquad {
        double b0 = 1., b1 = 0., b2 = 0., a1 = 0., a2 = 0., z1 = 0., z2 = 0.;
        double process(double x) noexcept;
    };

    double lo_ = 0., hi_ = 1., highPassHz_ = 0., highPassGain_ = 1., attackSeconds_ = 0., releaseSeconds_ = 0., attackKeep_ = 0.,
           releaseKeep_ = 0., lagGamma_ = 1., light_ = 0.;
    int tap_ = 0;
    std::array<double, colors> g_{}, inputGain_{}, thumpGain_{}, dry_{};
    std::vector<double> knots_, offsets_, nyquist_, signalK_, signalQ_, table_, d_, f_, h_, s_, m_;
    std::string outKnob_;
    std::vector<double> outCurve_;
    double outDefault_ = .5;
    const std::atomic<float>* outPosition_ = nullptr;
    Biquad in_, out_;
    std::array<Biquad, 3> thump_;
};

} // namespace livewdf
