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
    double process(double x, double control, int color) noexcept { return step(x, lag(control), control, color); }
    /// The photocell's lag alone: the control in the table's units, 0 to 1.
    double lag(double control) noexcept;
    /// process() after the lag.
    double step(double x, double c, double control, int color) noexcept;

    /// The fit's derivative: while `tape` is set step() records every sample (colour 0); backward() walks the tape from the
    /// end, given dL/dy per sample, and adds dL/d of the fitted values to `gradient` in this order: knots, offsets, Nyquist
    /// gains, signal k, signal q, then g, input gain, dry, thump gain, highpass pole, highpass gain, then (b0, b1, b2, a1, a2)
    /// of the in, out and three thump biquads, then the out curve.
    std::vector<double>* tape = nullptr;
    size_t gradientSize() const { return knots_.size() + 4 * offsets_.size() + 6 + 25 + outCurve_.size(); }
    void backward(const double* gy, std::vector<double>& gradient) const;

    static constexpr int colors = 2;
    std::vector<std::string> lfoParts;
    std::string lfoOutput, colorSwitch;

private:
    static constexpr int tableSize = 256;
    struct Biquad {
        double b0 = 1., b1 = 0., b2 = 0., a1 = 0., a2 = 0., z1 = 0., z2 = 0.;
        double process(double x) noexcept;
    };
    struct Sweep {
        double a, at, slope;  // at: the place on the stage's table; slope: da/d(c + k m + q m^2), 0 where clamped
    };
    Sweep sweep(size_t stage, double c, double m) const noexcept;

    double lo_ = 0., hi_ = 1., highPassHz_ = 0., highPassGain_ = 1., attackSeconds_ = 0., releaseSeconds_ = 0., attackKeep_ = 0.,
           releaseKeep_ = 0., lagGamma_ = 1., light_ = 0.;
    int tap_ = 0;
    std::array<double, colors> g_{}, inputGain_{}, thumpGain_{}, dry_{};
    std::vector<double> knots_, offsets_, nyquist_, signalK_, signalQ_, table_, tableSlope_, d_, f_, h_, s_, m_;
    std::string outKnob_;
    std::vector<double> outCurve_;
    double outDefault_ = .5;
    const std::atomic<float>* outPosition_ = nullptr;
    Biquad in_, out_;
    std::array<Biquad, 3> thump_;
};

} // namespace livewdf
