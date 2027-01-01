#pragma once

// Halfband IIR Antialiasing Oversampler for LiveWDF.
//
// Cleanroom C++ port of PedalKernel's minimum-latency oversampler
// (`pedalkernel-rt/src/oversampling.rs`).
//
// Nonlinear circuit stages (diode clippers, saturated op-amp rails, BJT/JFET/MOSFET
// overdrive, tube clipping) generate high-frequency harmonic content that folds
// back across the Nyquist boundary at base sample rates (44.1 kHz / 48 kHz), causing
// inharmonic digital aliasing.
//
// This class provides a zero-latency / minimum-phase oversampler that:
//   1. Upsamples the input signal by inserting zeros (zero-stuffing) and anti-imaging filtering
//   2. Evaluates the nonlinear stage or engine at 2x or 4x oversampled rate
//   3. Anti-alias filters and decimates back to the base rate
//
// The filters are elliptic half-bands built from two all-pass branches,
// H(z) = (A0(z^2) + z^-1 A1(z^2)) / 2, the polyphase IIR design of HIIR (Laurent de Soras) and
// JUCE's filterHalfBandPolyphaseIIR: flat to 21.6 kHz at 48 kHz, 90 dB down from 26.4 kHz.
// 4x adds a wide half-band at the 4x rate under the 2x one stretched to z^2, the usual two-stage
// cascade run at the top rate. Both keep exact unity DC gain.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace wdf {

inline constexpr double kHalfBandPi = 3.14159265358979323846;

/// Oversampling factor options.
enum class OversamplingFactor {
    X1 = 1,
    X2 = 2,
    X4 = 4,
};

/// Half-band lowpass at the oversampled rate, one sample in and one out.
class HalfBandFilter {
public:
    HalfBandFilter() = default;
    explicit HalfBandFilter(OversamplingFactor factor) {
        configure(factor);
    }

    void configure(OversamplingFactor factor) {
        // HIIR PolyphaseIir2Designer::compute_coefs: 90 dB, transition 0.05 and 0.2 of the stage's rate.
        static constexpr std::array<double, 7> narrow{0.045728148016233122, 0.16808754571240941, 0.33250111173947311,
                                                      0.50448575028293263, 0.66320202241939952, 0.80378086791112258,
                                                      0.93385580374462795};
        static constexpr std::array<double, 4> wide{0.04955103531301993, 0.19357032634740401, 0.42673668875647364,
                                                    0.76707007281308137};
        stages_.clear();
        if (factor == OversamplingFactor::X2)
            stages_.push_back({{narrow.begin(), narrow.end()}});
        if (factor == OversamplingFactor::X4) {
            stages_.push_back({{wide.begin(), wide.end()}});
            stages_.push_back({{narrow.begin(), narrow.end()}, 2});
        }
        reset();
    }

    inline double process(double input) noexcept {
        for (auto& stage : stages_)
            input = stage.phases[phase_ % stage.phases.size()].process(stage.coefs, input);
        ++phase_;
        return input;
    }

    void reset() noexcept {
        phase_ = 0;
        for (auto& stage : stages_)
            for (auto& phase : stage.phases)
                phase.state.assign(stage.coefs.size(), {}), phase.lastInput = 0.0;
    }

private:
    struct Branches {
        // [x1, x2, y1, y2] per all-pass section; even sections are A0, odd ones A1.
        std::vector<std::array<double, 4>> state;
        double lastInput = 0.0;

        double process(const std::vector<double>& coefs, double input) noexcept {
            double branch[2] = {input, lastInput};
            lastInput = input;
            for (size_t i = 0; i < coefs.size(); ++i) {
                auto& s = state[i];
                double& x = branch[i & 1];
                const double y = coefs[i] * (x - s[3]) + s[1];
                s[1] = s[0];
                s[0] = x;
                s[3] = s[2];
                // Flush subnormals to prevent x86 CPU performance degradation
                s[2] = (std::abs(y) < 1.0e-15) ? 0.0 : y;
                x = s[2];
            }
            return 0.5 * (branch[0] + branch[1]);
        }
    };
    // A stage stretched to z^stretch runs one copy of its branches per phase.
    struct Stage {
        std::vector<double> coefs;
        size_t stretch = 1;
        std::vector<Branches> phases{stretch};
    };
    std::vector<Stage> stages_;
    size_t phase_ = 0;
};

/// High-performance minimum-latency oversampler wrapping an arbitrary nonlinear callable.
class HalfBandOversampler {
public:
    explicit HalfBandOversampler(OversamplingFactor factor = OversamplingFactor::X2)
        : factor_(factor),
          upsampleFilter_(factor),
          downsampleFilter_(factor) {}

    void setFactor(OversamplingFactor factor) {
        if (factor != factor_) {
            factor_ = factor;
            upsampleFilter_.configure(factor);
            downsampleFilter_.configure(factor);
        }
    }

    OversamplingFactor factor() const noexcept { return factor_; }

    size_t ratio() const noexcept {
        return static_cast<size_t>(factor_);
    }

    /// Process a single base-rate sample through the oversampled processing stage.
    /// `func` is called `ratio()` times with the oversampled input sample.
    template <typename Func>
    inline double process(double input, Func&& func) {
        const size_t r = ratio();
        if (r == 1) {
            return func(input);
        }

        // Decimate: the last filtered sample is the downsampled output
        double lastOut = 0.0;
        for (size_t i = 0; i < r; ++i)
            lastOut = down(func(up(input, i)));
        return lastOut;
    }

    /// `process()` taken apart, so a second channel can step inside the first one's `func`: the `i`th oversampled
    /// input of a base-rate sample, and one oversampled output back.
    double up(double input, size_t i) {
        // Insert zeros between samples, scaled by the ratio to keep unity gain.
        return upsampleFilter_.process(i == 0 ? input * static_cast<double>(ratio()) : 0.0);
    }
    double down(double output) { return downsampleFilter_.process(output); }

    /// Process a contiguous buffer of samples.
    template <typename Func>
    void processBlock(const double* input, double* output, size_t numSamples, Func&& func) {
        for (size_t i = 0; i < numSamples; ++i) {
            output[i] = process(input[i], func);
        }
    }

    void reset() noexcept {
        upsampleFilter_.reset();
        downsampleFilter_.reset();
    }

private:
    OversamplingFactor factor_ = OversamplingFactor::X2;
    HalfBandFilter upsampleFilter_;
    HalfBandFilter downsampleFilter_;
};

}  // namespace wdf
