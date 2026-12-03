#pragma once

#include "SuperSimplePowerAmp.h"

#include <array>
#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace wdf {
struct Circuit;
struct LiveWDFDocument;
} // namespace wdf

namespace livewdf {

/// An op-amp EQ's Light. Its biquad layers are derived, not fitted: the engine's own step is linearised around
/// the operating point (op-amps by their linear-region law, transistors at their bias), and every op-amp on all
/// paths from input to output closes a layer with that op-amp's rail clamp. A knob move derives again off the
/// audio thread, and the new layers fade in.
class EqLight {
public:
    using Moves = std::vector<std::pair<int, double>>;
    struct Model {
        SuperSimplePowerAmp layers;
        double inputDc = 0., outputDc = 0.;
        int fadeSamples = 1;
        /// Above 1 an op-amp off the series path (a gyrator) rails before the series ones, which Light cannot follow.
        double gyratorRatio = 0.;
        /// When a stage the layers cannot clamp (off the series path, or a transistor in a feedback loop) rails
        /// within the input's full scale, the linearised step itself plays, clamped at every such stage inside the loop.
        struct Loop {
            struct Net {
                std::vector<double> current, vce, inject;
                double currentD = 0., vceD = 0., currentSelf = 0., vceSelf = 0., out = 0., cutoff = 0., saturation = 0.;
                std::vector<double> currentBy, vceBy;  // by each transistor's held current
                double freeCurrent = 0., freeVce = 0., held = 0.;
            };
            size_t n = 0;
            std::vector<double> a, b, c, x, next;  // a column by column
            double d = 0.;
            std::vector<std::array<double, 3>> poles;  // state, low, high: op-amps rail on their pole
            std::vector<Net> nets;                     // a transistor held out of cutoff and saturation
            double step(double u) noexcept;
        };
        std::optional<Loop> loop;
    };

    /// The op-amps every path from the input to the output crosses, in signal order.
    static std::vector<std::string> seriesOpAmps(const wdf::LiveWDFDocument& doc);
    static std::optional<Model> derive(const wdf::Circuit& circuit, double rate, const Moves& pots, const Moves& varRes,
                                       const Moves& resistors, const std::vector<double>& sources, size_t input,
                                       double inputPeak, int output, const std::vector<std::string>& series, std::string& error);

    void offer(const Model& model);
    void clear();
    /// The output node's volts, or none before the first model arrives.
    std::optional<double> process(double inputVolts) noexcept;

private:
    std::mutex mutex_;
    std::atomic<bool> hasPending_{false};
    // The audio thread swaps pointers only; the model it lets go waits in `pending_` to be freed off it.
    std::unique_ptr<Model> pending_, current_, next_;
    int fade_ = 0;
};

} // namespace livewdf
