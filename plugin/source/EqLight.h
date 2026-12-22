#pragma once

#include "SuperSimplePowerAmp.h"
#include "wdf/RuntimeKernels.h"

#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace wdf {
struct Circuit;
} // namespace wdf

namespace livewdf {

/// An op-amp EQ's Light. It is derived, not fitted: the engine's own step is linearised around the operating point
/// (op-amps by their linear-region law, transistors at their bias), and every op-amp keeps its slew rate and rails.
/// A knob move derives again off the audio thread, and the new step fades in.
class EqLight {
public:
    using Moves = std::vector<std::pair<int, double>>;
    struct Model {
        SuperSimplePowerAmp layers;  // warpCorrection's
        double inputDc = 0., outputDc = 0.;
        int fadeSamples = 1;
        struct Limit {
            size_t pole;
            double low, high, slew, held;
            std::vector<double> pushes;
        };
        /// The step's Jacobian in the engine kernels' panels: from the states and the input to the next states and the output.
        std::vector<wdf::detail::TransferPanel> panels;
        std::vector<int> order;
        std::vector<double> values, state, next;
        size_t input = 0;
        std::vector<Limit> limits;
        double step(double volts) noexcept;
    };

    static std::unique_ptr<Model> derive(const wdf::Circuit& circuit, double rate, const Moves& pots, const Moves& varRes,
                                       const Moves& resistors, const std::vector<double>& sources, size_t input,
                                       int output, std::string& error);
    /// One FIR layer that takes the circuit at `rate` to its analog response near Nyquist, from the same linearisation.
    static std::unique_ptr<Model> warpCorrection(const wdf::Circuit& circuit, double rate, const Moves& pots,
                                                 const Moves& varRes, const Moves& resistors,
                                                 const std::vector<double>& sources, size_t input, int output,
                                                 std::string& error);

    void offer(const Model& model);
    void clear();
    /// After a failed derivation Full takes over: it fades in over one fade.
    void drop();
    /// How much of Full the caller mixes into `process`'s volts while it takes over.
    double fullShare() const noexcept { return fullShare_; }
    /// The output node's volts, or none before the first model arrives.
    std::optional<double> process(double inputVolts) noexcept;
    /// `process` over a block in place, with Full mixed in by `fullShare`: the layers play a chunk at a time.
    void process(float* samples, int frames) noexcept;

private:
    void take() noexcept;
    double step(double volts, double fresh) noexcept;
    std::mutex mutex_;
    std::atomic<bool> hasPending_{false}, drop_{false};
    // The audio thread swaps pointers only; the model it lets go waits in `pending_` to be freed off it.
    std::unique_ptr<Model> pending_, current_, next_;
    int fade_ = 0, leaving_ = 0;
    double fullShare_ = 0.;
};

} // namespace livewdf
