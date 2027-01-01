#pragma once

#include "EqMotion.h"
#include "EqNetwork.h"
#include "HostDisplay.h"
#include "SuperSimplePowerAmp.h"

#include <atomic>
#include <complex>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace wdf {
struct Circuit;
struct LiveWDFDocument;
} // namespace wdf

namespace livewdf {

/// x = (zI - A)^-1 b, where A has `below` diagonals under the main one and `b` may have several columns.
std::vector<std::complex<double>> resolvent(const std::vector<double>& a, const std::vector<double>& b, size_t n, std::complex<double> z,
                                            size_t below = std::numeric_limits<int>::max());
/// To one diagonal under the main one, `rows` the outputs' that go with the states.
void toHessenberg(std::vector<double>& a, std::vector<double>& b, std::span<double* const> rows, size_t n);

/// An op-amp EQ's Light. Its biquad layers are derived, not fitted: the engine's own step is linearised around
/// the operating point (op-amps by their linear-region law, transistors at their bias), and every op-amp on all
/// paths from input to output closes a layer with that op-amp's rail clamp. A knob move derives again off the
/// audio thread, and the new layers fade in.
class EqLight {
public:
    static constexpr int chunk = SuperSimplePowerAmp::chunk, warpTaps = 128;
    using Moves = std::vector<std::pair<int, double>>;
    /// Raise it when a circuit derives differently, so no session plays a Lite saved before that.
    static constexpr int version = 3;
    struct Model {
        SuperSimplePowerAmp layers;
        double inputDc = 0., outputDc = 0.;
        int fadeSamples = 1;
        /// Above 1 an op-amp off the series path (a gyrator) rails before the series ones, which Light cannot follow.
        double gyratorRatio = 0.;
        /// All of the above, so a saved model is built again bit for bit; none when they make no model.
        std::vector<double> numbers;
        /// The knobs, the switches' contacts and the top end correction it is for.
        struct At { std::vector<double> knobs, throws, taps; } at = {};
        static std::unique_ptr<Model> from(std::vector<double> numbers);
    };

    /// The op-amps every path from the input to the output crosses, in signal order.
    static std::vector<std::string> seriesOpAmps(const wdf::LiveWDFDocument& doc);
    /// `warp`, when it plays, is folded into the model's own FIR.
    static std::unique_ptr<Model> derive(const wdf::Circuit& circuit, double rate, const Moves& pots, const Moves& varRes,
                                       const Moves& resistors, const std::vector<double>& sources, size_t input,
                                       int output, const std::vector<std::string>& series, std::string& error, const EqNetwork* network = nullptr,
                                       const Model* warp = nullptr);
    /// The circuit's step around its operating point, from the engine itself; `network` takes its place in the rest.
    static std::optional<LinearStep> engineStep(const wdf::Circuit& circuit, double rate, const Moves& pots, const Moves& varRes, const Moves& resistors,
                                                const std::vector<double>& sources, size_t input, int output, std::string& error,
                                                const std::atomic<bool>* cancelled = nullptr);
    /// One FIR layer that takes the circuit at `rate` to its analog response near Nyquist, from the same linearisation.
    static std::unique_ptr<Model> warpCorrection(const wdf::Circuit& circuit, double rate, const Moves& pots,
                                                 const Moves& varRes, const Moves& resistors,
                                                 const std::vector<double>& sources, size_t input, int output,
                                                 std::string& error, const std::atomic<bool>* cancelled = nullptr, const EqNetwork* network = nullptr);
    /// The response of the circuit's step at `rate`, with `warp` after it when that plays; none when it does not linearise.
    static std::optional<EqCurve> curve(const wdf::Circuit& circuit, double rate, const Moves& pots, const Moves& varRes,
                                        const Moves& resistors, const std::vector<double>& sources, size_t input, int output,
                                        const Model* warp, const std::atomic<bool>& cancelled, const EqNetwork* network = nullptr);

    void offer(const Model& model, Model::At at);
    /// `motion` plays while the knobs are not where the model is for; none when there is none for these switches.
    void offer(const std::shared_ptr<const EqMotion>& motion);
    /// Whether a model offered now is heard within `steps`, not replaced before the fade playing ends. Audio thread only.
    bool takesWithin(int steps) const noexcept { return fade_ < steps; }
    /// Where the knobs are. Audio thread only.
    void turn(std::span<const double> knobs) noexcept;
    /// Whether `process` has a model to play.
    bool loaded() noexcept { return take(), current_ != nullptr; }
    void clear();
    /// After a failed derivation Full takes over: it fades in over one fade.
    void drop();
    /// How much of Full the caller mixes into `process`'s volts while it takes over.
    double fullShare() const noexcept { return fullShare_; }
    /// The output node's volts, or none before the first model arrives.
    std::optional<double> process(double inputVolts) noexcept;
    /// How many of the next `frames` play without Full or a change of model: `play` takes those, `process` a sample at 0.
    int ready(int frames, const EqLight* heard = nullptr) noexcept;
    /// `process` over what `ready` gave, in place.
    void play(double* volts, int frames) noexcept;
    /// `play` on this lane and on `twin`, whose own `ready` gave as many.
    void playBoth(double* volts, EqLight& twin, double* twinVolts, int frames) noexcept;
    /// `play` over a block unheard: only the models and fades move on, as the lane heard for both plays them.
    void idle(int frames, const EqLight& heard) noexcept;
    /// Takes over what the lane heard for both has played, its models loaded here already.
    void follow(const EqLight& heard) noexcept;
    /// The heard model's own; the motion a turned knob plays is not in it.
    void walkState(wdf::StateWalk& walk) { if (current_) current_->layers.walkState(walk); }
    bool still() const noexcept { return fade_ == 0 && leaving_ == 0 && !moves(); }
    /// `process` over a block in place, with Full mixed in by `fullShare`: the layers play a chunk at a time.
    void process(float* samples, int frames) noexcept;

private:
    // Behind a `heard` lane it takes only what that one took: every change must reach the heard lane first.
    void take(const EqLight* heard = nullptr) noexcept;
    void takeMotion() noexcept;
    void mixMotion(const double* moved, double* volts, int frames) noexcept;
    bool moves() const noexcept { return away_ || motionMix_ > 0.; }
    double step(double volts, double fresh) noexcept;
    std::mutex mutex_;
    std::atomic<bool> hasPending_{false}, drop_{false};
    // The audio thread swaps pointers only; the model it lets go waits in `pending_` to be freed off it.
    std::unique_ptr<Model> pending_, current_, next_;
    // `moving_` is the audio thread's; `pendingMotion_` waits as `pending_` does.
    std::unique_ptr<EqMotion> moving_, pendingMotion_;
    std::atomic<bool> freshMotion_{false};
    bool away_ = false;
    double motionMix_ = 0.;
    int fade_ = 0, leaving_ = 0, warming_ = 0;
    double fullShare_ = 0.;
};

} // namespace livewdf
