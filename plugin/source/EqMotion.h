#pragma once

#include "spice/Circuit.h"
#include "wdf/RuntimeKernels.h"

#include <array>
#include <complex>
#include <memory>
#include <span>
#include <utility>
#include <vector>

namespace livewdf {

/// What plays while a card's knobs turn: the engine's step linearised once, with every resistor a knob moves left out as
/// a port. A knob position is then the few conductances across those ports, one small solve of the ports that moved
/// (Woodbury), so it follows its knobs in the callback. An EQ's Lite steps the circuit's states this way, its op-amps
/// clipping at their rails; the 1x top end correction reads the same ports' transfers at each frequency, then and at the
/// finer rate. A transistor keeps the bias of the setting it was linearised at.
class EqMotion {
public:
    using Moves = std::vector<std::pair<int, double>>;
    static constexpr size_t warpTaps = 128;
    struct Knob { bool varRes; int index; double position; };

    /// Off the audio thread; none, with the reason in `error`, when the circuit does not linearise. `knobs` are the positions `pots` and `varRes` come
    /// from, in `turn`'s order. `steps` plays the circuit, and `warp` the correction behind it or alone.
    static std::shared_ptr<const EqMotion> of(const wdf::Circuit& circuit, double rate, const std::vector<Knob>& knobs, const Moves& pots, const Moves& varRes,
                                              const Moves& resistors, const std::vector<double>& sources, size_t input, int output, bool steps, bool warp, std::string& error);
    /// A copy to play, with room for all it does as it plays.
    std::unique_ptr<EqMotion> lane() const;
    /// The ohms each switch's contacts were thrown to, as `EqLight::Model::At` has them.
    const std::vector<double>& throws() const noexcept { return throws_; }
    bool isCopyOf(const EqMotion& other) const noexcept { return transfers_ == other.transfers_; }
    /// From rest, behind the correction `taps`, or none.
    void start(std::span<const double> taps) noexcept;
    /// `play` follows, at a pace set by the samples it plays: at most one `refresh` in 32, or in 128 when it is a big one.
    void turn(std::span<const double> knobs) noexcept;
    double play(double volts) noexcept;

private:
    static constexpr size_t bins = 64;
    struct Dial { Knob at; wdf::Pot pot; wdf::VarRes rheostat; size_t port, ports; };
    void refresh() noexcept;
    void correct() noexcept;
    void fold() noexcept;
    wdf::detail::TransferMap step_, cepstrum_; // the states, the input and 1 to the next states and the output, and the correction's log gains to its cepstrum
    std::vector<Dial> dials_;
    std::vector<double> matrix_; // as `linearised`, for the circuit's own states
    std::vector<double> conductance_, standing_, low_, high_, throws_;
    // At each rate and bin, the output and the ports' volts by the input and the ports' currents.
    std::shared_ptr<const std::vector<std::complex<float>>> transfers_;
    size_t states_ = 0;
    double inputDc_ = 0., outputDc_ = 0.;
    // What moves as it plays, sized beforehand.
    std::vector<size_t> active_;
    std::vector<int> pivots_;
    std::vector<double> knobs_, delta_, factors_, currents_, folded_, state_, ratio_;
    std::vector<std::complex<double>> loaded_;
    std::array<double, warpTaps> taps_{}, glide_{};
    std::array<double, 2 * warpTaps> past_{};
    size_t at_ = 0, bin_ = 0;
    int gliding_ = 0, since_ = 0, wait_ = 0;
    bool turned_ = false, stale_ = false; // the step, and the correction, are for other knobs
};

} // namespace livewdf
