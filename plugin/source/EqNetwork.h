#pragma once

#include "spice/Circuit.h"

#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace livewdf {

/// A circuit's step linearised around its operating point: rows and columns the states (capacitor and inductor waves,
/// op-amp poles) then the output and the input.
struct LinearStep {
    struct Rails { std::string opAmp; double low, high; }; // from the op-amp's bias
    size_t n = 0;
    std::vector<double> jacobian;
    double outputDc = 0.;
    std::vector<Rails> rails;
};

/// An op-amp EQ's circuit as its small-signal parts on numbered nodes, shipped as a JSON file. A knob or switch is the
/// value of a few resistors, so any setting at any rate is one linear solve and no circuit is built or run (the nodal
/// DK method: Yeh; Holters and Zoelzer).
class EqNetwork {
public:
    using Moves = std::vector<std::pair<int, double>>;

    /// None, with `error` saying why, when a part is not linear around the operating point at every setting.
    static std::optional<EqNetwork> of(const wdf::Circuit& circuit, const std::vector<double>& sources, size_t input, int output, std::string& error);
    /// None when `json` is no network.
    static std::optional<EqNetwork> load(const std::string& json);
    std::string json() const;

    /// The moves are an engine's: pots, rheostats and resistors by their place in the circuit.
    std::optional<LinearStep> at(double rate, const Moves& pots, const Moves& varRes, const Moves& resistors, std::string& error) const;

    /// Whether its knobs turn as `circuit`'s: a sheet's fingerprint leaves the tapers out.
    bool sameTapers(const wdf::Circuit& circuit) const;

    std::string fingerprint; // the sheet's section it was made from

private:
    /// -1 is ground; the port reads `offset` volts more than its nodes, and `input` times the input's change.
    struct Port { int a = -1, b = -1; double offset = 0., input = 0.; };
    struct Part { std::string name; Port port; double value; };
    struct OpAmp { std::string name; int out; Port pins; double gain, bandwidth, ohms, low, high; };
    struct Source { std::string name; Port out; int positive, negative; double gain, ohms; };
    struct Coupling { int from, to; double perHenry; }; // between two inductors, off the inverse inductance matrix
    int nodes_ = 0, output_ = 0;
    std::vector<Part> resistors_, capacitors_, inductors_;
    std::vector<OpAmp> opAmps_;
    std::vector<Source> sources_;
    std::vector<Coupling> couplings_;
    std::vector<wdf::Pot> pots_;
    std::vector<wdf::VarRes> varRes_;
};

} // namespace livewdf
