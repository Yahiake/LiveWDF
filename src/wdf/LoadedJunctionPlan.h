#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <tuple>
#include <vector>
#include "circuit/RootLayout.h"
#include "dsp/UniformTable.h"
#include "wdf/LoadedDiodeString.h"
#include "wdf/PotPorts.h"
#include "wdf/RuntimeKernels.h"

namespace wdf {

// One scalar law describes a junction's current in milliamps or a hard-rail
// op-amp's internal source in volts. The same-sample driving-point impedance
// is absorbed into this law before solving the remaining mutual coupling.
struct LoadedJunctionPlan {
    static constexpr int maxPorts = 128, maxSplitLaws = 64;
    struct Term {
        int port = -1, negativePort = -1;
        double gain = 1.0;
    };
    struct Law {
        Term sense;
        int pole = -1, bjt = -1, fet = -1, resistor = -1;
        /// The base-emitter law, its base-collector law next, of a transistor on its full card: this law is what the card
        /// adds to their collector current, or with `forward` to their base current.
        int card = -1;
        bool forward = false, ota = false, high = false;
        bool clamped = false;  ///< an op-amp the plan below holds linear
        int diode = -1, opposite = -1, oppositePort = -1, string = -1, pair = -1;
        /// An op-amp whose own output drives it past its gain, a Schmitt trigger, rests on a rail only.
        bool regenerative() const noexcept { return pole >= 0 && resistance <= -1.0; }
        double resistance = 0.0, inversePole = 0.0, lowest = 0.0, highest = 0.0, window = 0.0;
        UniformTable<double> table;
        std::vector<UniformTable<double>> below, above;
        /// The loaded current at drive x: `table` within ±window, past it the table of x's octave.
        double at(double x, double& slope) const noexcept {
            const auto& side = x < 0.0 ? below : above;
            if (std::abs(x) <= window || side.empty()) return table.at(x, slope);
            int octave;
            std::frexp(std::abs(x) / window, &octave);
            return side[std::min<size_t>(octave - 1, side.size() - 1)].at(x, slope);
        }
    };
    /// Two opposed zeners played as one law of the voltage across both, without the current of the leak at their midpoint.
    struct OpposedPair {
        int first, second, middle;
        double firstBreakdown, secondBreakdown, leak;  // the voltages where avalanche starts, and siemens
        DiodeModel law;
        int index = -1, firstPort = -1, secondPort = -1;
        /// The leak holds both junctions open, or both in breakdown, and its current moves the voltage across the pair by
        /// more than a junction notices. `a` and `b` are the zeners' voltages with the midpoint at the leak's far end, which
        /// is where the plan leaves it; `kilohms` is what that current meets.
        bool leakHolds(double a, double b, double kilohms) const noexcept {
            const double held = std::max({0.0, std::min(a, b), std::min(firstBreakdown - a, secondBreakdown - b)});
            return held * leak * 1000.0 * kilohms > kThermalVoltage;
        }
    };
    struct LinearPole {
        int device, port;
        double sourceGain, historyGain, currentGain;
        int affineRow = -1;
    };
    struct Buffer {
        int device, port;
        double vbe;
    };
    struct ReverseCutoff {
        int device, port;
        double maxVbc;
    };
    struct FetStamp {
        int device, port;
        double conductance, transconductance, offset;
        RootKind kind = RootKind::Jfet;
    };
    struct Entry {
        int row, col;
        double value;
    };
    // The same solve from one sample's states to the next, for a caller that reads the output and a few more nodes (EngineAffineNodes.cpp):
    // `drives` gives the laws' drives and the FET gates, `rest` the next states, linear poles, `nodes` and `ports`.
    struct StateMap {
        detail::TransferMap drives, rest;
        std::vector<int> nodes, ports;
        std::vector<double> inputs, played, controls, crossovers;
        bool ahead = false;
        // `coupling` is what a unit of each law's current adds to the rows of `drives`, `reach` what a pot port's does. The
        // plan's loading for the knob as the state step plays it waits here while the route over every node plays.
        PotPorts pots;
        std::vector<double> compiledCoupling, coupling, couplingStep, couplingTarget, reach;
        std::vector<int> turning;
        std::vector<double> mutual, voltageMap, resistance;
        std::vector<int> order, ends;
    };
    StateMap states;
    std::vector<Law> laws;
    bool behind = false;  ///< a bipolar Preview plays first: only the capped solve goes on from it along this plan
    std::vector<LoadedDiodeString> strings;
    std::vector<OpposedPair> pairs;
    std::vector<FetStamp> fets;
    std::vector<LinearPole> linearPoles;
    std::vector<Buffer> buffers;
    std::vector<ReverseCutoff> reverseCutoffs;
    // Only affine-current source rows are needed to apply (I + ZJ)^-1.
    // Keep a row-major map for loading updates and packed columns for audio.
    std::vector<int> affineRows;
    std::vector<Entry> affineStamps;
    std::vector<double> affineSources, affineMap, affineColumns;
    std::vector<Entry> linear, injection;
    std::vector<double> constant, offset, openMap, voltageMap, mutual;
    std::vector<double> open, drive, raw, q, accepted, correction, slope, matrix, low, high, step, reducedCurrent;
    std::vector<int> pivots, active;
    std::vector<int> order, ends;  ///< the laws by block, and at each block's first place the place it ends
    std::vector<double> impedance;
    int misses = 0, cooldown = 0;
    bool seed = true, fullJunctions = false, parked = false;
    bool statesLoaded = false;
    bool split = false;  ///< laws that do not need each other are solved one block after the other
    long long revision = -1, controlRevision = -1;

    /// A plan without laws is one linear map.
    bool built() const noexcept { return !impedance.empty(); }

    void lendLoading(bool toStates) noexcept {
        if (toStates == statesLoaded) return;
        statesLoaded = toStates;
        mutual.swap(states.mutual), voltageMap.swap(states.voltageMap);
        order.swap(states.order), ends.swap(states.ends);
        for (size_t i = 0; i < laws.size(); ++i) std::swap(laws[i].resistance, states.resistance[i]);
    }

    /// Row `r` of `coupling` where the solve reads it: a law's drive, then the FET gates.
    void loadCoupling(int r) noexcept {
        const int m = static_cast<int>(laws.size());
        const double* row = &states.coupling[r * m];
        if (r >= m) {
            std::copy_n(row, m, &voltageMap[(fets[r - m].port + 1) * m]);
            return;
        }
        std::copy_n(row, m, &mutual[r * m]);
        auto& law = laws[r];
        // As in updateJunctionLoading: a table keeps the resistance it was made for.
        if (law.fet < 0 && law.resistor < 0 && law.pole < 0) mutual[r * m + r] += law.resistance;
        else law.resistance = -row[r], mutual[r * m + r] = 0.0;
    }

    /// Laws that need each other's currents make one block, behind the blocks they read.
    void orderLaws() noexcept {
        const int m = static_cast<int>(laws.size());
        std::iota(order.begin(), order.end(), 0);
        if (m) ends[0] = m;
        if (!split) return;
        std::array<std::uint64_t, maxSplitLaws> reads{};
        // Under a nanovolt per milliamp the last sample's current is as good as this one's.
        const auto row = [m](const double* z) {
            std::uint64_t bits = 0;
            for (int j = 0; j < m; ++j) bits |= std::uint64_t{std::abs(z[j]) > 1e-9} << j;
            return bits;
        };
        for (int i = 0; i < m; ++i) {
            const auto& law = laws[i];
            reads[i] = std::uint64_t{1} << i | row(&mutual[(law.card >= 0 ? law.card + 1 : i) * m]);
            if (law.card >= 0) reads[i] |= std::uint64_t{3} << law.card;
            if (law.fet >= 0) reads[i] |= row(&voltageMap[(fets[law.fet].port + 1) * m]);
        }
        for (int k = 0; k < m; ++k)
            for (int i = 0; i < m; ++i)
                if (reads[i] >> k & 1) reads[i] |= reads[k];
        std::ranges::sort(order, {}, [&](int i) { return std::tuple(std::popcount(reads[i]), reads[i], i); });
        for (int from = 0, to; from < m; from = to) {
            for (to = from + 1; to < m && reads[order[to]] == reads[order[from]]; ++to) {}
            ends[from] = to;
        }
    }

    void packAffineColumns(int ports) noexcept {
        const int rows = static_cast<int>(affineRows.size());
        for (int j = 0; j < rows; ++j)
            for (int i = 0; i < ports; ++i)
                affineColumns[j * ports + i] = affineMap[i * rows + j];
    }
};
} // namespace wdf
