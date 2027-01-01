#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <span>
#include <tuple>
#include <utility>
#include <vector>
#include "circuit/RootLayout.h"
#include "dsp/UniformTable.h"
#include "wdf/BlockTable.h"
#include "wdf/LoadedDiodeString.h"
#include "wdf/ModalMap.h"
#include "wdf/RuntimeKernels.h"

namespace wdf {

// One scalar law describes a junction's current in milliamps or a hard-rail
// op-amp's internal source in volts. The same-sample driving-point impedance
// is absorbed into this law before solving the remaining mutual coupling.
struct LoadedJunctionPlan {
    static constexpr int maxPorts = 160;
    static constexpr int maxGroup = 34;  ///< laws solved together: at 2.5 steps a sample this size alone takes real time at 48 kHz on a laptop's efficiency core (Core Ultra 7 155H)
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
        bool closed = false;  ///< a junction the circuit at rest holds in reverse
        bool clamped = false;  ///< an op-amp the plan below holds linear
        int diode = -1, opposite = -1, oppositePort = -1, string = -1, pair = -1;
        /// An op-amp whose own output drives it past its gain, a Schmitt trigger, rests on a rail only.
        bool regenerative() const noexcept { return pole >= 0 && resistance <= -1.0; }
        /// Whether the law holds loaded by `kilohms`. A controlled resistor's may be below zero while the sum with its own is
        /// above, which each solve checks: the output that copies a VCA's load cancels it to a few milliohms on either side.
        bool takes(double kilohms) const noexcept {
            return kilohms >= 0.0 || ((pole >= 0 || (resistor >= 0 && !ota)) && std::isfinite(kilohms));
        }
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
        double vbe, vce;
        double vbeReach = .012, vceReach = std::numeric_limits<double>::infinity();  ///< how far either may move from there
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
        detail::ModalMap modes;  ///< plays for `rest` in a plan without laws, where it is built
        std::vector<int> nodes, ports;
        std::vector<double> inputs, played, controls, crossovers;
        bool ahead = false;
    };
    StateMap states;
    std::vector<Law> laws;
    bool behind = false;  ///< a bipolar Preview plays first: only the capped solve goes on from it along this plan
    std::vector<LoadedDiodeString> strings;
    std::vector<OpposedPair> pairs;
    std::vector<FetStamp> fets;
    std::vector<LinearPole> linearPoles;
    std::vector<Buffer> buffers;
    std::vector<Buffer> watched;  ///< those of the plan before, which plays again once they are back in reach
    bool rated = false;  ///< screened at the input's rated level: the plan behind plays what is louder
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
    std::vector<std::uint64_t> reads;  ///< a row of bits per law: the laws whose currents reach it
    std::vector<std::pair<int, int>> rank;  ///< how many laws reach each one, and the first law of its block
    int widest = 0;  ///< laws in the largest block
    std::vector<int> stages, stageOrder, stageSizes;  ///< each law's stage, `order` with the laws of a stage together, and at a stage's first place its laws
    std::vector<double> columns, gateColumns, gate, gateSeen, gateSlope, seen, value, reach, before, rise;  ///< `mutual` and the gates' rows of `voltageMap` by column, for `solveStages`
    std::vector<double> impedance;
    std::vector<BlockTable> tables;  ///< by law
    std::vector<TabledBlock> tabled;  ///< by the block's first place in `order`
    long long tabledRevision = -1, solves = 0;
    std::vector<long long> corrections;  ///< by block as `tabled`, over those solves
    int misses = 0, cooldown = 0;
    bool seed = true, fullJunctions = false, parked = false;
    double fineness = 1.0;  ///< what the laws' tables and the stop are tightened by
    bool resweep = false;  ///< a block reads a later one, too weakly to be solved with it
    bool staged = false;  ///< blocks of several stages go through `solveStages`
    bool split = false;  ///< laws that do not need each other are solved one block after the other
    long long revision = -1, controlRevision = -1;

    /// A plan without laws is one linear map.
    bool built() const noexcept { return !impedance.empty(); }

    /// Laws that need each other's currents make one block, behind the blocks they read.
    void orderLaws() noexcept {
        const int m = static_cast<int>(laws.size());
        std::iota(order.begin(), order.end(), 0);
        if (m) ends[0] = m;
        widest = m;
        resweep = false;
        if (!split) return findStages();
        const int words = (m + 63) / 64;
        const auto at = [&](int i) { return reads.data() + size_t(i) * words; };
        const auto reached = [&](int i, int by) { return at(i)[by / 64] >> by % 64 & 1; };
        const auto needs = [&](int i, int j, double least) {
            const auto& law = laws[i];
            return i == j || std::abs(mutual[(law.card >= 0 ? law.card + 1 : i) * m + j]) > least ||
                   (law.card >= 0 && (j == law.card || j == law.card + 1)) ||
                   (law.fet >= 0 && std::abs(voltageMap[(fets[law.fet].port + 1) * m + j]) > least);
        };
        // Under a nanovolt per milliamp the last sample's current is as good as this one's.
        constexpr double negligible = 1e-9;
        // Groups of up to four laws cost less swept twice than one large one solved whole, so a large one is split
        // at its weak couplings if that leaves none larger.
        for (const double least : {negligible, 1e-3, negligible}) {
            std::ranges::fill(reads, 0);
            for (int i = 0; i < m; ++i)
                for (int j = 0; j < m; ++j)
                    if (needs(i, j, least)) at(i)[j / 64] |= std::uint64_t{1} << j % 64;
            for (int k = 0; k < m; ++k)
                for (int i = 0; i < m; ++i)
                    if (reached(i, k))
                        for (int w = 0; w < words; ++w) at(i)[w] |= at(k)[w];
            for (int i = 0; i < m; ++i) {
                int count = 0, first = 0;
                for (int w = 0; w < words; ++w) count += std::popcount(at(i)[w]);
                while (!(reached(i, first) && reached(first, i))) ++first;
                rank[i] = {count, first};
            }
            std::ranges::sort(order, {}, [&](int i) { return std::pair(rank[i], i); });
            widest = 0;
            for (int from = 0, to; from < m; from = to) {
                for (to = from + 1; to < m && rank[order[to]] == rank[order[from]]; ++to) {}
                ends[from] = to;
                widest = std::max(widest, to - from);
            }
            if (widest <= 4) break;
        }
        for (int i = 0; i < m; ++i)
            for (int j = 0; j < m; ++j) resweep |= needs(i, j, negligible) && !reached(i, j);
        findStages();
    }

    /// Amplifier stages of a large block: laws whose loop through each other passes more than a few percent in one sample. The rest,
    /// base currents and coupling capacitors between stages, is weak enough for `solveStages` to sweep.
    void findStages() noexcept {
        constexpr int wholeBlock = 8;
        constexpr double weakLoop = .03;
        const int m = static_cast<int>(laws.size());
        // The most current one law answers another's with: its slope behind its own resistance never passes one over that resistance.
        const auto gain = [&](int i, int j) {
            const auto& law = laws[i];
            if (law.closed || laws[j].closed) return 0.0;
            const double own = std::max(law.resistance, 1e-9);
            const double gate = law.fet < 0 ? 0.0 : 2000.0 * fets[law.fet].transconductance * voltageMap[(fets[law.fet].port + 1) * m + j];
            return std::abs(mutual[i * m + j]) / own + std::abs(gate);
        };
        std::iota(stages.begin(), stages.end(), 0);
        stageOrder = order;
        for (int from = 0; from < m; from = ends[from]) {
            const auto block = std::span(stageOrder).subspan(from, ends[from] - from);
            for (const int i : block)
                for (const int j : block) {
                    const int into = stages[i], other = stages[j];
                    const bool whole = int(block.size()) <= wholeBlock || laws[i].card >= 0 || laws[i].pole >= 0 || laws[i].ota || (laws[i].bjt >= 0 && laws[i].bjt == laws[j].bjt);
                    if (into != other && (whole || gain(i, j) * gain(j, i) > weakLoop))
                        for (const int k : block) if (stages[k] == other) stages[k] = into;
                }
            std::ranges::sort(block, {}, [&](int i) { return std::pair(stages[i], i); });
        }
        for (int from = 0, to; from < m; from = to) {
            for (to = from + 1; to < m && stages[stageOrder[to]] == stages[stageOrder[from]]; ++to) {}
            stageSizes[from] = to - from;
        }
        for (int i = 0; i < m; ++i)
            for (int j = 0; j < m; ++j) {
                columns[j * m + i] = mutual[i * m + j];
                gateColumns[j * m + i] = laws[i].fet < 0 ? 0.0 : voltageMap[(fets[laws[i].fet].port + 1) * m + j];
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
