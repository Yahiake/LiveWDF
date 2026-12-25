#pragma once

#include <vector>
#include "circuit/RootLayout.h"
#include "dsp/UniformTable.h"
#include "wdf/LoadedDiodeString.h"
#include "wdf/RuntimeKernels.h"

namespace wdf {

// One scalar law describes a junction's current in milliamps or a hard-rail
// op-amp's internal source in volts. The same-sample driving-point impedance
// is absorbed into this law before solving the remaining mutual coupling.
struct LoadedJunctionPlan {
    static constexpr int maxPorts = 128;
    struct Term {
        int port = -1, negativePort = -1;
        double gain = 1.0;
    };
    struct Law {
        Term sense;
        int pole = -1, bjt = -1, fet = -1, resistor = -1;
        bool forward = false, ota = false;
        int diode = -1, opposite = -1, oppositePort = -1, string = -1;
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
    // The same solve from one sample's states to the next, for a caller that reads the output alone (EngineAffineNodes.cpp):
    // `drives` gives the laws' drives and the FET gates, `rest` the next states, linear poles, `nodes` and `ports`.
    struct StateMap {
        detail::TransferMap drives, rest;
        std::vector<int> nodes, ports;
        std::vector<double> inputs, played, controls;
        bool ahead = false;
    };
    StateMap states;
    // The inverse of an earlier Newton matrix, corrected for the laws whose row moved since (`keptCorrection`).
    struct KeptInverse {
        static constexpr int maxMoved = 12;
        detail::TransferMap inverse;
        std::vector<double> matrix, slope, reach;
        int wait = 0;
        bool ready = false, pays = false;
    };
    KeptInverse kept;
    std::vector<Law> laws;
    std::vector<LoadedDiodeString> strings;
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
    std::vector<double> impedance;
    int misses = 0, cooldown = 0, corrections = 0;
    bool seed = true, fullJunctions = false, parked = false;
    long long revision = -1, controlRevision = -1;

    void packAffineColumns(int ports) noexcept {
        const int rows = static_cast<int>(affineRows.size());
        for (int j = 0; j < rows; ++j)
            for (int i = 0; i < ports; ++i)
                affineColumns[j * ports + i] = affineMap[i * rows + j];
    }
};
} // namespace wdf
