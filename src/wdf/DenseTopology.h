#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <vector>
#if defined(__SSE__)
#include <xmmintrin.h>
#endif
#include "circuit/RootLayout.h"
#include "devices/Diode.h"
#include "devices/Pentode.h"
#include "devices/Triode.h"
#include "spice/Dense.h"

namespace wdf {

enum class DeviceKind {
    Triode,
    Diode,
    ControlledRes,
    Pentode,
    Jfet,
    Mosfet,
    Bjt,
    OpAmp
};

struct RootDevice {
    DeviceKind kind = DeviceKind::Triode;
    int portBase = 0;
    int numPorts = 0;
    int activeRowBase = 0;
    int numActiveRows = 0;
    size_t compIndex = 0;
};

inline DeviceKind deviceKind(RootKind kind) noexcept {
    switch (kind) {
    case RootKind::Triode: return DeviceKind::Triode;
    case RootKind::Diode: return DeviceKind::Diode;
    case RootKind::ControlledRes: return DeviceKind::ControlledRes;
    case RootKind::Pentode: return DeviceKind::Pentode;
    case RootKind::Jfet: return DeviceKind::Jfet;
    case RootKind::Mosfet: return DeviceKind::Mosfet;
    case RootKind::Bjt: return DeviceKind::Bjt;
    case RootKind::OpAmp: return DeviceKind::OpAmp;
    }
    return DeviceKind::Triode;
}

inline int activePortCount(const RootDevice& dev) noexcept {
    switch (dev.kind) {
    case DeviceKind::Triode:
        return dev.numActiveRows;
    case DeviceKind::Diode:
    case DeviceKind::ControlledRes:
    case DeviceKind::Jfet:
    case DeviceKind::Mosfet:
    case DeviceKind::OpAmp:
        return 1;
    case DeviceKind::Bjt:
        return 2;
    case DeviceKind::Pentode:
        return 3;
    default:
        return 0;
    }
}

inline int activePort(const RootDevice& dev, int rr) noexcept {
    return dev.portBase + (dev.kind == DeviceKind::Triode ? 2 * rr : rr);
}

struct JunctionLimiter {
    int port = 0;
    const DiodeModel* model = nullptr;
    // PNP junctions conduct when the port voltage is negative. The diode
    // limiter is written for a positive junction voltage, so the caller
    // mirrors the port into the limiter and mirrors the result back.
    bool negate = false;
};

/// A pentode or triode grid is a conducting junction whose Newton steps
/// overshoot without logarithmic damping (`pnjlim`). This holds the device
/// and calls `limitGrid` on it.
struct GridJunctionLimiter {
    int port = 0;
    const Pentode* pentode = nullptr;
    const TriodeModel* triode = nullptr;

    double limitGrid(double vold, double vnew, bool& limited) const noexcept {
        if (pentode)
            return pentode->limitGrid(vold, vnew, limited);
        if (triode)
            return triode->limitGrid(vold, vnew, limited);
        return vnew;
    }
};

/// Predecessor port coupling for fast closed-form and block folding.
struct PredecessorPort {
    int col = 0;
    double z = 0.0;
};

struct NewtonBlock {
    std::vector<int> devices;             ///< device-group indices, in root-device order
    std::vector<int> ports;               ///< live root ports, one per active row
    std::vector<int> portDevice;          ///< device group that owns each port
    bool isAntiParallelDiodePair = false; ///< two reversed diode ports solved as one scalar equation
    AntiParallelDiodeModel diodePair;
    std::vector<double> blockZ;           ///< Pre-gathered submatrix of Z: totalDevicePorts x n
    std::vector<std::vector<PredecessorPort>> predFold; ///< Per local device port: non-zero predecessor couplings
    std::vector<std::vector<PredecessorPort>> allFold;  ///< Per local device port: non-zero couplings from all other blocks
    std::vector<int> laterGrid;           ///< Grid columns of later blocks that `predFold` reads
    std::vector<std::pair<int, PredecessorPort>> lagged; ///< (row, later column) couplings read one sample late
    bool hasPentode = false;              ///< set with `blockZ`, like the two below
    bool pushPullPentodes = false;
    bool scalar = false;                  ///< `isScalarBlock`

    // ---- General linear/nonlinear decomposition -------------------------
    //
    // A block is one strongly-connected set of root devices.  Within that set,
    // devices whose port laws are affine in the port voltages (op-amps in their
    // linear region, controlled resistors) do not need to be Newton unknowns:
    // their currents can be eliminated algebraically.  What remains is a
    // smaller nonlinear root over `reducedPorts`.
    //
    // This is the same Schur elimination the anti-parallel pair performs by
    // hand, but for an arbitrary mix of linear devices and nonlinear devices.
    // `ports` still lists every active port: it is the block's interface to the
    // rest of the network (folding, residual checks, node reconstruction).  The
    // reduced system is an internal solve detail.
    bool linearReduction = false;
    unsigned linearSlopeMask = ~0u;
    std::vector<NewtonBlock> alternateLinearSlopes;
    std::vector<int> linearDevices;      ///< device indices eliminated algebraically
    std::vector<int> linearPorts;        ///< their active ports, in linearDevices order
    std::vector<double> linearG;         ///< nominal d(current)/d(active voltage) per linear device
    std::vector<double> linearA;         ///< mL x mL: I + G*Z on the linear columns
    std::vector<double> linearLU;
    std::vector<int> linearPivots;
    std::vector<double> linearALN;       ///< mL x nN: G*Z from linear rows to nonlinear columns
    std::vector<double> linearK;         ///< mL x nN: i_L = K0 + linearK * i_N

    std::vector<int> reducedDevices;     ///< nonlinear device indices, in solve order
    std::vector<int> reducedPorts;       ///< nonlinear active ports, the reduced unknowns
    std::vector<int> reducedRowPorts;    ///< every port of every reduced device, in row order
    std::vector<int> reducedRowOfPort;   ///< root port -> reduced row, or -1
    std::vector<double> reducedZ;        ///< reducedRowPorts.size() x nN

    bool reducedAntiParallel = false;    ///< two reversed diode ports in the reduced core
    AntiParallelDiodeModel reducedPair;
    bool reducedScalarDiode = false;     ///< one-diode reduced block; absorb Z' into its Rs
    int reducedScalarPort = -1;
    DiodeModel reducedScalarModel;

    void clearLinearReduction() {
        linearReduction = false;
        linearSlopeMask = ~0u;
        alternateLinearSlopes.clear();
        linearDevices.clear();
        linearPorts.clear();
        linearG.clear();
        linearA.clear();
        linearALN.clear();
        linearLU.clear();
        linearPivots.clear();
        linearK.clear();
        reducedDevices.clear();
        reducedPorts.clear();
        reducedRowPorts.clear();
        reducedRowOfPort.clear();
        reducedZ.clear();
        reducedAntiParallel = false;
        reducedScalarDiode = false;
        reducedScalarPort = -1;
    }
};

/// A singleton block with a scalar closed form: one live port, or a triode's
/// active rows.
inline bool isScalarBlock(const NewtonBlock& block, const RootDevice* devices) noexcept {
    if (block.devices.size() != 1)
        return false;
    const RootDevice& dev = devices[block.devices[0]];
    return static_cast<int>(block.ports.size()) == (dev.kind == DeviceKind::Triode ? activePortCount(dev) : 1);
}

/// One precomputed runtime partition. The vector-of-blocks is built at
/// topology time, so selecting a partition in the audio loop is a pointer
/// assignment, not a graph traversal.
struct RuntimePartition {
    std::vector<NewtonBlock> blocks;
    std::vector<int> order;
    int count = 0;
};

/// A block list plus the order it is solved in.
struct BlockView {
    const std::vector<NewtonBlock>* blocks = nullptr;
    const std::vector<int>* order = nullptr;
    int count = 0;
    double* held = nullptr;  ///< Previous-sample currents of the `lagged` columns
    const unsigned char* frozen = nullptr;  ///< Root ports replayed instead of solved
    const std::vector<int>* replayed = nullptr;  ///< Frozen ports solved before this view's blocks, folded like a predecessor
};

/// High-resolution diagnostic timestamps for the nonlinear solve.
struct PhaseProfile {
    double offsets = 0.0;    // eoff/roff/b: affine source maps
    double network = 0.0;    // u = Xe*(b-eoff), vOc
    double solve = 0.0;      // whole root dispatch; device/jacobian/lu/line are inside
    double predict = 0.0;    // extrapolated warm start
    double device = 0.0;     // currentsInto + residualInto, fused
    double jacobian = 0.0;   // reducedAssemble
    double lu = 0.0;         // reducedFinish: solve + step expansion
    double linesearch = 0.0; // halving trials, including their evals
    double post = 0.0;       // node reconstruction + capacitor states
    double residual = 0.0;   // residualInto alone, inside device
    long long samples = 0;

    // Census of the profiled steps: the solve path each took and how hard it worked.
    enum Path : int { NoRoots, AffineNodes, LoadedRoot, CompiledRoot, TriodePreview, Folded, Pipeline, RootGroups,
                      RuntimeBlocks, StaticBlocks, Joint, PathCount };
    std::array<long long, PathCount> paths{};
    std::array<long long, 65> iterations{}; // steps by Newton iterations, the last bin holds 64 and more
    long long iters = 0, maxIters = 0, passes = 0, trials = 0, limitHits = 0, maxIterSteps = 0, unconverged = 0,
              keptBest = 0, fallbacks = 0, pathSwitches = 0, denormalSteps = 0, underflowSteps = 0;
    int lastPath = -1;
    unsigned csr = 0; // MXCSR at the end of the last profiled step

    void count(int path, long long newtonIters, long long lineTrials, long long limits, int maxIter, bool converged,
               bool kept, bool fellBack) noexcept {
        ++paths[static_cast<size_t>(path)];
        pathSwitches += lastPath >= 0 && lastPath != path;
        lastPath = path;
        ++iterations[static_cast<size_t>(std::min<long long>(newtonIters, iterations.size() - 1))];
        iters += newtonIters;
        maxIters = std::max(maxIters, newtonIters);
        trials += lineTrials;
        limitHits += limits;
        maxIterSteps += newtonIters >= maxIter;
        unconverged += !converged;
        keptBest += kept;
        fallbacks += fellBack;
#if defined(__SSE__)
        csr = _mm_getcsr();
        denormalSteps += (csr & 2u) != 0;
        underflowSteps += (csr & 0x10u) != 0;
#endif
    }

    // Whole-step time in 100 ns bins (the last holds 500 us and more) and device evaluations per step.
    std::array<long long, 5001> stepBins{};
    long long evals = 0;
    double maxStep = 0.0;
    void stepTime(double seconds, long long deviceEvals) noexcept {
        ++stepBins[static_cast<size_t>(std::min(5000.0, seconds * 1e7))];
        evals += deviceEvals;
        maxStep = std::max(maxStep, seconds);
    }

    double total() const noexcept {
        return offsets + network + solve + post;
    }

    double otherSolveTime() const noexcept {
        return solve - (predict + device + jacobian + lu + linesearch);
    }
};

inline double acrossVec(const std::array<int, 2>& p, const std::vector<double>& v) noexcept {
    return (p[0] >= 0 ? v[static_cast<size_t>(p[0])] : 0.0) -
           (p[1] >= 0 ? v[static_cast<size_t>(p[1])] : 0.0);
}

inline double acrossMat(const std::array<int, 2>& p, const Dense& M, int c) noexcept {
    return (p[0] >= 0 ? M[p[0]][c] : 0.0) - (p[1] >= 0 ? M[p[1]][c] : 0.0);
}

inline double acrossMat(const std::array<int, 2>& p, const double* M, int c, int K) noexcept {
    return (p[0] >= 0 ? M[static_cast<size_t>(p[0]) * K + c] : 0.0) -
           (p[1] >= 0 ? M[static_cast<size_t>(p[1]) * K + c] : 0.0);
}

} // namespace wdf
