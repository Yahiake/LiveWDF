#include "wdf/EngineStep.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <memory>
#include <numeric>

// An instrument stepped exactly, module by module. Each module is a linear ODE ds/dt = A s + b(t) in its capacitor
// voltages and op-amp poles once its devices are fixed: an op-amp follows its pole, slews or sits on a rail, a
// switching diode is one segment of a convex piecewise-linear law, and a smooth device (BJT, OTA, a diode outside a
// switching module) is replaced by its tangent plus a remainder current held affine over the sample. Within a mode
// the module is advanced exactly with e^{A h} and its input integrals, MiSTer-Discrete v2's per-mode step
// (circuitsim/mna.py `_zoh`); the smooth remainder is corrected by fixed-point passes on the device currents at the
// sample end and the tangent is refreshed when they stop converging, an exponential Rosenbrock integrator (Hochbruck
// & Ostermann). Among several oscillators Newton at the window's middle and end takes the place of those passes.
// Mode switches are located on the exact trajectory by bisection on a 2^-20 grid of the sample.
//
// Modules are cut at op-amp outputs, as products solve a voice per module: every node not held by an op-amp joins
// the elements and devices it touches, a module reading another's op-amp output sees that output as a voltage
// source whose value is the owner's trajectory through the sample, and the owner sees its load as held from the
// last values. Op-amp outputs that close a loop (the ladder's resonance, a relaxation oscillator) keep the loop in
// one module. Modules step in signal order.
namespace wdf {

namespace {

constexpr int kLevels = 20;      // switch times resolve to T / 2^20
constexpr int kChunkLevel = 2;   // switching functions are checked every T / 4
constexpr int kRefineDepth = 5;
constexpr double kRemTol = 1e-4;   // a remainder settles to this fraction of its device's current
constexpr double kTanTol = 0.25;   // a kept tangent serves while its conductances are within this of the devices'
constexpr double kNewtonTan = 0.6;  // the same under Newton, which closes in from any tangent
constexpr double kIdle = 1e-3;      // a device row this light answers for itself in Newton's system
constexpr double kSquares = 30.0;   // tolerances from which one more Newton step lands inside
constexpr double kChord = 0.1;      // slopes within this let the last factors serve there
constexpr double kStillInput = 1e-6, kStillState = 1e-8;  // volts, and volts a sample, a resting module may miss
constexpr double kTrajTol = 1e-2;  // volts an exported trajectory's chord may leave it
constexpr int kMaxEvents = 64;   // a full reset inside a sample crosses every diode segment both ways
constexpr int kAlgSlots = 40, kDynSlots = 64, kTanSlots = 32;
constexpr int kMaxPasses = 6, kMaxRelinearise = 2;
constexpr int kWindowLevel = 3;  // remainder windows of T / 8 from where a boundary input bends in a sample
constexpr int kNewtonPasses = 3;  // a window's passes among several oscillators: again only where an op-amp left its linear range
constexpr int kSampleSteps = 32;  // Newton steps of one module in a sample, at most kMostSolves in one window
constexpr int kMostFlips = 8;     // of one oscillator among several in a sample: one flip crosses its range in at most four
// A switching diode's tangents an octave of current apart: the convex hull stays within 6% of the law between them.
constexpr int kDiodeTangents = 11;
constexpr double kDiodeFirstAmps = 3e-5;
constexpr double kLight = 1.0 / 16;  // a load this much lighter than an oscillator's output resistor does not pull it within a sample
constexpr double kStiff = 1e-3;      // resistors this much lighter than a node's capacitor to a fixed node leave it still for a sample
constexpr long long kFull = 1LL << kLevels, kChunk = kFull >> kChunkLevel;

enum AmpMode : int { Follow, SlewUp, SlewDown, RailHigh, RailLow };

bool luFactor(double* a, int* piv, int n) {
    for (int c = 0; c < n; ++c) {
        int p = c;
        for (int r = c + 1; r < n; ++r)
            if (std::abs(a[r * n + c]) > std::abs(a[p * n + c]))
                p = r;
        piv[c] = p;
        if (!(std::abs(a[p * n + c]) > 0.0))
            return false;
        if (p != c)
            for (int k = 0; k < n; ++k)
                std::swap(a[p * n + k], a[c * n + k]);
        const double d = 1.0 / a[c * n + c];
        for (int r = c + 1; r < n; ++r) {
            double& f = a[r * n + c];
            if (f == 0.0)
                continue;
            f *= d;
            const double* src = a + c * n;
            double* dst = a + r * n;
            for (int k = c + 1; k < n; ++k)
                dst[k] -= f * src[k];
        }
    }
    return true;
}

void luSolve(const double* a, const int* piv, double* b, int n) {
    for (int c = 0; c < n; ++c)
        if (piv[c] != c)
            std::swap(b[c], b[piv[c]]);
    for (int r = 1; r < n; ++r) {
        double s = b[r];
        for (int k = 0; k < r; ++k)
            s -= a[r * n + k] * b[k];
        b[r] = s;
    }
    for (int r = n - 1; r >= 0; --r) {
        double s = b[r];
        for (int k = r + 1; k < n; ++k)
            s -= a[r * n + k] * b[k];
        b[r] = s / a[r * n + r];
    }
}

void multiply(const double* a, const double* b, double* out, int n) {
    for (int i = 0; i < n; ++i) {
        double* o = out + i * n;
        std::fill(o, o + n, 0.0);
        for (int k = 0; k < n; ++k) {
            const double f = a[i * n + k];
            if (f == 0.0)
                continue;
            const double* bk = b + k * n;
            for (int j = 0; j < n; ++j)
                o[j] += f * bk[j];
        }
    }
}

// The nonzeros of a factor P M = L U by column: a module's network is a sparse chain (a ladder's stages), so its solves
// touch only these.
struct SparseFactor {
    std::vector<int> lStart, lRow, uStart, uRow;
    std::vector<double> lVal, uVal, diag;

    void build(const double* luT, int n) {
        lStart.assign(1, 0);
        uStart.assign(1, 0);
        lRow.clear();
        uRow.clear();
        lVal.clear();
        uVal.clear();
        diag.resize(static_cast<size_t>(n));
        for (int c = 0; c < n; ++c) {
            const double* col = luT + c * n;
            for (int r = 0; r < c; ++r)
                if (col[r] != 0.0) {
                    uRow.push_back(r);
                    uVal.push_back(col[r]);
                }
            diag[static_cast<size_t>(c)] = col[c];
            for (int r = c + 1; r < n; ++r)
                if (col[r] != 0.0) {
                    lRow.push_back(r);
                    lVal.push_back(col[r]);
                }
            lStart.push_back(static_cast<int>(lRow.size()));
            uStart.push_back(static_cast<int>(uRow.size()));
        }
    }

    void solve(const int* piv, double* b, int n) const {
        for (int c = 0; c < n; ++c)
            if (piv[c] != c)
                std::swap(b[c], b[piv[c]]);
        for (int c = 0; c < n; ++c) {
            const double bc = b[c];
            if (bc == 0.0)
                continue;
            for (int k = lStart[static_cast<size_t>(c)]; k < lStart[static_cast<size_t>(c) + 1]; ++k)
                b[lRow[static_cast<size_t>(k)]] -= lVal[static_cast<size_t>(k)] * bc;
        }
        for (int c = n - 1; c >= 0; --c) {
            const double bc = b[c] / diag[static_cast<size_t>(c)];
            b[c] = bc;
            for (int k = uStart[static_cast<size_t>(c)]; k < uStart[static_cast<size_t>(c) + 1]; ++k)
                b[uRow[static_cast<size_t>(k)]] -= uVal[static_cast<size_t>(k)] * bc;
        }
    }

    // M^T y = b.
    void solveTransposed(const int* piv, double* b, int n) const {
        for (int i = 0; i < n; ++i) {
            double s = b[i];
            for (int k = uStart[static_cast<size_t>(i)]; k < uStart[static_cast<size_t>(i) + 1]; ++k)
                s -= uVal[static_cast<size_t>(k)] * b[uRow[static_cast<size_t>(k)]];
            b[i] = s / diag[static_cast<size_t>(i)];
        }
        for (int i = n - 1; i >= 0; --i) {
            double s = b[i];
            for (int k = lStart[static_cast<size_t>(i)]; k < lStart[static_cast<size_t>(i) + 1]; ++k)
                s -= lVal[static_cast<size_t>(k)] * b[lRow[static_cast<size_t>(k)]];
            b[i] = s;
        }
        for (int c = n - 1; c >= 0; --c)
            if (piv[c] != c)
                std::swap(b[c], b[piv[c]]);
    }
};

int levelOf(long long piece) { return kLevels - (63 - std::countl_zero(static_cast<unsigned long long>(piece))); }
long long floorPow2(long long v) { return 1LL << (63 - std::countl_zero(static_cast<unsigned long long>(v))); }

}  // namespace

struct ExactModule {
    int passes = 0, windowsAhead = 0;  ///< this sample's remainder passes, and its windows still to come
    struct Diode {
        int port;  // local
        int segs;
        double g[kDiodeTangents + 1], i0[kDiodeTangents + 1], bp[kDiodeTangents];
    };
    struct Alg {
        std::uint64_t key = 0;
        long long gen = -1, used = 0;
        std::vector<double> lu, luT, ws, vs, gd, jd, efix;
        std::vector<double> rows, rowsFix;  // the capacitor waves and watched voltages against the right-hand side
        std::vector<int> piv, gdStart, gdCol;  // the nonzeros of the active rows of gd
        SparseFactor sp;
        long long efixStamp = -1;
        std::vector<double> bw;  // a smooth module's dynamics input against the device and boundary rows, amps following
        bool bwReady = false;
    };
    struct Guard {
        int kind, index;  // 0: rate of amp `index`, 1: pole of amp `index`, 2: voltage of watched port `index`
        double sign, constant;
    };
    struct Dyn {
        std::uint64_t key = 0;
        long long gen = -1, used = 0;
        std::vector<double> a, phi, g1, g2, g3, g;
        // s(h) = Phi s0 + C0 b(0) + Cm b(W/2) + C1 b(W) for b quadratic over a window W = T / 2^L, h = W then W/2, by L
        std::vector<double> quad;
        std::vector<char> quadHave;
        std::vector<Guard> guards;
        std::vector<char> have;  // levels computed so far
        std::vector<double> response;  // by window level, among several oscillators
        std::vector<char> responseHave;
    };
    struct Point {
        long long t;
        std::vector<double> v;
    };

    bool switching = false;
    int K = 0, nB = 0, nq = 0, nc = 0, nop = 0, n = 0, na = 0, nw = 0, nAct = 0, nActP = 0;
    std::vector<int> col;                 // local q -> current column among the active ports, or -1
    std::vector<int> act;                 // active column -> local q
    std::vector<int> outCaps, outPorts;   // global capacitors and active ports outside the module
    // The nonzero couplings of the module's ports (rows 0..nq) and capacitors (rows nq..nq+nc) to the held capacitor
    // waves and port currents outside it, by row.
    std::vector<int> heldStart, heldIndex;
    std::vector<double> heldWeight;
    std::vector<double> prQ, zQ, pcC, xcC;  // the module's rows of the transfer, contiguous
    std::vector<double> pzT;                // [pr, -Z] of the module's ports by unknown, for port voltages
    std::vector<int> pzStart, pzRow;        // its nonzeros by unknown
    std::vector<double> pzVal;
    std::vector<int> port;                // local q (P then B) -> global port
    std::vector<int> cap;                 // local -> global capacitor
    std::vector<int> amp;                 // local amp -> section amp
    std::vector<int> watch;               // local P ports whose voltage the dynamics read
    std::vector<int> ampWatch;            // amp j: watch index of (+) at 2j, (-) at 2j+1
    std::vector<int> bOwner, bSlot;       // boundary b: owner module and its export slot
    std::vector<int> exportPort;          // local P ports other modules read
    std::vector<int> exportWatch;         // their watch rows
    std::vector<size_t> smooth;           // root devices held at a tangent
    std::vector<int> smoothBase, smoothPorts;  // their first local port and port count
    std::vector<Diode> diodes;
    std::vector<char> inQ, inC;           // global port / cap membership
    std::vector<int> localOf;             // global port -> local P index or -1

    std::vector<double> tanG, tanI;       // K x K, K
    bool tanValid = false;
    long long gen = 0, clock = 0;
    // Tangents kept for reuse, with their network builds in the slots below under the same generation: a smooth module
    // takes the one whose conductances match the devices' at the sample start, or builds one there.
    struct TanSlot {
        long long gen = -1, used = 0;
        std::vector<double> G, I;
    };
    std::vector<TanSlot> tans;
    long long genNext = 0, tanClock = 0;
    std::vector<double> jNow, iNow;  // the smooth devices' Jacobian blocks and currents at the last swept voltages
    bool nowValid = false;
    std::vector<Alg> algs;
    std::vector<Dyn> dyns;
    int algHint = 0, dynHint = 0;
    std::vector<int> ampMode, seg, ampMode0, seg0, ampModeS, segS;

    // per sample
    mutable std::vector<double> pb0, pbs, rhs, refineStates, fv, pendV, slope;
    std::vector<long long> pendT;
    int pendN = 0;
    bool slopeValid = false;
    std::vector<double> qh, qch, s0, s, s1, s2, lo, d0, d1, dn, x, vP, wA, wE, vwA, vwE, bA, bE, gdA, gdE, gStart, e, iStep, iKap, vStep, vKap;
    bool dStepValid = false;
    // A smooth module's remainder is quadratic through the sample: d0 + (d1 - d0) f + kap f (1 - f), its middle value
    // read from the state at T / 2.
    bool quadratic = false, midValid = false;
    // The remainder's window: the whole sample, or the piece between two points of a boundary input's trajectory.
    long long rw0 = 0, rw1 = kFull;
    std::vector<long long> wins;
    double remF(long long t) const noexcept { return static_cast<double>(t - rw0) / static_cast<double>(rw1 - rw0); }
    double remSpan() const noexcept { return static_cast<double>(rw1 - rw0) / static_cast<double>(kFull); }
    std::vector<double> kap, sMid, xm, vPm, em, wK, vwK, bK, gK;
    const Alg* midAl = nullptr;
    std::vector<double> heard, heardNow, sHeard;  // the inputs and states of the last step
    bool solved = false;
    bool newton = false;  // among several oscillators the remainder is solved by Newton at its knots
    std::vector<double> newtonA, newtonRows, newtonB, newtonD, jMid, linE, linM, factorJ;
    long long factorGen = -1;
    int factorLevel = 0, nResponse = 0, stepsLeft = 0;
    std::vector<int> newtonPiv, newtonAt, smoothAct;  // the smooth devices' active columns
    // the march-free sample
    std::vector<double> bFix, bnd, bndKnot, dKnot, knotRhsBuf, knotB;
    const Alg* fastAl = nullptr;
    const Dyn* fastDyn = nullptr;
    const double* fastQuad = nullptr;
    std::vector<Point> traj;
    int trajCount = 0, trajStart = 0;
    std::vector<long long> bps;
    long long tA = 0, tE = 0;
    const Alg* segAlg = nullptr;

    std::uint64_t algKey() const noexcept {
        std::uint64_t k = 0;
        for (int d : seg)
            k = k * 16 + static_cast<std::uint64_t>(d);
        return k;
    }
    std::uint64_t dynKey() const noexcept {
        std::uint64_t k = algKey();
        for (int m : ampMode)
            k = k * 8 + static_cast<std::uint64_t>(m);
        return k;
    }

    // The slot holding `key` for the current tangent, or the least recently used one to build in; `hint` is the last
    // slot found, which samples mostly ask for again.
    template <class Slot>
    int slotFor(std::vector<Slot>& slots, std::uint64_t key, bool& fresh, int& hint) {
        if (auto& sl = slots[static_cast<size_t>(hint)]; sl.gen == gen && sl.key == key) {
            sl.used = ++clock;
            fresh = false;
            return hint;
        }
        int pick = 0;
        for (int k = 0; k < static_cast<int>(slots.size()); ++k) {
            auto& sl = slots[static_cast<size_t>(k)];
            if (sl.gen == gen && sl.key == key) {
                sl.used = ++clock;
                fresh = false;
                return hint = k;
            }
            if (sl.used < slots[static_cast<size_t>(pick)].used)
                pick = k;
        }
        auto& sl = slots[static_cast<size_t>(pick)];
        sl.key = key;
        sl.gen = gen;
        sl.used = ++clock;
        fresh = true;
        return hint = pick;
    }
};

struct ExactSection {
    int nc = 0, K = 0, nopAll = 0;
    std::vector<size_t> ampIndex;  // section amp -> engine op-amp
    std::vector<int> ampPortG;     // section amp -> global output port
    std::vector<int> ampModule;    // section amp -> module
    std::vector<int> latchAmp;
    std::vector<double> ampG, ampI, ampHv;  // K x K, K, K x nopAll
    std::vector<double> pr, pc, xc, qr, qc;
    std::vector<ExactModule> modules;
    long long revision = -1, liveRevision = -1, sample = 0;
    bool ampReady = false;
    // scratch
    std::vector<double> capSaved, vTmp, iTmp, jTmp, cv, vb, aCur, iCur, vCur, aug, term, sq, t2, t3, t4, t5;
    int nbAll = 0;
    std::vector<int> boundary, zbbPiv;
    std::vector<char> isBoundary;
    std::vector<double> zbb, bRhs;

    double capVolts(const EngineStep& e, int k) const {
        const size_t j = static_cast<size_t>(e.capPorts_[static_cast<size_t>(k)]);
        return e.acrossPort(j, e.node_) + e.eoff_[j];
    }

    // The engine's network at its capacitor waves and root currents: open-circuit root voltages and nodes.
    static void network(EngineStep& e, bool adjusted) {
        e.assembleDrive();
        e.openCircuitVoltages(adjusted);
        e.reconstructNodes(adjusted);
    }

    // The network maps: root open-circuit voltages and capacitor voltages against the capacitor waves and root
    // currents, read off the engine's own transfer.
    void probe(EngineStep& e) {
        std::copy(e.capState_.begin(), e.capState_.end(), capSaved.begin());
        std::fill(e.capState_.begin(), e.capState_.end(), 0.0);
        std::fill(e.ii_.begin(), e.ii_.end(), 0.0);
        const bool adjusted = e.hasAdjustedLiveTransfer();
        network(e, adjusted);
        for (int r = 0; r < K; ++r)
            vb[static_cast<size_t>(r)] = e.vOc_[static_cast<size_t>(r)];
        for (int k = 0; k < nc; ++k)
            cv[static_cast<size_t>(k)] = capVolts(e, k);
        for (int c = 0; c < nc; ++c) {
            e.capState_[static_cast<size_t>(c)] = 1.0;
            network(e, adjusted);
            e.capState_[static_cast<size_t>(c)] = 0.0;
            for (int r = 0; r < K; ++r)
                pr[static_cast<size_t>(r * nc + c)] = e.vOc_[static_cast<size_t>(r)] - vb[static_cast<size_t>(r)];
            for (int k = 0; k < nc; ++k)
                pc[static_cast<size_t>(k * nc + c)] = capVolts(e, k) - cv[static_cast<size_t>(k)];
        }
        network(e, adjusted);
        for (int r = 0; r < K; ++r) {
            e.ii_[static_cast<size_t>(r)] = 1.0;
            e.reconstructNodes(adjusted);
            e.ii_[static_cast<size_t>(r)] = 0.0;
            for (int k = 0; k < nc; ++k)
                xc[static_cast<size_t>(k * K + r)] = cv[static_cast<size_t>(k)] - capVolts(e, k);
        }
        std::copy(capSaved.begin(), capSaved.end(), e.capState_.begin());
        // A BJT's emitter port only returns the other two currents: its column does not drive the network.
        zAct = e.Z_;
        for (int c = 0; c < K; ++c)
            if (e.rootLayout_.redRow[static_cast<size_t>(c)] < 0)
                for (int r = 0; r < K; ++r)
                    zAct[static_cast<size_t>(r * K + c)] = 0.0;
        zData = zAct.data();
        for (auto& m : modules)
            localTransfer(m);
        for (int a = 0; a < nbAll; ++a)
            for (int b = 0; b < nbAll; ++b)
                zbb[static_cast<size_t>(a * nbAll + b)] = zAct[static_cast<size_t>(boundary[static_cast<size_t>(a)] * K + boundary[static_cast<size_t>(b)])];
        if (nbAll > 0 && !luFactor(zbb.data(), zbbPiv.data(), nbAll))
            nbAll = 0;
        revision = e.linearRebuilds();
        liveRevision = e.liveControlRevision();
        for (auto& m : modules) {
            m.gen = ++m.genNext;
            m.tanValid = false;
            m.nowValid = false;
            m.solved = false;
            for (auto& t : m.tans)
                t.gen = -1;
        }
    }

    void localTransfer(ExactModule& m) {
        m.heldStart.assign(1, 0);
        m.heldIndex.clear();
        m.heldWeight.clear();
        for (int r = 0; r < m.nq + m.nc; ++r) {
            const bool portRow = r < m.nq;
            const int g = portRow ? m.port[static_cast<size_t>(r)] : m.cap[static_cast<size_t>(r - m.nq)];
            for (int k : m.outCaps) {
                const double w = portRow ? pr[static_cast<size_t>(g * nc + k)] : pc[static_cast<size_t>(g * nc + k)];
                if (w != 0.0) {
                    m.heldIndex.push_back(k);
                    m.heldWeight.push_back(w);
                }
            }
            for (int c : m.outPorts) {
                const double w = portRow ? -zData[g * K + c] : -xc[static_cast<size_t>(g * K + c)];
                if (w != 0.0) {
                    m.heldIndex.push_back(nc + c);
                    m.heldWeight.push_back(w);
                }
            }
            m.heldStart.push_back(static_cast<int>(m.heldIndex.size()));
        }
        for (int q = 0; q < m.nq; ++q) {
            const int g = m.port[static_cast<size_t>(q)];
            for (int k = 0; k < m.nc; ++k)
                m.prQ[static_cast<size_t>(q * m.nc + k)] = pr[static_cast<size_t>(g * nc + m.cap[static_cast<size_t>(k)])];
            for (int u = 0; u < m.nAct; ++u)
                m.zQ[static_cast<size_t>(q * m.nAct + u)] = zAct[static_cast<size_t>(g * K + m.port[static_cast<size_t>(m.act[static_cast<size_t>(u)])])];
            for (int k = 0; k < m.nc; ++k)
                m.pzT[static_cast<size_t>(k * m.nq + q)] = m.prQ[static_cast<size_t>(q * m.nc + k)];
            for (int u = 0; u < m.nAct; ++u)
                m.pzT[static_cast<size_t>((m.nc + u) * m.nq + q)] = -m.zQ[static_cast<size_t>(q * m.nAct + u)];
        }
        m.pzStart.assign(1, 0);
        m.pzRow.clear();
        m.pzVal.clear();
        for (int u = 0; u < m.na; ++u) {
            for (int p = 0; p < m.K; ++p) {
                const double v = m.pzT[static_cast<size_t>(u * m.nq + p)];
                if (v != 0.0) {
                    m.pzRow.push_back(p);
                    m.pzVal.push_back(v);
                }
            }
            m.pzStart.push_back(static_cast<int>(m.pzRow.size()));
        }
        for (int k = 0; k < m.nc; ++k) {
            const int g = m.cap[static_cast<size_t>(k)];
            for (int c = 0; c < m.nc; ++c)
                m.pcC[static_cast<size_t>(k * m.nc + c)] = pc[static_cast<size_t>(g * nc + m.cap[static_cast<size_t>(c)])];
            for (int u = 0; u < m.nAct; ++u)
                m.xcC[static_cast<size_t>(k * m.nAct + u)] = xc[static_cast<size_t>(g * K + m.port[static_cast<size_t>(m.act[static_cast<size_t>(u)])])];
        }
    }

    // An op-amp's output port is linear in its port voltages and its pole: read both off the device law with the
    // pole held (alpha 0), at zero voltage.
    void prepareAmps(EngineStep& e) {
        std::fill(ampG.begin(), ampG.end(), 0.0);
        std::fill(ampI.begin(), ampI.end(), 0.0);
        std::fill(ampHv.begin(), ampHv.end(), 0.0);
        std::fill(vTmp.begin(), vTmp.end(), 0.0);
        for (int j = 0; j < nopAll; ++j) {
            const size_t ci = ampIndex[static_cast<size_t>(j)];
            const auto& dev = *std::find_if(e.rootDevices_.begin(), e.rootDevices_.end(),
                [&](const RootDevice& d) { return d.kind == DeviceKind::OpAmp && d.compIndex == ci; });
            const double alpha = e.opAmpAlpha_[ci], vp = e.opAmpVp_[ci];
            e.opAmpAlpha_[ci] = 0.0;
            e.opAmpVp_[ci] = 0.0;
            e.currentsForDevice(dev, vTmp.data(), iTmp.data(), jTmp.data());
            const int o = dev.portBase;
            for (int r = o; r < o + 3; ++r) {
                ampI[static_cast<size_t>(r)] = iTmp[static_cast<size_t>(r)];
                for (int c = o; c < o + 3; ++c)
                    ampG[static_cast<size_t>(r * K + c)] = jTmp[static_cast<size_t>(r * K + c)];
            }
            e.opAmpVp_[ci] = 1.0;
            e.currentsForDevice(dev, vTmp.data(), iTmp.data(), nullptr);
            for (int r = o; r < o + 3; ++r)
                ampHv[static_cast<size_t>(r * nopAll + j)] = iTmp[static_cast<size_t>(r)] - ampI[static_cast<size_t>(r)];
            e.opAmpAlpha_[ci] = alpha;
            e.opAmpVp_[ci] = vp;
        }
        ampReady = true;
    }

    // ---- per module ----

    // The smooth devices' currents and Jacobian blocks at local port voltages `v`, into iNow and jNow.
    void sweep(EngineStep& e, ExactModule& m, const double* v) {
        for (int p = 0; p < m.K; ++p)
            vTmp[static_cast<size_t>(m.port[static_cast<size_t>(p)])] = v[p];
        for (size_t d : m.smooth) {
            const auto& dev = e.rootDevices_[d];
            e.currentsForDevice(dev, vTmp.data(), iTmp.data(), jTmp.data());
            const int l0 = m.localOf[static_cast<size_t>(dev.portBase)];
            for (int r = 0; r < dev.numPorts; ++r) {
                m.iNow[static_cast<size_t>(l0 + r)] = iTmp[static_cast<size_t>(dev.portBase + r)];
                for (int c = 0; c < dev.numPorts; ++c)
                    m.jNow[static_cast<size_t>((l0 + r) * m.K + l0 + c)] = jTmp[static_cast<size_t>((dev.portBase + r) * K + dev.portBase + c)];
            }
        }
        m.nowValid = true;
    }

    // The swept currents beyond the current tangent at `v`.
    void remainderNow(const ExactModule& m, const double* v, double* delta) const {
        std::fill(delta, delta + m.K, 0.0);
        for (size_t d = 0; d < m.smooth.size(); ++d) {
            const int l0 = m.smoothBase[d], np = m.smoothPorts[d];
            for (int lr = l0; lr < l0 + np; ++lr) {
                double lin = m.tanI[static_cast<size_t>(lr)];
                for (int c = l0; c < l0 + np; ++c)
                    lin += m.tanG[static_cast<size_t>(lr * m.K + c)] * v[c];
                delta[lr] = m.iNow[static_cast<size_t>(lr)] - lin;
            }
        }
    }

    // How far a tangent's conductances are from the swept ones, relative to the larger of each device's.
    double mismatch(const ExactModule& m, const std::vector<double>& G) const {
        double worst = 0.0;
        for (size_t d = 0; d < m.smooth.size(); ++d) {
            const int l0 = m.smoothBase[d], np = m.smoothPorts[d];
            double scale = 1e-12, err = 0.0;
            for (int r = l0; r < l0 + np; ++r)
                for (int c = l0; c < l0 + np; ++c) {
                    const size_t i = static_cast<size_t>(r * m.K + c);
                    scale = std::max(scale, std::max(std::abs(m.jNow[i]), std::abs(G[i])));
                    err = std::max(err, std::abs(m.jNow[i] - G[i]));
                }
            worst = std::max(worst, err / scale);
        }
        return worst;
    }

    // Keeps the current tangent, takes a kept one, or builds one from the sweep at `v`, whichever first matches.
    void chooseTangent(ExactModule& m, const double* v) {
        const double tol = m.newton ? kNewtonTan : kTanTol;
        if (m.tanValid && mismatch(m, m.tanG) <= tol)
            return;
        ExactModule::TanSlot* best = nullptr;
        double bestErr = tol;
        for (auto& t : m.tans)
            if (t.gen >= 0 && t.gen != m.gen) {
                const double err = mismatch(m, t.G);
                if (err <= bestErr) {
                    bestErr = err;
                    best = &t;
                }
            }
        if (best) {
            std::copy(best->G.begin(), best->G.end(), m.tanG.begin());
            std::copy(best->I.begin(), best->I.end(), m.tanI.begin());
            best->used = ++m.tanClock;
            m.gen = best->gen;
            m.tanValid = true;
            return;
        }
        buildTangent(m, v);
    }

    // The smooth devices' tangent at local port voltages `v`.
    void tangentAt(EngineStep& e, ExactModule& m, const double* v) {
        sweep(e, m, v);
        buildTangent(m, v);
    }

    // The tangent of the sweep at `v`, kept in the least recently used slot.
    void buildTangent(ExactModule& m, const double* v) {
        std::copy(m.jNow.begin(), m.jNow.end(), m.tanG.begin());
        for (size_t d = 0; d < m.smooth.size(); ++d) {
            const int l0 = m.smoothBase[d], np = m.smoothPorts[d];
            for (int r = l0; r < l0 + np; ++r) {
                double i0 = m.iNow[static_cast<size_t>(r)];
                for (int c = l0; c < l0 + np; ++c)
                    i0 -= m.tanG[static_cast<size_t>(r * m.K + c)] * v[c];
                m.tanI[static_cast<size_t>(r)] = i0;
            }
        }
        m.tanValid = true;
        m.gen = ++m.genNext;
        if (m.tans.empty())
            return;
        auto* slot = &m.tans[0];
        for (auto& t : m.tans)
            if (t.used < slot->used)
                slot = &t;
        slot->gen = m.gen;
        slot->used = ++m.tanClock;
        std::copy(m.tanG.begin(), m.tanG.end(), slot->G.begin());
        std::copy(m.tanI.begin(), m.tanI.end(), slot->I.begin());
    }

    // The smooth devices' current beyond their tangent at local port voltages `v`.
    void remainder(EngineStep& e, ExactModule& m, const double* v, double* delta) {
        for (int p = 0; p < m.K; ++p) {
            vTmp[static_cast<size_t>(m.port[static_cast<size_t>(p)])] = v[p];
            delta[p] = 0.0;
        }
        for (size_t d : m.smooth) {
            const auto& dev = e.rootDevices_[d];
            e.currentsForDevice(dev, vTmp.data(), iTmp.data(), nullptr);
            const int l0 = m.localOf[static_cast<size_t>(dev.portBase)];
            for (int lr = l0; lr < l0 + dev.numPorts; ++lr) {
                double lin = m.tanI[static_cast<size_t>(lr)];
                for (int c = l0; c < l0 + dev.numPorts; ++c)
                    lin += m.tanG[static_cast<size_t>(lr * m.K + c)] * v[c];
                delta[lr] = iTmp[static_cast<size_t>(dev.portBase + lr - l0)] - lin;
            }
        }
    }

    // A switching module keeps its tangent while the device law still matches the accepted step.
    bool tangentsHold(EngineStep& e, const ExactModule& m) {
        for (size_t d : m.smooth) {
            const auto& dev = e.rootDevices_[d];
            e.currentsForDevice(dev, e.vv_.data(), iTmp.data(), nullptr);
            for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r) {
                const double i = iTmp[static_cast<size_t>(r)], model = e.ii_[static_cast<size_t>(r)];
                if (!(std::abs(i - model) <= 1e-6 * std::abs(i) + 1e-12))
                    return false;
            }
        }
        return true;
    }

    // The module's network for one linearisation: unknowns x = [capacitor waves; active port currents], rows for
    // the active device ports, the boundary sources and the capacitor voltages.
    bool buildAlg(ExactModule& m, ExactModule::Alg& al) {
        const int Km = m.K, ncm = m.nc, na = m.na, n = m.n, nA = m.nAct;
        auto& G = al.gd;
        for (int r = 0; r < Km; ++r) {
            const int gr = m.port[static_cast<size_t>(r)];
            al.jd[static_cast<size_t>(r)] = ampI[static_cast<size_t>(gr)] + m.tanI[static_cast<size_t>(r)];
            for (int c = 0; c < Km; ++c)
                G[static_cast<size_t>(r * Km + c)] = ampG[static_cast<size_t>(gr * K + m.port[static_cast<size_t>(c)])] +
                                                     m.tanG[static_cast<size_t>(r * Km + c)];
        }
        for (size_t d = 0; d < m.diodes.size(); ++d) {
            const auto& dd = m.diodes[d];
            const size_t p = static_cast<size_t>(dd.port), k = static_cast<size_t>(m.seg[d]);
            G[p * static_cast<size_t>(Km) + p] += dd.g[k];
            al.jd[p] += dd.i0[k];
        }
        al.gdStart.assign(1, 0);
        al.gdCol.clear();
        for (int R = 0; R < m.nActP; ++R) {
            const int r = m.act[static_cast<size_t>(R)];
            for (int c = 0; c < Km; ++c)
                if (G[static_cast<size_t>(r * Km + c)] != 0.0)
                    al.gdCol.push_back(c);
            al.gdStart.push_back(static_cast<int>(al.gdCol.size()));
        }
        auto& M = al.lu;
        std::fill(M.begin(), M.end(), 0.0);
        for (int R = 0; R < m.nActP; ++R) {
            const int r = m.act[static_cast<size_t>(R)];
            double* row = M.data() + R * na;
            for (int c = 0; c < Km; ++c) {
                const double g = G[static_cast<size_t>(r * Km + c)];
                if (g == 0.0)
                    continue;
                const double* prc = m.prQ.data() + c * ncm;
                const double* zc = m.zQ.data() + c * nA;
                for (int k = 0; k < ncm; ++k)
                    row[k] -= g * prc[k];
                for (int u = 0; u < nA; ++u)
                    row[ncm + u] += g * zc[u];
            }
            row[ncm + R] += 1.0;
        }
        for (int b = 0; b < m.nB; ++b) {
            const int q = Km + b, R = m.nActP + b;
            double* row = M.data() + R * na;
            for (int k = 0; k < ncm; ++k)
                row[k] = m.prQ[static_cast<size_t>(q * ncm + k)];
            for (int u = 0; u < nA; ++u)
                row[ncm + u] = -m.zQ[static_cast<size_t>(q * nA + u)];
        }
        for (int k = 0; k < ncm; ++k) {
            double* row = M.data() + (nA + k) * na;
            for (int c = 0; c < ncm; ++c)
                row[c] = m.pcC[static_cast<size_t>(k * ncm + c)];
            for (int u = 0; u < nA; ++u)
                row[ncm + u] = -m.xcC[static_cast<size_t>(k * nA + u)];
        }
        if (!luFactor(M.data(), al.piv.data(), na))
            return false;
        for (int r = 0; r < na; ++r)
            for (int c = 0; c < na; ++c)
                al.luT[static_cast<size_t>(c * na + r)] = M[static_cast<size_t>(r * na + c)];
        al.sp.build(al.luT.data(), na);
        // Ws: a capacitor voltage drives its own row, a pole drives the op-amp rows.
        double* colv = m.e.data();
        for (int st = 0; st < n; ++st) {
            std::fill(colv, colv + na, 0.0);
            if (st < ncm) {
                colv[nA + st] = 1.0;
            } else {
                const int j = m.amp[static_cast<size_t>(st - ncm)];
                for (int R = 0; R < m.nActP; ++R)
                    colv[R] = ampHv[static_cast<size_t>(m.port[static_cast<size_t>(m.act[static_cast<size_t>(R)])] * nopAll + j)];
            }
            al.sp.solve(al.piv.data(), colv, na);
            for (int u = 0; u < na; ++u)
                al.ws[static_cast<size_t>(u * n + st)] = colv[u];
        }
        for (int w = 0; w < m.nw; ++w) {
            const int lw = m.watch[static_cast<size_t>(w)];
            const double* prw = m.prQ.data() + lw * ncm;
            const double* zw = m.zQ.data() + lw * nA;
            for (int st = 0; st < n; ++st) {
                double v = 0.0;
                for (int k = 0; k < ncm; ++k)
                    v += prw[k] * al.ws[static_cast<size_t>(k * n + st)];
                for (int u = 0; u < nA; ++u)
                    v -= zw[u] * al.ws[static_cast<size_t>((ncm + u) * n + st)];
                al.vs[static_cast<size_t>(w * n + st)] = v;
            }
        }
        // The rows the dynamics read, against the right-hand side: transposed solves, one per row.
        const int nr = ncm + m.nw;
        for (int o = 0; o < nr; ++o) {
            double* y = al.rows.data() + o * na;
            std::fill(y, y + na, 0.0);
            if (o < ncm) {
                y[o] = 1.0;
            } else {
                const int lw = m.watch[static_cast<size_t>(o - ncm)];
                for (int k = 0; k < ncm; ++k)
                    y[k] = m.prQ[static_cast<size_t>(lw * ncm + k)];
                for (int u = 0; u < nA; ++u)
                    y[ncm + u] = -m.zQ[static_cast<size_t>(lw * nA + u)];
            }
            al.sp.solveTransposed(al.piv.data(), y, na);
        }
        al.efixStamp = -1;
        al.bwReady = false;
        return true;
    }

    const ExactModule::Alg* alg(ExactModule& m) {
        bool fresh = false;
        auto& al = m.algs[static_cast<size_t>(m.slotFor(m.algs, m.algKey(), fresh, m.algHint))];
        if (fresh) {
            m.segAlg = nullptr;
            if (!buildAlg(m, al)) {
                al.gen = -1;
                return nullptr;
            }
        }
        if (al.efixStamp != sample) {
            // The sample's constant right-hand side: sources and the held rest of the circuit.
            const int Km = m.K;
            for (int R = 0; R < m.nActP; ++R) {
                const int r = m.act[static_cast<size_t>(R)];
                double v = al.jd[static_cast<size_t>(r)];
                for (int k = al.gdStart[static_cast<size_t>(R)]; k < al.gdStart[static_cast<size_t>(R) + 1]; ++k) {
                    const int c = al.gdCol[static_cast<size_t>(k)];
                    v += al.gd[static_cast<size_t>(r * Km + c)] * m.qh[static_cast<size_t>(c)];
                }
                al.efix[static_cast<size_t>(R)] = v;
            }
            for (int b = 0; b < m.nB; ++b)
                al.efix[static_cast<size_t>(m.nActP + b)] = -m.qh[static_cast<size_t>(Km + b)];
            for (int k = 0; k < m.nc; ++k)
                al.efix[static_cast<size_t>(m.nAct + k)] = -m.qch[static_cast<size_t>(k)];
            const int nr = m.nc + m.nw;
            for (int o = 0; o < nr; ++o) {
                const double* y = al.rows.data() + o * m.na;
                double v = o < m.nc ? 0.0 : m.qh[static_cast<size_t>(m.watch[static_cast<size_t>(o - m.nc)])];
                for (int u = 0; u < m.na; ++u)
                    v += y[u] * al.efix[static_cast<size_t>(u)];
                al.rowsFix[static_cast<size_t>(o)] = v;
            }
            al.efixStamp = sample;
        }
        return &al;
    }

    // The boundary voltage `b` reads at grid time `t`: the owner's trajectory, linear between its points.
    double boundaryAt(const ExactModule& m, int b, long long t) const {
        const auto& owner = modules[static_cast<size_t>(m.bOwner[static_cast<size_t>(b)])];
        const int slot = m.bSlot[static_cast<size_t>(b)];
        const auto& tr = owner.traj;
        int k = 1;
        while (k < owner.trajCount - 1 && tr[static_cast<size_t>(k)].t < t)
            ++k;
        const auto& p0 = tr[static_cast<size_t>(k - 1)];
        const auto& p1 = tr[static_cast<size_t>(k)];
        if (p1.t <= p0.t)
            return p1.v[static_cast<size_t>(slot)];
        const double f = std::clamp(static_cast<double>(t - p0.t) / static_cast<double>(p1.t - p0.t), 0.0, 1.0);
        return p0.v[static_cast<size_t>(slot)] + f * (p1.v[static_cast<size_t>(slot)] - p0.v[static_cast<size_t>(slot)]);
    }

    // The affine part of the module's network at grid time `t`: w0 = Minv e(t) and the watched voltages.
    void affineAt(const ExactModule& m, const ExactModule::Alg& al, long long t, double* w0, double* vw) {
        const int na = m.na, ncm = m.nc, nA = m.nAct;
        std::copy(al.efix.begin(), al.efix.begin() + na, w0);
        if (m.quadratic) {
            const double f = m.remF(t);
            for (int R = 0; R < m.nActP; ++R) {
                const size_t r = static_cast<size_t>(m.act[static_cast<size_t>(R)]);
                w0[R] += m.d0[r] + f * (m.d1[r] - m.d0[r]) + m.kap[r] * f * (1.0 - f);
            }
        }
        for (int b = 0; b < m.nB; ++b)
            w0[m.nActP + b] += boundaryAt(m, b, t);
        al.sp.solve(al.piv.data(), w0, na);
        for (int w = 0; w < m.nw; ++w) {
            const int lw = m.watch[static_cast<size_t>(w)];
            const double* prw = m.prQ.data() + lw * ncm;
            const double* zw = m.zQ.data() + lw * nA;
            double v = m.qh[static_cast<size_t>(lw)];
            for (int k = 0; k < ncm; ++k)
                v += prw[k] * w0[k];
            for (int u = 0; u < nA; ++u)
                v -= zw[u] * w0[ncm + u];
            vw[w] = v;
        }
    }

    // Op-amp `j`'s pole rate from its input voltages among the watched voltages `vw`.
    double poleDrive(const EngineStep& e, const ExactModule& m, int j, const double* vw) const {
        const OpAmpModel& oa = e.opAmps_[ampIndex[static_cast<size_t>(m.amp[static_cast<size_t>(j)])]];
        const int wp = m.ampWatch[static_cast<size_t>(2 * j)], wn = m.ampWatch[static_cast<size_t>(2 * j + 1)];
        return OpAmpEngineLaw::alpha(oa, 1.0) * oa.openLoopGain * (vw[wp] - vw[wn]);
    }

    double guardBase(const EngineStep& e, const ExactModule& m, const ExactModule::Guard& gq, const double* vw) const {
        return gq.kind == 0 ? poleDrive(e, m, gq.index, vw) : gq.kind == 2 ? vw[gq.index] : 0.0;
    }

    // The rate an op-amp's pole would follow at state `s`, from the watched voltages' affine part `vw`.
    double rate(const EngineStep& e, const ExactModule& m, const ExactModule::Alg& al, int j, const double* vw, const double* st) const {
        const OpAmpModel& oa = e.opAmps_[ampIndex[static_cast<size_t>(m.amp[static_cast<size_t>(j)])]];
        const int wp = m.ampWatch[static_cast<size_t>(2 * j)], wn = m.ampWatch[static_cast<size_t>(2 * j + 1)];
        double vd = vw[wp] - vw[wn];
        for (int c = 0; c < m.n; ++c)
            vd += (al.vs[static_cast<size_t>(wp * m.n + c)] - al.vs[static_cast<size_t>(wn * m.n + c)]) * st[c];
        return OpAmpEngineLaw::alpha(oa, 1.0) * (oa.openLoopGain * vd - st[m.nc + j]);
    }

    // Phi, G1, G2, G3 at level `level` straight from ten Taylor terms of A h; the step must be short enough.
    // G_k = integral over [0, h] of e^{A (h - tau)} tau^(k-1) dtau.
    double taylor(const EngineStep& e, const ExactModule& m, ExactModule::Dyn& dy, int level, double* Phi, double* G1, double* G2, double* G3) {
        const int n = m.n;
        const size_t nn = static_cast<size_t>(n * n);
        const double h = e.T_ / std::ldexp(1.0, level);
        double* X = aug.data();
        double* P = term.data();
        for (size_t i = 0; i < nn; ++i)
            X[i] = dy.a[i] * h;
        std::fill(P, P + nn, 0.0);
        std::fill(Phi, Phi + nn, 0.0);
        std::fill(G1, G1 + nn, 0.0);
        std::fill(G2, G2 + nn, 0.0);
        std::fill(G3, G3 + nn, 0.0);
        for (int i = 0; i < n; ++i)
            P[i * n + i] = 1.0;
        double fact = 1.0;  // k!
        for (int k = 0; k <= 10; ++k) {
            const double c0 = 1.0 / fact, c1 = h / (fact * (k + 1)), c2 = h * h / (fact * (k + 1) * (k + 2)),
                         c3 = 2.0 * h * h * h / (fact * (k + 1) * (k + 2) * (k + 3));
            for (size_t i = 0; i < nn; ++i) {
                Phi[i] += c0 * P[i];
                G1[i] += c1 * P[i];
                G2[i] += c2 * P[i];
                G3[i] += c3 * P[i];
            }
            if (k == 10)
                break;
            multiply(P, X, sq.data(), n);
            std::copy(sq.begin(), sq.begin() + static_cast<std::ptrdiff_t>(nn), P);
            fact *= (k + 1);
        }
        if (level <= kLevels)
            dy.have[static_cast<size_t>(level)] = 1;
        return h;
    }

    void ensureLevel(const EngineStep& e, const ExactModule& m, const ExactModule::Dyn& dy, int level) {
        if (dy.have[static_cast<size_t>(level)])
            return;
        auto& d = const_cast<ExactModule::Dyn&>(dy);
        const size_t off = static_cast<size_t>(level) * static_cast<size_t>(m.n * m.n);
        taylor(e, m, d, level, d.phi.data() + off, d.g1.data() + off, d.g2.data() + off, d.g3.data() + off);
    }

    void buildDyn(EngineStep& e, ExactModule& m, ExactModule::Dyn& dy, const ExactModule::Alg& al) {
        const int n = m.n, ncm = m.nc;
        const double twoOverT = 2.0 / e.T_;
        auto& A = dy.a;
        std::fill(A.begin(), A.end(), 0.0);
        for (int k = 0; k < ncm; ++k) {
            for (int c = 0; c < n; ++c)
                A[static_cast<size_t>(k * n + c)] = -twoOverT * al.ws[static_cast<size_t>(k * n + c)];
            A[static_cast<size_t>(k * n + k)] += twoOverT;
        }
        dy.guards.clear();
        for (int j = 0; j < m.nop; ++j) {
            const OpAmpModel& oa = e.opAmps_[ampIndex[static_cast<size_t>(m.amp[static_cast<size_t>(j)])]];
            const double sr = OpAmpEngineLaw::maxDv(oa, 1.0), hi = oa.railHigh(), lo = oa.railLow();
            const int wp = m.ampWatch[static_cast<size_t>(2 * j)], wn = m.ampWatch[static_cast<size_t>(2 * j + 1)];
            if (m.ampMode[static_cast<size_t>(j)] == Follow) {
                const double w = OpAmpEngineLaw::alpha(oa, 1.0), a0 = oa.openLoopGain;
                for (int c = 0; c < n; ++c)
                    A[static_cast<size_t>((ncm + j) * n + c)] =
                        w * a0 * (al.vs[static_cast<size_t>(wp * n + c)] - al.vs[static_cast<size_t>(wn * n + c)]);
                A[static_cast<size_t>((ncm + j) * n + ncm + j)] -= w;
            }
            switch (m.ampMode[static_cast<size_t>(j)]) {
            case Follow:
                dy.guards.push_back({0, j, -1.0, sr});
                dy.guards.push_back({0, j, 1.0, sr});
                dy.guards.push_back({1, j, -1.0, hi});
                dy.guards.push_back({1, j, 1.0, -lo});
                break;
            case SlewUp:
                dy.guards.push_back({0, j, 1.0, -sr});
                dy.guards.push_back({1, j, -1.0, hi});
                break;
            case SlewDown:
                dy.guards.push_back({0, j, -1.0, -sr});
                dy.guards.push_back({1, j, 1.0, -lo});
                break;
            case RailHigh:
                dy.guards.push_back({0, j, 1.0, 0.0});
                break;
            default:
                dy.guards.push_back({0, j, -1.0, 0.0});
            }
        }
        for (size_t d = 0; d < m.diodes.size(); ++d) {
            const auto& dd = m.diodes[d];
            const int k = m.seg[d];
            const int w = 2 * m.nop + static_cast<int>(d);
            if (k > 0)
                dy.guards.push_back({2, w, 1.0, -dd.bp[k - 1]});
            if (k < dd.segs - 1)
                dy.guards.push_back({2, w, -1.0, dd.bp[k]});
        }
        const size_t ng = dy.guards.size();
        for (size_t q = 0; q < ng; ++q) {
            const auto& gq = dy.guards[q];
            double* row = dy.g.data() + q * static_cast<size_t>(n);
            std::fill(row, row + n, 0.0);
            if (gq.kind == 0) {
                const int j = gq.index;
                const OpAmpModel& oa = e.opAmps_[ampIndex[static_cast<size_t>(m.amp[static_cast<size_t>(j)])]];
                const double w = OpAmpEngineLaw::alpha(oa, 1.0), a0 = oa.openLoopGain;
                const int wp = m.ampWatch[static_cast<size_t>(2 * j)], wn = m.ampWatch[static_cast<size_t>(2 * j + 1)];
                for (int c = 0; c < n; ++c)
                    row[c] = gq.sign * w * a0 * (al.vs[static_cast<size_t>(wp * n + c)] - al.vs[static_cast<size_t>(wn * n + c)]);
                row[ncm + j] -= gq.sign * w;
            } else if (gq.kind == 1) {
                row[ncm + gq.index] = gq.sign;
            } else {
                for (int c = 0; c < n; ++c)
                    row[c] = gq.sign * al.vs[static_cast<size_t>(gq.index * n + c)];
            }
        }
        // e^{A h} and its input integrals for h = T / 2^k. Pieces are at most T / 16, so the levels
        // from the shortest step that ten Taylor terms resolve up to T / 16 are doubled up from it:
        // Phi(2h) = Phi^2, G1(2h) = G1 + Phi G1, G2(2h) = Phi G2 + G2 + h G1, G3(2h) = Phi G3 + G3 + 2h G2 + h^2 G1.
        // Finer levels come on demand.
        double norm = 0.0;
        for (int c = 0; c < n; ++c) {
            double sum = 0.0;
            for (int r = 0; r < n; ++r)
                sum += std::abs(A[static_cast<size_t>(r * n + c)]);
            norm = std::max(norm, sum);
        }
        std::fill(dy.have.begin(), dy.have.end(), 0);
        const int lowest = m.quadratic ? 0 : kChunkLevel;
        int start = lowest;
        while (norm * e.T_ / std::ldexp(1.0, start) > 0.125)
            ++start;
        const size_t nn = static_cast<size_t>(n * n);
        // A step shorter than the finest stored level starts in scratch.
        const auto at = [&](std::vector<double>& levels, std::vector<double>& scratch, int level) {
            return level <= kLevels ? levels.data() + static_cast<size_t>(level) * nn
                                    : scratch.data() + static_cast<size_t>(level & 1) * nn;
        };
        double* Phi = at(dy.phi, t2, start);
        double* G1 = at(dy.g1, t3, start);
        double* G2 = at(dy.g2, t4, start);
        double* G3 = at(dy.g3, t5, start);
        double h = taylor(e, m, dy, start, Phi, G1, G2, G3);
        for (int level = start - 1; level >= lowest; --level) {
            double* P = at(dy.phi, t2, level);
            double* Q1 = at(dy.g1, t3, level);
            double* Q2 = at(dy.g2, t4, level);
            double* Q3 = at(dy.g3, t5, level);
            if (m.quadratic) {
                multiply(Phi, G3, Q3, n);
                for (size_t i = 0; i < nn; ++i)
                    Q3[i] += G3[i] + 2.0 * h * G2[i] + h * h * G1[i];
            }
            multiply(Phi, G2, Q2, n);
            multiply(Phi, G1, Q1, n);
            for (size_t i = 0; i < nn; ++i) {
                Q2[i] += G2[i] + h * G1[i];
                Q1[i] += G1[i];
            }
            multiply(Phi, Phi, P, n);
            if (level <= kLevels)
                dy.have[static_cast<size_t>(level)] = 1;
            Phi = P;
            G1 = Q1;
            G2 = Q2;
            G3 = Q3;
            h *= 2.0;
        }
        std::fill(dy.quadHave.begin(), dy.quadHave.end(), 0);
        std::fill(dy.responseHave.begin(), dy.responseHave.end(), 0);
    }

    // The quadratic-input step over a window at level L: b(tau) = b0 + (-3 b0 + 4 bm - b1) tau / W
    // + (2 b0 - 4 bm + 2 b1) tau^2 / W^2 through the window's knots.
    const double* quadAt(const EngineStep& e, const ExactModule& m, const ExactModule::Dyn& dy, int L) {
        const size_t nn = static_cast<size_t>(m.n * m.n);
        auto& d = const_cast<ExactModule::Dyn&>(dy);
        double* Q = d.quad.data() + static_cast<size_t>(L * 6) * nn;
        if (d.quadHave[static_cast<size_t>(L)])
            return Q;
        const double W = e.T_ / std::ldexp(1.0, L);
        for (int level = L; level < L + 2; ++level) {
            ensureLevel(e, m, dy, level);
            const size_t off = static_cast<size_t>(level) * nn;
            const double* P1 = dy.g1.data() + off;
            const double* P2 = dy.g2.data() + off;
            const double* P3 = dy.g3.data() + off;
            double* C0 = Q + static_cast<size_t>((level - L) * 3) * nn;
            double* Cm = C0 + nn;
            double* C1 = Cm + nn;
            for (size_t i = 0; i < nn; ++i) {
                C0[i] = P1[i] - 3.0 * P2[i] / W + 2.0 * P3[i] / (W * W);
                Cm[i] = 4.0 * P2[i] / W - 4.0 * P3[i] / (W * W);
                C1[i] = -P2[i] / W + 2.0 * P3[i] / (W * W);
            }
        }
        d.quadHave[static_cast<size_t>(L)] = 1;
        return Q;
    }

    const ExactModule::Dyn* dyn(EngineStep& e, ExactModule& m, const ExactModule::Alg& al) {
        bool fresh = false;
        auto& dy = m.dyns[static_cast<size_t>(m.slotFor(m.dyns, m.dynKey(), fresh, m.dynHint))];
        if (fresh)
            buildDyn(e, m, dy, al);
        return &dy;
    }

    // The segment [tA, tE] of the sample: the affine network parts at both ends for the current linearisation.
    // The capacitor waves and watched voltages of the affine part at grid time t, from the dynamics' rows.
    void affineRows(const ExactModule& m, const ExactModule::Alg& al, long long t, double* w0, double* vw) const {
        const int nr = m.nc + m.nw, na = m.na;
        const double f = m.remF(t);
        double* rhs = m.rhs.data();
        for (int R = 0; R < m.nActP; ++R) {
            const size_t r = static_cast<size_t>(m.act[static_cast<size_t>(R)]);
            rhs[R] = m.quadratic ? m.d0[r] + f * (m.d1[r] - m.d0[r]) + m.kap[r] * f * (1.0 - f) : 0.0;
        }
        for (int b = 0; b < m.nB; ++b)
            rhs[m.nActP + b] = boundaryAt(m, b, t);
        const int nIn = m.nAct;
        for (int o = 0; o < nr; ++o) {
            const double* y = al.rows.data() + o * na;
            double v = al.rowsFix[static_cast<size_t>(o)];
            for (int u = 0; u < nIn; ++u)
                v += y[u] * rhs[u];
            if (o < m.nc)
                w0[o] = v;
            else
                vw[o - m.nc] = v;
        }
    }

    void segment(ExactModule& m, const ExactModule::Alg& al) {
        affineRows(m, al, m.tA, m.wA.data(), m.vwA.data());
        affineRows(m, al, m.tE, m.wE.data(), m.vwE.data());
        m.segAlg = &al;
    }

    // The input b and the guard offsets at both segment ends, for the current modes.
    void inputs(const EngineStep& e, ExactModule& m, const ExactModule::Dyn& dy) {
        const double twoOverT = 2.0 / e.T_;
        for (int end = 0; end < 2; ++end) {
            const double* w0 = end ? m.wE.data() : m.wA.data();
            const double* vw = end ? m.vwE.data() : m.vwA.data();
            double* b = end ? m.bE.data() : m.bA.data();
            double* gd = end ? m.gdE.data() : m.gdA.data();
            for (int k = 0; k < m.nc; ++k)
                b[k] = -twoOverT * w0[k];
            for (int j = 0; j < m.nop; ++j) {
                const double sr = OpAmpEngineLaw::maxDv(e.opAmps_[ampIndex[static_cast<size_t>(m.amp[static_cast<size_t>(j)])]], 1.0);
                const int mode = m.ampMode[static_cast<size_t>(j)];
                b[m.nc + j] = mode == Follow ? poleDrive(e, m, j, vw) : mode == SlewUp ? sr : mode == SlewDown ? -sr : 0.0;
            }
            for (size_t q = 0; q < dy.guards.size(); ++q)
                gd[q] = dy.guards[q].sign * guardBase(e, m, dy.guards[q], vw) + dy.guards[q].constant;
        }
        if (!m.quadratic)
            return;
        // Inside a segment the bump exceeds its chord by kap (f - fA)(fE - f): its response through the network.
        const auto& al = *m.segAlg;
        const int nr = m.nc + m.nw;
        for (int o = 0; o < nr; ++o) {
            const double* y = al.rows.data() + o * m.na;
            double v = 0.0;
            for (int R = 0; R < m.nActP; ++R)
                v += y[R] * m.kap[static_cast<size_t>(m.act[static_cast<size_t>(R)])];
            if (o < m.nc)
                m.wK[static_cast<size_t>(o)] = v;
            else
                m.vwK[static_cast<size_t>(o - m.nc)] = v;
        }
        for (int k = 0; k < m.nc; ++k)
            m.bK[static_cast<size_t>(k)] = -twoOverT * m.wK[static_cast<size_t>(k)];
        for (int j = 0; j < m.nop; ++j)
            m.bK[static_cast<size_t>(m.nc + j)] = m.ampMode[static_cast<size_t>(j)] == Follow ? poleDrive(e, m, j, m.vwK.data()) : 0.0;
        for (size_t q = 0; q < dy.guards.size(); ++q)
            m.gK[q] = dy.guards[q].sign * guardBase(e, m, dy.guards[q], m.vwK.data());
    }

    // Affine parts at grid time t inside the current segment (exact: they are affine in t there).
    double segFrac(const ExactModule& m, long long t) const {
        return m.tE > m.tA ? static_cast<double>(t - m.tA) / static_cast<double>(m.tE - m.tA) : 0.0;
    }

    void propagate(const EngineStep& e, const ExactModule& m, const ExactModule::Dyn& dy, const double* from, double* to,
                   long long t, int level) {
        ensureLevel(e, m, dy, level);
        const int n = m.n;
        const size_t off = static_cast<size_t>(level) * static_cast<size_t>(n * n);
        const double* phi = dy.phi.data() + off;
        const double* g1 = dy.g1.data() + off;
        const double* g2 = dy.g2.data() + off;
        const double span = static_cast<double>(m.tE - m.tA) * e.T_ / static_cast<double>(kFull);
        const double f = segFrac(m, t);
        double* b0 = m.pb0.data();
        double* slope = m.pbs.data();
        for (int c = 0; c < n; ++c) {
            const double db = m.bE[static_cast<size_t>(c)] - m.bA[static_cast<size_t>(c)];
            b0[c] = m.bA[static_cast<size_t>(c)] + f * db;
            slope[c] = span > 0.0 ? db / span : 0.0;
        }
        if (m.quadratic) {
            const double fA = m.remF(m.tA), fE = m.remF(m.tE), fq = m.remF(t), tw = e.T_ * m.remSpan();
            const double q0 = (fq - fA) * (fE - fq), q1 = (fA + fE - 2.0 * fq) / tw;
            for (int c = 0; c < n; ++c) {
                b0[c] += m.bK[static_cast<size_t>(c)] * q0;
                slope[c] += m.bK[static_cast<size_t>(c)] * q1;
            }
            const double* g3 = dy.g3.data() + off;
            const double q2 = -1.0 / (tw * tw);
            for (int r = 0; r < n; ++r) {
                double v = 0.0;
                for (int c = 0; c < n; ++c)
                    v += phi[r * n + c] * from[c] + g1[r * n + c] * b0[c] + g2[r * n + c] * slope[c] + g3[r * n + c] * m.bK[static_cast<size_t>(c)] * q2;
                to[r] = v;
            }
            return;
        }
        for (int r = 0; r < n; ++r) {
            double v = 0.0;
            for (int c = 0; c < n; ++c)
                v += phi[r * n + c] * from[c] + g1[r * n + c] * b0[c] + g2[r * n + c] * slope[c];
            to[r] = v;
        }
    }

    double guardAt(const ExactModule& m, const ExactModule::Dyn& dy, size_t q, const double* st, long long t) const {
        const double f = segFrac(m, t);
        double g = m.gdA[q] + f * (m.gdE[q] - m.gdA[q]);
        if (m.quadratic) {
            const double fq = m.remF(t);
            g += m.gK[q] * (fq - m.remF(m.tA)) * (m.remF(m.tE) - fq);
        }
        const double* row = dy.g.data() + q * static_cast<size_t>(m.n);
        for (int c = 0; c < m.n; ++c)
            g += row[c] * st[c];
        return g;
    }
    bool crossed(const ExactModule& m, const ExactModule::Dyn& dy, const double* st, long long t) const {
        for (size_t q = 0; q < dy.guards.size(); ++q) {
            const double g = guardAt(m, dy, q, st, t);
            if (g < 0.0 && g < m.gStart[q])
                return true;
        }
        return false;
    }

    // The mode the state is in at grid time t: each diode on the segment its voltage selects, each op-amp on a rail
    // it pushes against, slewing where its pole asks more than the slew rate, else following its pole.
    const ExactModule::Alg* settle(EngineStep& e, ExactModule& m, double* st, long long t) {
        const ExactModule::Alg* al = nullptr;
        std::vector<double>& vw = m.lo;
        for (int pass = 0; pass < 8; ++pass) {
            al = alg(m);
            if (!al)
                return nullptr;
            if (m.diodes.empty())
                break;
            segment(m, *al);
            const double f = segFrac(m, t);
            for (int w = 0; w < m.nw; ++w)
                vw[static_cast<size_t>(w)] = m.vwA[static_cast<size_t>(w)] + f * (m.vwE[static_cast<size_t>(w)] - m.vwA[static_cast<size_t>(w)]);
            bool moved = false;
            for (size_t d = 0; d < m.diodes.size(); ++d) {
                const auto& dd = m.diodes[d];
                const int w = 2 * m.nop + static_cast<int>(d);
                double v = vw[static_cast<size_t>(w)];
                for (int c = 0; c < m.n; ++c)
                    v += al->vs[static_cast<size_t>(w * m.n + c)] * st[c];
                int& k = m.seg[d];
                if (k > 0 && v < dd.bp[k - 1]) {
                    --k;
                    moved = true;
                } else if (k < dd.segs - 1 && v > dd.bp[k]) {
                    ++k;
                    moved = true;
                }
            }
            if (!moved)
                break;
        }
        al = alg(m);
        if (!al)
            return nullptr;
        if (m.nop > 0) {
            if (m.segAlg != al)
                segment(m, *al);
            const double f = segFrac(m, t);
            // Mid-segment the remainder's bend counts, as in the guards: a mode picked without it is left on the next grid step.
            const double q = m.quadratic && t > m.tA ? (m.remF(t) - m.remF(m.tA)) * (m.remF(m.tE) - m.remF(t)) : 0.0;
            for (int w = 0; w < m.nw; ++w)
                vw[static_cast<size_t>(w)] = m.vwA[static_cast<size_t>(w)] + f * (m.vwE[static_cast<size_t>(w)] - m.vwA[static_cast<size_t>(w)]) + q * m.vwK[static_cast<size_t>(w)];
            for (int j = 0; j < m.nop; ++j) {
                const OpAmpModel& oa = e.opAmps_[ampIndex[static_cast<size_t>(m.amp[static_cast<size_t>(j)])]];
                double& vp = st[m.nc + j];
                vp = std::clamp(vp, oa.railLow(), oa.railHigh());
                const double r = rate(e, m, *al, j, vw.data(), st), sr = OpAmpEngineLaw::maxDv(oa, 1.0);
                m.ampMode[static_cast<size_t>(j)] = vp >= oa.railHigh() && r >= 0.0 ? RailHigh
                                                    : vp <= oa.railLow() && r <= 0.0 ? RailLow
                                                    : r >= sr                         ? SlewUp
                                                    : r <= -sr                        ? SlewDown
                                                                                      : Follow;
            }
        }
        return al;
    }

    // The full module state at grid time t: x = Ws s + w0(t), and the local port voltages.
    void fullState(ExactModule& m, const ExactModule::Alg& al, const double* st, long long t, double* x, double* vP) {
        affineAt(m, al, t, x, m.lo.data());
        for (int u = 0; u < m.na; ++u) {
            double v = x[u];
            const double* wsu = al.ws.data() + u * m.n;
            for (int c = 0; c < m.n; ++c)
                v += wsu[c] * st[c];
            x[u] = v;
        }
        portVolts(m, x, vP);
    }

    // The local port voltages from the unknowns x: the held part plus the nonzero [pr, -Z] couplings.
    void portVolts(const ExactModule& m, const double* x, double* vP) const {
        std::copy(m.qh.begin(), m.qh.begin() + m.K, vP);
        for (int u = 0; u < m.na; ++u) {
            const double xu = x[u];
            for (int k = m.pzStart[static_cast<size_t>(u)]; k < m.pzStart[static_cast<size_t>(u) + 1]; ++k)
                vP[m.pzRow[static_cast<size_t>(k)]] += m.pzVal[static_cast<size_t>(k)] * xu;
        }
    }

    // A smooth module's sample without the march: with its op-amps following and no breakpoint inside, the input b is
    // quadratic through the sample, so the states at T / 2 and T come straight from the knots' inputs. Returns false
    // where a guard would ask for the march.
    void solveAt(ExactModule& m, const ExactModule::Alg& al, const double* rhs, const double* st, double* x, double* vP) {
        std::copy(al.efix.begin(), al.efix.begin() + m.na, x);
        for (int u = 0; u < m.nAct; ++u)
            x[u] += rhs[u];
        al.sp.solve(al.piv.data(), x, m.na);
        for (int u = 0; u < m.na; ++u) {
            const double* wsu = al.ws.data() + u * m.n;
            double v = x[u];
            for (int c = 0; c < m.n; ++c)
                v += wsu[c] * st[c];
            x[u] = v;
        }
        portVolts(m, x, vP);
    }

    void knotRhs(const ExactModule& m, const double* d, const double* bnd, double* rhs) const {
        for (int R = 0; R < m.nActP; ++R)
            rhs[R] = d[m.act[static_cast<size_t>(R)]];
        for (int b = 0; b < m.nB; ++b)
            rhs[m.nActP + b] = bnd[b];
    }

    // The dynamics input at a knot and the guards there.
    void knotInput(const ExactModule& m, const ExactModule::Alg& al, const double* rhs, double* b) const {
        for (int c = 0; c < m.n; ++c) {
            const double* row = al.bw.data() + c * m.nAct;
            double v = m.bFix[static_cast<size_t>(c)];
            for (int u = 0; u < m.nAct; ++u)
                v += row[u] * rhs[u];
            b[c] = v;
        }
    }

    bool guardsHold(const EngineStep& e, ExactModule& m, const ExactModule::Alg& al, const ExactModule::Dyn& dy, const double* rhs,
                    const double* st) const {
        double* vw = m.lo.data();
        for (int w = 0; w < m.nw; ++w) {
            const double* y = al.rows.data() + (m.nc + w) * m.na;
            double v = al.rowsFix[static_cast<size_t>(m.nc + w)];
            for (int u = 0; u < m.nAct; ++u)
                v += y[u] * rhs[u];
            vw[w] = v;
        }
        for (size_t q = 0; q < dy.guards.size(); ++q) {
            const auto& gq = dy.guards[q];
            double g = gq.sign * guardBase(e, m, gq, vw) + gq.constant;
            const double* row = dy.g.data() + q * static_cast<size_t>(m.n);
            for (int c = 0; c < m.n; ++c)
                g += row[c] * st[c];
            if (!(g > 0.0))
                return false;
        }
        return true;
    }

    void inputRows(const EngineStep& e, const ExactModule& m, ExactModule::Alg& a) const {
        if (a.bwReady)
            return;
        const double twoOverT = 2.0 / e.T_;
        for (int c = 0; c < m.n; ++c) {
            double* row = a.bw.data() + c * m.nAct;
            for (int u = 0; u < m.nAct; ++u) {
                if (c < m.nc) {
                    row[u] = -twoOverT * a.rows[static_cast<size_t>(c * m.na + u)];
                } else {
                    const int j = c - m.nc;
                    const OpAmpModel& oa = e.opAmps_[ampIndex[static_cast<size_t>(m.amp[static_cast<size_t>(j)])]];
                    const int wp = m.ampWatch[static_cast<size_t>(2 * j)], wn = m.ampWatch[static_cast<size_t>(2 * j + 1)];
                    row[u] = OpAmpEngineLaw::alpha(oa, 1.0) * oa.openLoopGain *
                             (a.rows[static_cast<size_t>((m.nc + wp) * m.na + u)] - a.rows[static_cast<size_t>((m.nc + wn) * m.na + u)]);
                }
            }
        }
        a.bwReady = true;
    }

    // Prepares the sample's fixed parts; false when the march is needed.
    bool fastSetup(EngineStep& e, ExactModule& m) {
        const long long mid = (m.rw0 + m.rw1) / 2;
        for (auto it = std::upper_bound(m.bps.begin(), m.bps.end(), m.rw0); it != m.bps.end() && *it < m.rw1; ++it)
            if (*it != mid)
                return false;
        m.ampMode = m.ampMode0;
        std::copy(m.s0.begin(), m.s0.end(), m.s.begin());
        m.tA = m.rw0;
        m.tE = mid;
        m.segAlg = nullptr;
        const ExactModule::Alg* al = settle(e, m, m.s.data(), m.rw0);
        if (!al)
            return false;
        for (int j = 0; j < m.nop; ++j)
            if (m.ampMode[static_cast<size_t>(j)] != Follow)
                return false;
        const ExactModule::Dyn* dy = dyn(e, m, *al);
        auto& a = const_cast<ExactModule::Alg&>(*al);
        inputRows(e, m, a);
        const double twoOverT = 2.0 / e.T_;
        for (int k = 0; k < m.nc; ++k)
            m.bFix[static_cast<size_t>(k)] = -twoOverT * al->rowsFix[static_cast<size_t>(k)];
        for (int j = 0; j < m.nop; ++j)
            m.bFix[static_cast<size_t>(m.nc + j)] = poleDrive(e, m, j, al->rowsFix.data() + m.nc);
        for (int b = 0; b < m.nB; ++b) {
            m.bnd[static_cast<size_t>(3 * b)] = boundaryAt(m, b, m.rw0);
            m.bnd[static_cast<size_t>(3 * b + 1)] = boundaryAt(m, b, mid);
            m.bnd[static_cast<size_t>(3 * b + 2)] = boundaryAt(m, b, m.rw1);
        }
        m.fastAl = al;
        m.fastDyn = dy;
        m.fastQuad = quadAt(e, m, *dy, levelOf(m.rw1 - m.rw0));
        return true;
    }

    // One pass from d0, d1 and kap: the states and port voltages at T / 2 and T.
    bool fastPass(const EngineStep& e, ExactModule& m) {
        const auto& al = *m.fastAl;
        const auto& dy = *m.fastDyn;
        const int n = m.n, nA = m.nAct;
        const size_t nn = static_cast<size_t>(n * n);
        double* rhs = m.knotRhsBuf.data();
        double* b = m.knotB.data();
        double* bn = m.bndKnot.data();
        for (int k = 0; k < 3; ++k) {
            for (int p = 0; p < m.K; ++p) {
                const size_t q = static_cast<size_t>(p);
                m.dKnot[q] = k == 0 ? m.d0[q] : k == 2 ? m.d1[q] : 0.5 * (m.d0[q] + m.d1[q]) + 0.25 * m.kap[q];
            }
            for (int bb = 0; bb < m.nB; ++bb)
                bn[bb] = m.bnd[static_cast<size_t>(3 * bb + k)];
            knotRhs(m, m.dKnot.data(), bn, rhs + k * nA);
            knotInput(m, al, rhs + k * nA, b + k * n);
        }
        const int L = levelOf(m.rw1 - m.rw0);
        for (int half = 0; half < 2; ++half) {
            const double* P = dy.phi.data() + static_cast<size_t>(L + half) * nn;
            const double* C = m.fastQuad + static_cast<size_t>(half * 3) * nn;
            double* out = half == 0 ? m.s.data() : m.sMid.data();
            for (int r = 0; r < n; ++r) {
                double v = 0.0;
                for (int c = 0; c < n; ++c)
                    v += P[r * n + c] * m.s0[static_cast<size_t>(c)] + C[r * n + c] * b[c] + C[nn + r * n + c] * b[n + c] +
                         C[2 * nn + r * n + c] * b[2 * n + c];
                out[r] = v;
            }
        }
        if (!guardsHold(e, m, al, dy, rhs + nA, m.sMid.data()) || !guardsHold(e, m, al, dy, rhs + 2 * nA, m.s.data()))
            return false;
        solveAt(m, al, rhs + 2 * nA, m.s.data(), m.x.data(), m.vP.data());
        solveAt(m, al, rhs + nA, m.sMid.data(), m.xm.data(), m.vPm.data());
        return true;
    }

    // The exported trajectory of a fast sample: its start, middle where the chord needs it, and end.
    void fastRecord(ExactModule& m) {
        if (m.exportPort.empty())
            return;
        const size_t ne = m.exportPort.size();
        double* v = m.fv.data();
        if (m.rw0 == 0) {
            m.trajCount = 0;
            m.pendN = 0;
            const auto& al = *m.fastAl;
            for (size_t k = 0; k < ne; ++k) {
                const int w = m.exportWatch[k];
                const double* y = al.rows.data() + (m.nc + w) * m.na;
                double vk = al.rowsFix[static_cast<size_t>(m.nc + w)];
                for (int u = 0; u < m.nAct; ++u)
                    vk += y[u] * m.knotRhsBuf[static_cast<size_t>(u)];
                for (int c = 0; c < m.n; ++c)
                    vk += al.vs[static_cast<size_t>(w * m.n + c)] * m.s0[static_cast<size_t>(c)];
                v[k] = vk;
            }
            append(m, 0, v);
        }
        for (size_t k = 0; k < ne; ++k)
            v[k] = m.vPm[static_cast<size_t>(m.exportPort[k])];
        pend(m, (m.rw0 + m.rw1) / 2, v);
        for (size_t k = 0; k < ne; ++k)
            v[k] = m.vP[static_cast<size_t>(m.exportPort[k])];
        if (m.rw1 < kFull) {
            pend(m, m.rw1, v);
            return;
        }
        if (m.pendN > 0 && !chordHolds(m, kFull, v))
            flush(m);
        m.pendN = 0;
        append(m, kFull, v);
    }

    // A point of the exported trajectory, from the watched rows of the current segment.
    void record(ExactModule& m, const ExactModule::Alg& al, const double* st, long long t) {
        if (m.exportPort.empty() || m.trajCount >= static_cast<int>(m.traj.size()))
            return;
        const bool inSegment = m.segAlg == &al && t >= m.tA && t <= m.tE;
        const double* vw = m.lo.data();
        if (inSegment) {
            const double f = segFrac(m, t);
            for (int w = 0; w < m.nw; ++w)
                m.lo[static_cast<size_t>(w)] = m.vwA[static_cast<size_t>(w)] + f * (m.vwE[static_cast<size_t>(w)] - m.vwA[static_cast<size_t>(w)]);
        } else {
            affineRows(m, al, t, m.x.data(), m.lo.data());
        }
        double* v = m.fv.data() + 3 * m.exportPort.size();
        for (size_t k = 0; k < m.exportWatch.size(); ++k) {
            const int w = m.exportWatch[k];
            double vk = vw[w];
            for (int c = 0; c < m.n; ++c)
                vk += al.vs[static_cast<size_t>(w * m.n + c)] * st[c];
            v[k] = vk;
        }
        if (m.pendN > 0 && !chordHolds(m, t, v))
            flush(m);
        m.pendN = 0;
        append(m, t, v);
        m.slopeValid = false;
    }

    void append(ExactModule& m, long long t, const double* v) {
        if (m.trajCount >= static_cast<int>(m.traj.size()))
            return;
        auto& pt = m.traj[static_cast<size_t>(m.trajCount++)];
        pt.t = t;
        std::copy(v, v + m.exportPort.size(), pt.v.begin());
    }

    // The unrecorded piece ends since the last recorded point lie within kTrajTol of the chord to (t, v).
    bool chordHolds(const ExactModule& m, long long t, const double* v) const {
        const size_t ne = m.exportPort.size();
        const auto& r = m.traj[static_cast<size_t>(m.trajCount - 1)];
        const double span = static_cast<double>(t - r.t);
        for (int i = 0; i < m.pendN; ++i) {
            const double f = static_cast<double>(m.pendT[static_cast<size_t>(i)] - r.t) / span;
            for (size_t k = 0; k < ne; ++k)
                if (std::abs(m.pendV[static_cast<size_t>(i) * ne + k] - (r.v[k] + f * (v[k] - r.v[k]))) > kTrajTol)
                    return false;
        }
        return true;
    }

    void pend(ExactModule& m, long long t, const double* v) {
        if (m.pendN == static_cast<int>(m.pendT.size()) || !chordHolds(m, t, v))
            flush(m);
        m.pendT[static_cast<size_t>(m.pendN)] = t;
        std::copy(v, v + m.exportPort.size(), m.pendV.begin() + static_cast<std::ptrdiff_t>(static_cast<size_t>(m.pendN) * m.exportPort.size()));
        ++m.pendN;
    }

    // Records the newest pending point: the earlier ones were within the chord to it when it was added.
    void flush(ExactModule& m) {
        if (m.pendN > 0)
            append(m, m.pendT[static_cast<size_t>(m.pendN - 1)], m.pendV.data() + static_cast<size_t>(m.pendN - 1) * m.exportPort.size());
        m.pendN = 0;
    }

    // The exported voltages at grid time t inside the current segment.
    void exported(const ExactModule& m, const ExactModule::Alg& al, const double* st, long long t, double* out) const {
        const double f = segFrac(m, t);
        for (size_t k = 0; k < m.exportWatch.size(); ++k) {
            const size_t w = static_cast<size_t>(m.exportWatch[k]);
            double v = m.vwA[w] + f * (m.vwE[w] - m.vwA[w]);
            for (int c = 0; c < m.n; ++c)
                v += al.vs[w * static_cast<size_t>(m.n) + static_cast<size_t>(c)] * st[c];
            out[k] = v;
        }
    }

    // Modules reading a switching module interpolate its exported voltages linearly between recorded points, so a
    // piece end is recorded where dropping it would put an earlier one more than kTrajTol off the chord, and a piece
    // that bends (an exponential right after a switch) is halved until its halves do not.
    void follow(const EngineStep& e, ExactModule& m, const ExactModule::Dyn& dy, const ExactModule::Alg& al, const double* from,
                long long t, long long piece, const double* to) {
        const size_t ne = m.exportPort.size();
        double* v0 = m.fv.data();
        double* v1 = v0 + ne;
        double* vm = v1 + ne;
        exported(m, al, from, t, v0);
        exported(m, al, to, t + piece, v1);
        const double h = static_cast<double>(piece);
        bool check = !m.slopeValid && piece > 1;
        for (size_t k = 0; k < ne && !check && piece > 1; ++k)
            check = std::abs((v1[k] - v0[k]) / h - m.slope[k]) * h * 0.125 > kTrajTol;
        if (check) {
            double* mid = m.refineStates.data();
            propagate(e, m, dy, from, mid, t, levelOf(piece / 2));
            exported(m, al, mid, t + piece / 2, vm);
            bool bent = false;
            for (size_t k = 0; k < ne; ++k)
                bent |= std::abs(vm[k] - 0.5 * (v0[k] + v1[k])) > kTrajTol;
            if (bent) {
                refine(e, m, dy, al, from, t, piece, to, 0);
                exported(m, al, to, t + piece, v1);
                pend(m, t + piece, v1);
                m.slopeValid = false;
                return;
            }
        }
        pend(m, t + piece, v1);
        for (size_t k = 0; k < ne; ++k)
            m.slope[k] = (v1[k] - v0[k]) / h;
        m.slopeValid = true;
    }

    // Offers the interior points of a bending piece to the trajectory, in time order.
    void refine(const EngineStep& e, ExactModule& m, const ExactModule::Dyn& dy, const ExactModule::Alg& al, const double* from,
                long long t, long long piece, const double* to, int depth) {
        if (piece < 2 || depth >= kRefineDepth)
            return;
        const size_t ne = m.exportPort.size();
        double* mid = m.refineStates.data() + static_cast<size_t>(depth + 1) * static_cast<size_t>(m.n);
        double* v = m.fv.data() + 4 * ne;
        propagate(e, m, dy, from, mid, t, levelOf(piece / 2));
        exported(m, al, from, t, v);
        exported(m, al, mid, t + piece / 2, v + ne);
        exported(m, al, to, t + piece, v + 2 * ne);
        bool bent = false;
        for (size_t k = 0; k < ne; ++k)
            bent |= std::abs(v[ne + k] - 0.5 * (v[k] + v[2 * ne + k])) > kTrajTol;
        if (!bent)
            return;
        refine(e, m, dy, al, from, t, piece / 2, mid, depth + 1);
        exported(m, al, mid, t + piece / 2, v + ne);
        pend(m, t + piece / 2, v + ne);
        refine(e, m, dy, al, mid, t + piece / 2, piece / 2, to, depth + 1);
    }

    // One march through the sample from s0 with the remainder ramp d0 -> d1: s ends at the sample end, x and vP
    // hold the end state.
    bool march(EngineStep& e, ExactModule& m) {
        m.ampMode = m.ampMode0;
        m.seg = m.seg0;
        const bool first = m.rw0 == 0;
        if (first || m.newton) {
            m.trajCount = first ? 0 : m.trajStart;
            m.pendN = 0;
        }
        m.midValid = false;
        m.slopeValid = false;
        double* s = m.s.data();
        std::copy(m.s0.begin(), m.s0.end(), s);
        long long t = m.rw0;
        size_t nextBp = static_cast<size_t>(std::upper_bound(m.bps.begin(), m.bps.end(), m.rw0) - m.bps.begin());
        m.tA = t;
        m.tE = nextBp < m.bps.size() ? std::min(m.bps[nextBp], m.rw1) : m.rw1;
        m.segAlg = nullptr;
        const ExactModule::Alg* al = settle(e, m, s, t);
        if (!al)
            return false;
        if (m.segAlg != al)
            segment(m, *al);
        if (first)
            record(m, *al, s, t);
        int events = 0;
        bool spent = false;
        const auto pendExported = [&] {
            exported(m, *al, s, t, m.fv.data() + m.exportPort.size());
            pend(m, t, m.fv.data() + m.exportPort.size());
        };
        while (t < m.rw1) {
            const ExactModule::Dyn* dy = dyn(e, m, *al);
            if (m.segAlg != al)
                segment(m, *al);
            inputs(e, m, *dy);
            for (size_t q = 0; q < dy->guards.size(); ++q)
                m.gStart[q] = std::min(guardAt(m, *dy, q, s, t), 0.0);
            bool hit = false;
            while (t < m.tE && !hit) {
                long long piece = std::min(kChunk, m.tE - t);
                piece = floorPow2(piece);
                propagate(e, m, *dy, s, m.s1.data(), t, levelOf(piece));
                if (spent || !crossed(m, *dy, m.s1.data(), t + piece)) {
                    if (m.switching && !m.exportPort.empty())
                        follow(e, m, *dy, *al, s, t, piece, m.s1.data());
                    std::copy(m.s1.begin(), m.s1.end(), m.s.begin());
                    t += piece;
                    continue;
                }
                // Bisect on the grid: keep the last point before the switch, then step one grid unit past it.
                std::copy(m.s.begin(), m.s.end(), m.s2.begin());
                long long tl = t;
                while (piece > 1) {
                    piece >>= 1;
                    propagate(e, m, *dy, m.s2.data(), m.s1.data(), tl, levelOf(piece));
                    if (!crossed(m, *dy, m.s1.data(), tl + piece)) {
                        std::copy(m.s1.begin(), m.s1.end(), m.s2.begin());
                        tl += piece;
                    }
                }
                propagate(e, m, *dy, m.s2.data(), s, tl, kLevels);
                t = tl + 1;
                hit = true;
            }
            if (!hit) {
                if (t >= m.rw1)
                    break;
                if (m.quadratic && t == (m.rw0 + m.rw1) / 2) {
                    std::copy(m.s.begin(), m.s.end(), m.sMid.begin());
                    m.midAl = al;
                    m.midValid = true;
                }
                // A segment end is a point only where the chord through it needs one.
                if (!m.exportPort.empty()) {
                    if (!m.switching) {
                        pendExported();
                    }
                    m.slopeValid = false;
                }
                // Next segment of the boundary inputs.
                ++nextBp;
                m.tA = t;
                m.tE = nextBp < m.bps.size() ? std::min(m.bps[nextBp], m.rw1) : m.rw1;
                // The new segment starts where the last one ended.
                std::copy(m.wE.begin(), m.wE.end(), m.wA.begin());
                std::copy(m.vwE.begin(), m.vwE.end(), m.vwA.begin());
                affineRows(m, *al, m.tE, m.wE.data(), m.vwE.data());
                continue;
            }
            if (++events > kMaxEvents)
                return false;
            al = settle(e, m, s, t);
            if (!al)
                return false;
            // Out of flips an op-amp keeps the output it reached, as on a rail, and goes on from it in the next sample.
            if (latchAmp.size() > 1 && events == kMostFlips) {
                spent = true;
                std::ranges::replace_if(m.ampMode, [](int mode) { return mode < RailHigh; }, RailHigh);
            }
            if (m.segAlg != al)
                segment(m, *al);
            // A switch bends the exported voltage at most: its point is kept where the chord needs it.
            if (!m.exportPort.empty()) {
                pendExported();
                m.slopeValid = false;
            }
        }
        if (m.rw1 == kFull)
            record(m, *al, s, kFull);
        else if (!m.exportPort.empty())
            pendExported();
        fullState(m, *al, s, m.rw1, m.x.data(), m.vP.data());
        return true;
    }
    std::vector<int> latchAmpLocal;  // latches of the switching module, as its local amps

    // SPICE's bypass: a module whose inputs stand where they were at its last step, which left its states in place, has
    // nothing to solve and holds.
    bool rests(ExactModule& m) const {
        bool still = m.solved;
        for (int c = 0; c < m.n; ++c)
            still = still && std::abs(m.s[static_cast<size_t>(c)] - m.s0[static_cast<size_t>(c)]) < kStillState &&
                    std::abs(m.s0[static_cast<size_t>(c)] - m.sHeard[static_cast<size_t>(c)]) < kStillState;
        size_t at = 0;
        const auto hear = [&](double v) {
            still = still && std::abs(v - m.heard[at]) < kStillInput;
            m.heardNow[at++] = v;
        };
        for (double v : m.qh)
            hear(v);
        for (double v : m.qch)
            hear(v);
        for (int b = 0; b < m.nB; ++b) {
            const auto& owner = modules[static_cast<size_t>(m.bOwner[static_cast<size_t>(b)])];
            const auto ends = std::minmax_element(owner.traj.begin(), owner.traj.begin() + owner.trajCount, [&](const auto& a, const auto& c) {
                return a.v[static_cast<size_t>(m.bSlot[static_cast<size_t>(b)])] < c.v[static_cast<size_t>(m.bSlot[static_cast<size_t>(b)])];
            });
            hear(ends.first->v[static_cast<size_t>(m.bSlot[static_cast<size_t>(b)])]);
            hear(ends.second->v[static_cast<size_t>(m.bSlot[static_cast<size_t>(b)])]);
        }
        if (still) {
            if (m.trajCount > 0) {
                std::swap(m.traj[1].v, m.traj[static_cast<size_t>(m.trajCount - 1)].v);
                m.traj[0].v = m.traj[1].v;
                m.traj[1].t = kFull;
                m.trajCount = 2;
            }
            return true;
        }
        std::swap(m.heard, m.heardNow);
        m.sHeard = m.s0;
        m.solved = true;
        return false;
    }

    bool stepModule(EngineStep& e, ExactModule& m) {
        // Start state.
        for (int k = 0; k < m.nc; ++k)
            m.s0[static_cast<size_t>(k)] = e.capVolts_[static_cast<size_t>(m.cap[static_cast<size_t>(k)])];
        for (int j = 0; j < m.nop; ++j)
            m.s0[static_cast<size_t>(m.nc + j)] = e.opAmpVp_[ampIndex[static_cast<size_t>(m.amp[static_cast<size_t>(j)])]];
        // The held rest of the circuit and this sample's sources.
        for (int r = 0; r < m.nq + m.nc; ++r) {
            double v = r < m.nq ? qr[static_cast<size_t>(m.port[static_cast<size_t>(r)])] : qc[static_cast<size_t>(m.cap[static_cast<size_t>(r - m.nq)])];
            for (int h = m.heldStart[static_cast<size_t>(r)]; h < m.heldStart[static_cast<size_t>(r) + 1]; ++h) {
                const int i = m.heldIndex[static_cast<size_t>(h)];
                v += m.heldWeight[static_cast<size_t>(h)] * (i < nc ? aCur[static_cast<size_t>(i)] : iCur[static_cast<size_t>(i - nc)]);
            }
            if (r < m.nq)
                m.qh[static_cast<size_t>(r)] = v;
            else
                m.qch[static_cast<size_t>(r - m.nq)] = v;
        }
        // Breakpoints: every point of the boundary inputs' trajectories inside the sample.
        m.bps.clear();
        for (int b = 0; b < m.nB; ++b) {
            const auto& owner = modules[static_cast<size_t>(m.bOwner[static_cast<size_t>(b)])];
            for (int k = 0; k < owner.trajCount; ++k) {
                const long long t = owner.traj[static_cast<size_t>(k)].t;
                if (t > 0 && t < kFull)
                    m.bps.push_back(t);
            }
        }
        std::sort(m.bps.begin(), m.bps.end());
        m.rw0 = 0;
        m.rw1 = kFull;
        m.wins.assign(1, 0);
        // Where a boundary input bends inside the sample (a VCO's reset) one quadratic remainder misses the devices'
        // step, and its error, set by where the edge falls in the sample, aliases (an fs - k f0 comb under a resonant
        // filter): such a sample holds the remainder quadratic over windows of T / 8 from the first bend on, and
        // over the fewest aligned power-of-two windows before it.
        if (m.quadratic && !m.bps.empty()) {
            const long long finest = kFull >> (m.newton ? kWindowLevel - 1 : kWindowLevel);
            long long w = finest;
            const long long edge = m.bps.front() / w * w;
            const auto bends = [&](long long a, long long b) {
                const auto at = std::upper_bound(m.bps.begin(), m.bps.end(), a);
                return at != m.bps.end() && *at < b;
            };
            for (long long t = 0; t < edge;) {
                t += floorPow2(t == 0 ? edge : std::min(t & -t, edge - t));
                m.wins.push_back(t);
            }
            for (long long t = edge + w; t < kFull; t += w) {
                m.wins.push_back(t);
                // Newton's windows grow again up to the next bend.
                for (w = finest; m.newton && (t & w) == 0 && t + 2 * w <= kFull && !bends(t, t + 2 * w); w *= 2) {}
            }
        }
        m.wins.push_back(kFull);
        if (m.quadratic)
            for (size_t w = 0; w + 1 < m.wins.size(); ++w)
                m.bps.push_back((m.wins[w] + m.wins[w + 1]) / 2);
        std::sort(m.bps.begin(), m.bps.end());
        m.bps.erase(std::unique(m.bps.begin(), m.bps.end()), m.bps.end());
        m.ampMode0 = m.ampMode;
        m.seg0 = m.seg;
        if (latchAmp.size() > 1 && !m.switching && rests(m))
            return true;
        std::vector<double>& vLin = m.dn;
        for (int p = 0; p < m.K; ++p)
            vLin[static_cast<size_t>(p)] = e.vvSafe_[static_cast<size_t>(m.port[static_cast<size_t>(p)])];
        if (m.switching || m.smooth.empty()) {
            if (!m.tanValid)
                tangentAt(e, m, vLin.data());
            return march(e, m);
        }
        m.ampModeS = m.ampMode0;
        m.segS = m.seg0;
        m.trajStart = 0;
        m.stepsLeft = kSampleSteps;
        for (size_t w = 0; w + 1 < m.wins.size(); ++w) {
            const size_t nWin = m.wins.size() - 1;
            m.windowsAhead = static_cast<int>(nWin - 1 - w);
            m.rw0 = m.wins[w];
            m.rw1 = m.wins[w + 1];
            if (w > 0) {
                std::copy(m.s.begin(), m.s.end(), m.s0.begin());
                std::copy(m.vP.begin(), m.vP.begin() + m.K, vLin.begin());
                m.ampMode0 = m.ampMode;
                m.seg0 = m.seg;
                if (m.newton)
                    flush(m);
                m.trajStart = m.trajCount;
            }
            const bool ok = stepWindow(e, m, vLin);
            if (!ok || w + 1 == nWin) {
                m.ampMode0 = m.ampModeS;
                m.seg0 = m.segS;
                m.rw0 = 0;
                m.rw1 = kFull;
                return ok;
            }
        }
        return false;
    }

    // One remainder window of a smooth module: the remainder quadratic through it, settled by fixed-point passes.
    bool stepWindow(EngineStep& e, ExactModule& m, std::vector<double>& vLin) {
        // The devices at the start (the last sample's end sweep when it ended here), the tangent that matches them,
        // the remainder there, then its end and middle values predicted from the last sample's.
        if (!(m.nowValid && std::equal(vLin.begin(), vLin.begin() + m.K, m.vP.begin())))
            sweep(e, m, vLin.data());
        chooseTangent(m, vLin.data());
        remainderNow(m, vLin.data(), m.d0.data());
        // The last window's step, bent by half its curvature (fewest second passes on the Mono Voice), as device
        // currents and voltages, so it carries over a change of tangent.
        const double a = m.remSpan(), c = a * a;
        std::copy(m.d0.begin(), m.d0.end(), m.d1.begin());
        std::fill(m.kap.begin(), m.kap.end(), 0.0);
        for (size_t d = 0; m.dStepValid && d < m.smooth.size(); ++d) {
            const int l0 = m.smoothBase[d], np = m.smoothPorts[d];
            for (int r = l0; r < l0 + np; ++r) {
                double step = m.iStep[static_cast<size_t>(r)], bend = m.iKap[static_cast<size_t>(r)];
                for (int col = l0; col < l0 + np; ++col) {
                    const double g = m.tanG[static_cast<size_t>(r * m.K + col)];
                    step -= g * m.vStep[static_cast<size_t>(col)];
                    bend -= g * m.vKap[static_cast<size_t>(col)];
                }
                m.d1[static_cast<size_t>(r)] += a * step - c * bend;
                m.kap[static_cast<size_t>(r)] = c * bend;
            }
        }
        bool fast = fastSetup(e, m);
        if (m.newton) {
            std::copy(vLin.begin(), vLin.begin() + m.K, m.linE.begin());
            std::copy(vLin.begin(), vLin.begin() + m.K, m.linM.begin());
        }
        for (int lin = 0; lin < kMaxRelinearise; ++lin) {
            double lastWorst = 0.0;
            for (int pass = 0; pass < (m.newton ? kNewtonPasses : kMaxPasses); ++pass) {
                ++m.passes;
                if (fast && !fastPass(e, m))
                    fast = false;
                if (!fast && (!march(e, m) || !m.midValid))
                    return false;
                bool settled = true;
                double worst = 0.0;  // the largest miss in tolerances
                if (m.newton) {
                    settled = newtonPass(e, m, fast) || pass == kNewtonPasses - 1;
                } else {
                    sweep(e, m, m.vP.data());
                    remainderNow(m, m.vP.data(), m.e.data());
                    for (int p = 0; p < m.K; ++p) {
                        const double dnew = m.e[static_cast<size_t>(p)];
                        const double i = iTmp[static_cast<size_t>(m.port[static_cast<size_t>(p)])];
                        const double miss = std::abs(dnew - m.d1[static_cast<size_t>(p)]) / (kRemTol * std::abs(i) + 1e-11);
                        worst = std::max(worst, miss);
                        if (!(miss <= 1.0))
                            settled = false;
                    }
                    if (!fast)
                        fullState(m, *m.midAl, m.sMid.data(), (m.rw0 + m.rw1) / 2, m.xm.data(), m.vPm.data());
                    remainder(e, m, m.vPm.data(), m.em.data());
                    for (int p = 0; p < m.K; ++p) {
                        const size_t q = static_cast<size_t>(p);
                        const double dm = 0.5 * (m.d0[q] + m.d1[q]) + 0.25 * m.kap[q];
                        const double i = iTmp[static_cast<size_t>(m.port[q])];
                        const double miss = std::abs(m.em[q] - dm) / (kRemTol * std::abs(i) + 1e-11);
                        worst = std::max(worst, miss);
                        if (!(miss <= 1.0))
                            settled = false;
                        m.d1[q] = m.e[q];
                        m.kap[q] = 4.0 * (m.em[q] - 0.5 * (m.d0[q] + m.d1[q]));
                    }
                }
                // Preview keeps a pass for each window ahead; out of passes, one that still closes in on the devices stands.
                const bool out = e.capSolves_ && m.passes + m.windowsAhead >= EngineStep::kMostSteps / 2;
                if (out && !(pass == 0 ? std::isfinite(worst) : worst < lastWorst))
                    return false;
                if (settled || out) {
                    if (fast)
                        fastRecord(m);
                    for (int p = 0; p < m.K; ++p) {
                        const size_t q = static_cast<size_t>(p);
                        m.vStep[q] = (m.vP[q] - vLin[q]) / a;
                        m.vKap[q] = 4.0 * (m.vPm[q] - 0.5 * (vLin[q] + m.vP[q])) / c;
                    }
                    for (size_t d = 0; d < m.smooth.size(); ++d) {
                        const int l0 = m.smoothBase[d], np = m.smoothPorts[d];
                        for (int r = l0; r < l0 + np; ++r) {
                            double step = (m.d1[static_cast<size_t>(r)] - m.d0[static_cast<size_t>(r)]) / a, bend = m.kap[static_cast<size_t>(r)] / c;
                            for (int col = l0; col < l0 + np; ++col) {
                                const double g = m.tanG[static_cast<size_t>(r * m.K + col)];
                                step += g * m.vStep[static_cast<size_t>(col)];
                                bend += g * m.vKap[static_cast<size_t>(col)];
                            }
                            m.iStep[static_cast<size_t>(r)] = step;
                            m.iKap[static_cast<size_t>(r)] = bend;
                        }
                    }
                    m.dStepValid = !m.newton || m.wins.size() == 2;  // an edge's step predicts nothing after it
                    if (m.newton) {  // the next window starts from the currents this one ended on
                        remainderNow(m, m.vP.data(), m.e.data());
                        for (int p = 0; p < m.K; ++p)
                            m.iNow[static_cast<size_t>(p)] += m.d1[static_cast<size_t>(p)] - m.e[static_cast<size_t>(p)];
                        m.nowValid = true;
                    }
                    return true;
                }
                // Passes shrink the miss geometrically: relinearise as soon as the rate says the last pass would miss.
                const double rate = worst / lastWorst;
                if (pass > 0 && !m.newton && !(rate < 1.0 && pass + 1 + std::log(worst) / -std::log(rate) <= kMaxPasses))
                    break;
                lastWorst = worst;
            }
            // The remainder does not settle: relinearise at the middle of the last trajectory and go on from it.
            tangentAt(e, m, m.vPm.data());
            m.nowValid = false;
            remainder(e, m, vLin.data(), m.d0.data());
            remainder(e, m, m.vP.data(), m.d1.data());
            remainder(e, m, m.vPm.data(), m.em.data());
            for (int p = 0; p < m.K; ++p) {
                const size_t q = static_cast<size_t>(p);
                m.kap[q] = 4.0 * (m.em[q] - 0.5 * (m.d0[q] + m.d1[q]));
            }
            fast = fast && fastSetup(e, m);
        }
        return false;
    }

    // The devices at a knot, linearised where the junction limiters let them move from the last pass's point `lin`: the
    // miss of the remainder `d` there, returned in tolerances.
    double knotMiss(EngineStep& e, ExactModule& m, const double* v, std::vector<double>& lin, const double* d, double* miss) {
        for (int p = 0; p < m.K; ++p) {
            const size_t g = static_cast<size_t>(m.port[static_cast<size_t>(p)]);
            limited[g] = v[p];
            limitFrom[g] = lin[static_cast<size_t>(p)];
        }
        e.limitDiodePorts(limited.data(), limitFrom.data());
        e.limitBjtJunctions(limited.data(), limitFrom.data());
        for (int p = 0; p < m.K; ++p)
            lin[static_cast<size_t>(p)] = limited[static_cast<size_t>(m.port[static_cast<size_t>(p)])];
        sweep(e, m, lin.data());
        remainderNow(m, lin.data(), miss);
        double worst = 0.0;
        for (size_t dv = 0; dv < m.smooth.size(); ++dv) {
            const int l0 = m.smoothBase[dv], np = m.smoothPorts[dv];
            for (int r = l0; r < l0 + np; ++r) {
                double away = 0.0;
                for (int c = l0; c < l0 + np; ++c)
                    away += (m.jNow[static_cast<size_t>(r * m.K + c)] - m.tanG[static_cast<size_t>(r * m.K + c)]) * (v[c] - lin[static_cast<size_t>(c)]);
                miss[r] += away - d[r];
                if (m.col[static_cast<size_t>(r)] >= 0)  // a BJT's emitter only returns the other two
                    worst = std::max(worst, (std::abs(miss[r]) + std::abs(away)) / (kRemTol * std::abs(m.iNow[static_cast<size_t>(r)]) + 1e-11));
            }
        }
        return worst;
    }

    // What a window's middle and end answer to the remainder currents at both, through the states between: by column the
    // port voltages at both, the states at both and the unknowns at the end.
    const double* response(const EngineStep& e, ExactModule& m, ExactModule::Alg& al, const ExactModule::Dyn& dy, int L) {
        const int n = m.n, K = m.K, ns = static_cast<int>(m.smoothAct.size());
        auto& d = const_cast<ExactModule::Dyn&>(dy);
        double* R = d.response.data() + L * 2 * ns * m.nResponse;
        if (d.responseHave[static_cast<size_t>(L)])
            return R;
        inputRows(e, m, al);
        const double* Q = quadAt(e, m, dy, L);
        const size_t nn = static_cast<size_t>(n * n);
        std::fill(R, R + 2 * ns * m.nResponse, 0.0);
        for (int j = 0; j < ns; ++j) {
            const int u = m.smoothAct[static_cast<size_t>(j)];
            double* at1 = m.rhs.data();
            std::fill(at1, at1 + m.na, 0.0);
            at1[u] = 1.0;
            al.sp.solve(al.piv.data(), at1, m.na);
            for (int in = 0; in < 2; ++in)
                for (int at = 0; at < 2; ++at) {
                    const double* C = Q + static_cast<size_t>((at == 0 ? 3 : 0) + 1 + in) * nn;
                    double* v = R + (in * ns + j) * m.nResponse + at * K;
                    double* s = R + (in * ns + j) * m.nResponse + 2 * K + at * n;
                    for (int r = 0; r < n; ++r)
                        for (int c = 0; c < n; ++c)
                            if (c < m.nc || m.ampMode[static_cast<size_t>(c - m.nc)] == Follow)
                                s[r] += C[r * n + c] * al.bw[static_cast<size_t>(c * m.nAct + u)];
                    for (int x = 0; x < m.na; ++x) {
                        double xs = at == in ? at1[x] : 0.0;
                        for (int c = 0; c < n; ++c)
                            xs += al.ws[static_cast<size_t>(x * n + c)] * s[c];
                        if (at == 1)
                            R[(in * ns + j) * m.nResponse + 2 * K + 2 * n + x] = xs;
                        for (int k = m.pzStart[static_cast<size_t>(x)]; k < m.pzStart[static_cast<size_t>(x) + 1]; ++k)
                            v[m.pzRow[static_cast<size_t>(k)]] += m.pzVal[static_cast<size_t>(k)] * xs;
                    }
                }
        }
        d.responseHave[static_cast<size_t>(L)] = 1;
        return R;
    }

    bool factorKnots(ExactModule& m, const double* R) {
        const int K = m.K, ns = static_cast<int>(m.smoothAct.size()), size = 2 * ns;
        // The ports that answer to the others first: a row of a device that is off is its own answer.
        int busy = 0, idle = size;
        for (int at = 0; at < 2; ++at) {
            const auto& J = at == 0 ? m.jMid : m.jNow;
            for (int i = 0; i < ns; ++i) {
                const int r = m.act[static_cast<size_t>(m.smoothAct[static_cast<size_t>(i)])];
                double* row = m.newtonRows.data() + (at * ns + i) * size;
                std::fill(row, row + size, 0.0);
                double most = 0.0;
                for (int k = 0; k < K; ++k)
                    if (const double g = J[static_cast<size_t>(r * K + k)] - m.tanG[static_cast<size_t>(r * K + k)]; g != 0.0)
                        for (int c = 0; c < size; ++c)
                            row[c] -= g * R[c * m.nResponse + at * K + k];
                for (int c = 0; c < size; ++c)
                    most = std::max(most, std::abs(row[c]));
                if (most < kIdle)
                    std::fill(row, row + size, 0.0);
                row[at * ns + i] += 1.0;
                m.newtonAt[static_cast<size_t>(most < kIdle ? --idle : busy++)] = at * ns + i;
            }
        }
        for (int i = 0; i < size; ++i) {
            const int r = m.newtonAt[static_cast<size_t>(i)];
            for (int c = 0; c < size; ++c)
                m.newtonA[static_cast<size_t>(i * size + c)] = m.newtonRows[static_cast<size_t>(r * size + m.newtonAt[static_cast<size_t>(c)])];
        }
        return luFactor(m.newtonA.data(), m.newtonPiv.data(), size);
    }

    // Newton on the remainder at a window's middle and end, the module condensed to its device ports by `response`, which
    // then carries the pass's states and trajectory along. Out of steps the last iterate stands: the network solved with
    // each junction on its companion line. False where an op-amp left its linear range: the pass goes again from here.
    bool newtonPass(EngineStep& e, ExactModule& m, bool fast) {
        const auto& al = fast ? *m.fastAl : *m.midAl;
        if (!fast)
            fullState(m, al, m.sMid.data(), (m.rw0 + m.rw1) / 2, m.xm.data(), m.vPm.data());
        const int K = m.K, ns = static_cast<int>(m.smoothAct.size()), size = 2 * ns;
        for (size_t p = 0; p < static_cast<size_t>(K); ++p)
            m.dKnot[p] = 0.5 * (m.d0[p] + m.d1[p]) + 0.25 * m.kap[p];
        double* const v[2] = {m.vPm.data(), m.vP.data()};
        double* const d[2] = {m.dKnot.data(), m.d1.data()};
        const double* R = nullptr;
        std::fill(m.newtonD.begin(), m.newtonD.end(), 0.0);
        // The sample's steps are shared: each window still to come keeps two.
        for (int left = std::min(EngineStep::kMostSolves, m.stepsLeft - 2 * m.windowsAhead); left > 0; --left, --m.stepsLeft) {
            const double mid = knotMiss(e, m, v[0], m.linM, d[0], m.em.data());
            std::swap(m.jMid, m.jNow);
            const double worst = std::max(mid, knotMiss(e, m, v[1], m.linE, d[1], m.e.data()));
            if (worst <= 1.0)
                break;
            const int L = levelOf(m.rw1 - m.rw0);
            R = response(e, m, const_cast<ExactModule::Alg&>(al), *dyn(e, m, al), L);
            // Close to the solution the last factors do as long as the slopes they were made of still hold.
            if (!(worst < kSquares && m.factorGen == m.gen && m.factorLevel == L && mismatch(m, m.factorJ) < kChord)) {
                m.factorGen = -1;
                if (!factorKnots(m, R))
                    break;
                m.factorGen = m.gen;
                m.factorLevel = L;
                m.factorJ = m.jNow;
            }
            for (int i = 0; i < size; ++i) {
                const int r = m.newtonAt[static_cast<size_t>(i)];
                m.newtonB[static_cast<size_t>(i)] = (r < ns ? m.em : m.e)[static_cast<size_t>(m.act[static_cast<size_t>(m.smoothAct[static_cast<size_t>(r % ns)])])];
            }
            luSolve(m.newtonA.data(), m.newtonPiv.data(), m.newtonB.data(), size);
            for (int i = 0; i < size; ++i) {
                const int c = m.newtonAt[static_cast<size_t>(i)];
                const double by = m.newtonB[static_cast<size_t>(i)];
                m.newtonD[static_cast<size_t>(c)] += by;
                d[c / ns][m.act[static_cast<size_t>(m.smoothAct[static_cast<size_t>(c % ns)])]] += by;
                for (int at = 0; at < 2; ++at)
                    for (int k = 0; k < K; ++k)
                        v[at][k] += R[c * m.nResponse + at * K + k] * by;
            }
            if (worst < kSquares)
                break;
        }
        if (!R)
            return true;
        for (size_t p = 0; p < static_cast<size_t>(K); ++p)
            m.kap[p] = 4.0 * (m.dKnot[p] - 0.5 * (m.d0[p] + m.d1[p]));
        for (int c = 0; c < size; ++c) {
            const double by = m.newtonD[static_cast<size_t>(c)];
            const double* s = R + c * m.nResponse + 2 * K;
            for (int k = 0; k < m.n; ++k) {
                m.sMid[static_cast<size_t>(k)] += s[k] * by;
                m.s[static_cast<size_t>(k)] += s[m.n + k] * by;
            }
            for (int k = 0; k < m.na; ++k)
                m.x[static_cast<size_t>(k)] += s[2 * m.n + k] * by;
        }
        for (int j = 0; j < m.nop; ++j) {
            const OpAmpModel& oa = e.opAmps_[ampIndex[static_cast<size_t>(m.amp[static_cast<size_t>(j)])]];
            const int wp = m.watch[static_cast<size_t>(2 * j)], wn = m.watch[static_cast<size_t>(2 * j + 1)];
            for (int at = 0; at < 2; ++at) {
                const double vp = (at == 0 ? m.sMid : m.s)[static_cast<size_t>(m.nc + j)];
                const double to = OpAmpEngineLaw::alpha(oa, 1.0) * (oa.openLoopGain * (v[at][wp] - v[at][wn]) - vp);
                if (m.ampMode[static_cast<size_t>(j)] != Follow || !(std::abs(to) < OpAmpEngineLaw::maxDv(oa, 1.0)) || !(vp < oa.railHigh() && vp > oa.railLow()))
                    return false;
            }
        }
        // The exported points between the knots move with them.
        const size_t ne = m.exportPort.size();
        const auto carry = [&](long long t, double* out) {
            const double f = m.remF(t);
            for (size_t k = 0; k < ne; ++k)
                for (int c = 0; c < size; ++c) {
                    const double* by = R + c * m.nResponse + m.exportPort[k];
                    out[k] += (4.0 * f * (1.0 - f) * by[0] + f * (2.0 * f - 1.0) * by[K]) * m.newtonD[static_cast<size_t>(c)];
                }
        };
        for (int k = m.trajStart; !fast && k < m.trajCount; ++k)
            carry(m.traj[static_cast<size_t>(k)].t, m.traj[static_cast<size_t>(k)].v.data());
        for (int k = 0; !fast && k < m.pendN; ++k)
            carry(m.pendT[static_cast<size_t>(k)], m.pendV.data() + static_cast<size_t>(k) * ne);
        return true;
    }

    std::vector<double> limited, limitFrom;
    const double* zData = nullptr;
    std::vector<double> zAct;
};

// A vector copy drops reserved capacity; a copied engine keeps it so its caches fill without allocating while it plays.
static ExactSection* copySection(const ExactSection* from) {
    if (!from)
        return nullptr;
    auto* to = new ExactSection(*from);
    const auto keep = [](auto& a, const auto& b) { a.reserve(b.capacity()); };
    to->zAct.reserve(from->zAct.capacity());
    for (size_t i = 0; i < to->modules.size(); ++i) {
        auto& m = to->modules[i];
        const auto& f = from->modules[i];
        keep(m.heldStart, f.heldStart), keep(m.heldIndex, f.heldIndex), keep(m.heldWeight, f.heldWeight);
        keep(m.pzStart, f.pzStart), keep(m.pzRow, f.pzRow), keep(m.pzVal, f.pzVal), keep(m.wins, f.wins), keep(m.bps, f.bps);
        for (size_t k = 0; k < m.algs.size(); ++k) {
            auto& a = m.algs[k].sp;
            const auto& b = f.algs[k].sp;
            keep(a.lRow, b.lRow), keep(a.uRow, b.uRow), keep(a.lVal, b.lVal), keep(a.uVal, b.uVal);
            keep(a.lStart, b.lStart), keep(a.uStart, b.uStart), keep(a.diag, b.diag);
            keep(m.algs[k].gdStart, f.algs[k].gdStart), keep(m.algs[k].gdCol, f.algs[k].gdCol);
        }
        for (size_t k = 0; k < m.dyns.size(); ++k)
            keep(m.dyns[k].guards, f.dyns[k].guards);
    }
    return to;
}

EngineStep::ExactSectionPtr::ExactSectionPtr(const ExactSectionPtr& other) : section(copySection(other.section)) {}

EngineStep::ExactSectionPtr& EngineStep::ExactSectionPtr::operator=(const ExactSectionPtr& other) {
    if (this != &other) {
        delete section;
        section = copySection(other.section);
    }
    return *this;
}

EngineStep::ExactSectionPtr::~ExactSectionPtr() { delete section; }

void EngineStep::detectExactSection() {
    if (comp_.cap.empty() || K_ > 96 || !photoresistors_.empty() || lamp_.length)
        return;
    auto x = std::make_unique<ExactSection>();
    const int K = K_, N = N_;
    // Modules: nodes joined by every element and device, cut at op-amp outputs.
    std::vector<int> cutOwner(static_cast<size_t>(N), -1), parent(static_cast<size_t>(N));
    std::iota(parent.begin(), parent.end(), 0);
    const auto find = [&](int a) {
        while (parent[static_cast<size_t>(a)] != a)
            a = parent[static_cast<size_t>(a)] = parent[static_cast<size_t>(parent[static_cast<size_t>(a)])];
        return a;
    };
    const auto free = [&](int a) { return a >= 0 && a < N && cutOwner[static_cast<size_t>(a)] < 0; };
    const auto join = [&](int a, int b) {
        if (free(a) && free(b))
            parent[static_cast<size_t>(find(a))] = find(b);
    };
    for (size_t q = 0; q < comp_.of<OpAmpDevice>().size(); ++q) {
        const int o = comp_.of<OpAmpDevice>()[q].port[0].a;
        if (o < 0 || o >= N || cutOwner[static_cast<size_t>(o)] >= 0)
            return;
        cutOwner[static_cast<size_t>(o)] = static_cast<int>(q);
    }
    // Several oscillators each step alone, cut where a branch reads a node it cannot pull back: past an oscillator's own
    // output resistor, and at a node its capacitor holds still (a shared supply). The rest reaches them as held values.
    // This is waveform relaxation's partitioning by conductance ratio (White & Sangiovanni-Vincentelli, RELAX2).
    std::vector<char> still(static_cast<size_t>(N), 0);
    if (latches_.size() > 1) {
        std::vector<double> load(static_cast<size_t>(N), 0.0), held(static_cast<size_t>(N), 0.0);
        for (int j = 0; j < P_; ++j) {
            const int ends[2] = {net_.epA[static_cast<size_t>(j)], net_.epB[static_cast<size_t>(j)]};
            const bool fixedCap = net_.capOf[static_cast<size_t>(j)] >= 0 && !(free(ends[0]) && free(ends[1]));
            for (int a : ends)
                if (free(a))
                    (fixedCap ? held : load)[static_cast<size_t>(a)] += net_.eG[static_cast<size_t>(j)];
        }
        for (int a = 0; a < N; ++a)
            still[static_cast<size_t>(a)] = load[static_cast<size_t>(a)] < kStiff * held[static_cast<size_t>(a)];
        for (const auto& ends : net_.rp)
            for (int a : ends)
                if (free(a))
                    load[static_cast<size_t>(a)] = INFINITY;
        for (int j = 0; j < P_; ++j)
            for (const auto& latch : latches_) {
                const int o = comp_.of<OpAmpDevice>()[latch.amp].port[0].a, a = net_.epA[static_cast<size_t>(j)], b = net_.epB[static_cast<size_t>(j)];
                const int x = a == o ? b : b == o ? a : -1;
                const double g = net_.eG[static_cast<size_t>(j)];
                if (free(x) && load[static_cast<size_t>(x)] + held[static_cast<size_t>(x)] - g < kLight * g)
                    cutOwner[static_cast<size_t>(x)] = static_cast<int>(latch.amp);
            }
    }
    const auto reads = [&](int a, int b) { return free(a) && free(b) && still[static_cast<size_t>(a)] && !still[static_cast<size_t>(b)]; };
    for (int j = 0; j < P_; ++j)
        if (const int a = net_.epA[static_cast<size_t>(j)], b = net_.epB[static_cast<size_t>(j)]; !reads(a, b) && !reads(b, a))
            join(a, b);
    for (const auto& v : comp_.vcvs) {
        const int ends[4] = {v.outPort.a, v.outPort.b, v.inPort.a, v.inPort.b};
        for (int a : ends)
            for (int b : ends)
                join(a, b);
    }
    // Each root device: its terminals (op-amps: their inputs) join.
    std::vector<std::vector<int>> devNodes(rootDevices_.size());
    for (size_t d = 0; d < rootDevices_.size(); ++d) {
        const auto& dev = rootDevices_[d];
        auto& nodes = devNodes[d];
        for (int p = dev.portBase; p < dev.portBase + dev.numPorts; ++p)
            for (int nd : net_.rp[static_cast<size_t>(p)])
                if (nd >= 0 && nd < N && (dev.kind != DeviceKind::OpAmp || p != dev.portBase))
                    nodes.push_back(nd);
        for (int a : nodes)
            for (int b : nodes)
                join(a, b);
    }
    // Atoms: one per node class; a device or capacitor touching only cut or fixed nodes goes with an op-amp.
    std::vector<int> atomOf(static_cast<size_t>(N), -1);
    int atoms = 0;
    for (int a = 0; a < N; ++a)
        if (free(a)) {
            const int r = find(a);
            if (atomOf[static_cast<size_t>(r)] < 0)
                atomOf[static_cast<size_t>(r)] = atoms++;
            atomOf[static_cast<size_t>(a)] = atomOf[static_cast<size_t>(r)];
        }
    std::vector<int> ampAtom(comp_.of<OpAmpDevice>().size(), -1), devAtom(rootDevices_.size(), -1);
    for (size_t d = 0; d < rootDevices_.size(); ++d) {
        for (int nd : devNodes[d])
            if (free(nd)) {
                devAtom[d] = atomOf[static_cast<size_t>(nd)];
                break;
            }
        if (devAtom[d] < 0)
            devAtom[d] = atoms++;
        if (rootDevices_[d].kind == DeviceKind::OpAmp)
            ampAtom[rootDevices_[d].compIndex] = devAtom[d];
    }
    std::vector<std::pair<int, int>> edges;
    const auto touch = [&](int nd, int atom) {
        if (nd >= 0 && nd < N && cutOwner[static_cast<size_t>(nd)] >= 0)
            edges.emplace_back(ampAtom[static_cast<size_t>(cutOwner[static_cast<size_t>(nd)])], atom);
    };
    const auto atomNear = [&](std::initializer_list<int> nodes) {
        for (int nd : nodes)
            if (free(nd))
                return atomOf[static_cast<size_t>(nd)];
        for (int nd : nodes)
            if (nd >= 0 && nd < N && cutOwner[static_cast<size_t>(nd)] >= 0)
                return ampAtom[static_cast<size_t>(cutOwner[static_cast<size_t>(nd)])];
        return -1;
    };
    for (int j = 0; j < P_; ++j) {
        const int a = net_.epA[static_cast<size_t>(j)], b = net_.epB[static_cast<size_t>(j)];
        const int atom = atomNear({a, b});
        if (atom < 0)
            continue;
        touch(a, atom);
        touch(b, atom);
        if (reads(a, b) || reads(b, a))
            edges.emplace_back(atomOf[static_cast<size_t>(reads(a, b) ? a : b)], atomOf[static_cast<size_t>(reads(a, b) ? b : a)]);
        if (!free(a) && !free(b) && a >= 0 && b >= 0 && a < N && b < N) {
            touch(a, ampAtom[static_cast<size_t>(cutOwner[static_cast<size_t>(b)])]);
        }
    }
    for (const auto& v : comp_.vcvs) {
        const int atom = atomNear({v.outPort.a, v.outPort.b, v.inPort.a, v.inPort.b});
        for (int nd : {v.outPort.a, v.outPort.b, v.inPort.a, v.inPort.b})
            touch(nd, atom);
    }
    for (size_t d = 0; d < rootDevices_.size(); ++d)
        for (int p = rootDevices_[d].portBase; p < rootDevices_[d].portBase + rootDevices_[d].numPorts; ++p)
            for (int nd : net_.rp[static_cast<size_t>(p)])
                if (!(rootDevices_[d].kind == DeviceKind::OpAmp && p == rootDevices_[d].portBase))
                    touch(nd, devAtom[d]);
    // Strongly connected atoms form one module; modules in signal order.
    const int A = atoms;
    std::vector<char> reach(static_cast<size_t>(A * A), 0);
    for (int a = 0; a < A; ++a)
        reach[static_cast<size_t>(a * A + a)] = 1;
    for (const auto& [a, b] : edges)
        if (a >= 0 && b >= 0)
            reach[static_cast<size_t>(a * A + b)] = 1;
    for (int k = 0; k < A; ++k)
        for (int i = 0; i < A; ++i)
            if (reach[static_cast<size_t>(i * A + k)])
                for (int j = 0; j < A; ++j)
                    if (reach[static_cast<size_t>(k * A + j)])
                        reach[static_cast<size_t>(i * A + j)] = 1;
    std::vector<int> moduleOfAtom(static_cast<size_t>(A), -1);
    std::vector<int> rep;
    for (int a = 0; a < A; ++a) {
        if (moduleOfAtom[static_cast<size_t>(a)] >= 0)
            continue;
        const int id = static_cast<int>(rep.size());
        rep.push_back(a);
        for (int b = a; b < A; ++b)
            if (reach[static_cast<size_t>(a * A + b)] && reach[static_cast<size_t>(b * A + a)])
                moduleOfAtom[static_cast<size_t>(b)] = id;
    }
    // Order: a module comes after every module that reaches it.
    const int M0 = static_cast<int>(rep.size());
    std::vector<int> order(static_cast<size_t>(M0));
    std::iota(order.begin(), order.end(), 0);
    std::vector<int> upstream(static_cast<size_t>(M0), 0);
    for (int i = 0; i < M0; ++i)
        for (int j = 0; j < M0; ++j)
            if (i != j && reach[static_cast<size_t>(rep[static_cast<size_t>(j)] * A + rep[static_cast<size_t>(i)])])
                ++upstream[static_cast<size_t>(i)];
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return upstream[static_cast<size_t>(a)] < upstream[static_cast<size_t>(b)]; });
    std::vector<int> rank(static_cast<size_t>(M0));
    for (int i = 0; i < M0; ++i)
        rank[static_cast<size_t>(order[static_cast<size_t>(i)])] = i;

    std::vector<ExactModule> mods(static_cast<size_t>(M0));
    std::vector<int> devModule(rootDevices_.size());
    for (size_t d = 0; d < rootDevices_.size(); ++d)
        devModule[d] = rank[static_cast<size_t>(moduleOfAtom[static_cast<size_t>(devAtom[d])])];
    for (size_t l = 0; l < latches_.size(); ++l)
        for (size_t d = 0; d < rootDevices_.size(); ++d)
            if (rootDevices_[d].kind == DeviceKind::OpAmp && rootDevices_[d].compIndex == latches_[l].amp)
                mods[static_cast<size_t>(devModule[d])].switching = true;
    x->K = K;
    x->nc = static_cast<int>(comp_.cap.size());
    x->nopAll = static_cast<int>(opAmps_.size());
    std::vector<int> portModule(static_cast<size_t>(K), -1);
    for (size_t d = 0; d < rootDevices_.size(); ++d) {
        const auto& dev = rootDevices_[d];
        auto& m = mods[static_cast<size_t>(devModule[d])];
        for (int p = dev.portBase; p < dev.portBase + dev.numPorts; ++p) {
            portModule[static_cast<size_t>(p)] = devModule[d];
            m.port.push_back(p);
        }
        switch (dev.kind) {
        case DeviceKind::OpAmp: {
            const OpAmpModel& oa = opAmps_[dev.compIndex];
            if (oa.softRails || oa.hasClassABOutput() || !(oa.slewRate > 0.0))
                return;
            break;
        }
        case DeviceKind::Diode: {
            const DiodeModel& dm = comp_.of<DiodeDevice>()[dev.compIndex].model;
            if (!m.switching) {
                m.smooth.push_back(d);
                break;
            }
            // The piecewise-linear law below has no breakdown branch; a smooth diode keeps its whole law.
            if (dm.stack || dm.perveance > 0.0 || dm.bv > 0.0)
                return;
            // Off: the reverse line; on: tangents at a few currents. Their maximum is convex like the law itself.
            ExactModule::Diode pwl{dev.portBase, 1, {}, {}, {}};
            double i1 = 0.0, i2 = 0.0, di = 0.0;
            dm.eval(-1.0, i1, di);
            dm.eval(-2.0, i2, di);
            pwl.g[0] = i1 - i2;
            pwl.i0[0] = i1 + pwl.g[0];
            for (int tangent = 0; tangent < kDiodeTangents; ++tangent) {
                const double amps = std::ldexp(kDiodeFirstAmps, tangent);
                double v = 0.6, i = 0.0;
                for (int it = 0; it < 100; ++it) {
                    dm.eval(v, i, di);
                    if (!(di > 0.0))
                        return;
                    const double dv = std::clamp((amps - i) / di, -0.1, 0.1);
                    v += dv;
                    if (std::abs(dv) < 1e-13)
                        break;
                }
                dm.eval(v, i, di);
                const int k = pwl.segs;
                pwl.g[k] = di;
                pwl.i0[k] = i - di * v;
                pwl.bp[k - 1] = (pwl.i0[k - 1] - pwl.i0[k]) / (pwl.g[k] - pwl.g[k - 1]);
                if (!(pwl.g[k] > pwl.g[k - 1]) || (k > 1 && !(pwl.bp[k - 1] > pwl.bp[k - 2])))
                    return;
                ++pwl.segs;
            }
            m.diodes.push_back(pwl);
            break;
        }
        case DeviceKind::Bjt:
            if (!comp_.of<BjtDevice>()[dev.compIndex].model.valid())
                return;
            m.smooth.push_back(d);
            break;
        case DeviceKind::ControlledRes:
            m.smooth.push_back(d);
            break;
        default:
            return;
        }
    }
    // Section op-amps, in root order, and each module's own.
    for (size_t d = 0; d < rootDevices_.size(); ++d) {
        const auto& dev = rootDevices_[d];
        if (dev.kind != DeviceKind::OpAmp)
            continue;
        const int j = static_cast<int>(x->ampIndex.size());
        x->ampIndex.push_back(dev.compIndex);
        x->ampPortG.push_back(dev.portBase);
        x->ampModule.push_back(devModule[d]);
        auto& m = mods[static_cast<size_t>(devModule[d])];
        m.amp.push_back(j);
    }
    if (x->ampIndex.size() != opAmps_.size())
        return;
    for (size_t l = 0; l < latches_.size(); ++l) {
        const int j = static_cast<int>(std::find(x->ampIndex.begin(), x->ampIndex.end(), latches_[l].amp) - x->ampIndex.begin());
        x->latchAmp.push_back(j);
        const auto& m = mods[static_cast<size_t>(x->ampModule[static_cast<size_t>(j)])];
        x->latchAmpLocal.push_back(static_cast<int>(std::find(m.amp.begin(), m.amp.end(), j) - m.amp.begin()));
    }
    // Several flipping modules only when each is linear: a smooth device in one is held at a tangent through its flips.
    if (std::ranges::count_if(mods, &ExactModule::switching) > 1 &&
        std::ranges::any_of(mods, [](const auto& m) { return m.switching && !m.smooth.empty(); }))
        return;
    const size_t nc = static_cast<size_t>(x->nc);
    std::vector<int> capModule(nc, -1);
    for (size_t k = 0; k < nc; ++k) {
        const int j = capPorts_[k];
        const int atom = atomNear({net_.epA[static_cast<size_t>(j)], net_.epB[static_cast<size_t>(j)]});
        if (atom < 0)
            return;
        capModule[k] = rank[static_cast<size_t>(moduleOfAtom[static_cast<size_t>(atom)])];
        mods[static_cast<size_t>(capModule[k])].cap.push_back(static_cast<int>(k));
    }
    // Boundaries: another module's op-amp output a module touches.
    std::vector<std::vector<int>> exports(static_cast<size_t>(M0));
    for (const auto& [a, b] : edges) {
        if (a < 0 || b < 0)
            continue;
        const int from = rank[static_cast<size_t>(moduleOfAtom[static_cast<size_t>(a)])];
        const int to = rank[static_cast<size_t>(moduleOfAtom[static_cast<size_t>(b)])];
        if (from == to)
            continue;
        if (from > to)
            return;  // not in signal order: cannot happen for strongly connected modules
        // Which op-amp: every op-amp whose atom is `a`.
        for (size_t j = 0; j < x->ampIndex.size(); ++j) {
            if (ampAtom[x->ampIndex[j]] != a)
                continue;
            auto& m = mods[static_cast<size_t>(to)];
            const int gp = x->ampPortG[j];
            if (std::find(m.port.begin() + 0, m.port.end(), gp) != m.port.end())
                continue;
            m.bOwner.push_back(from);
            auto& ex = exports[static_cast<size_t>(from)];
            auto slot = std::find(ex.begin(), ex.end(), gp);
            if (slot == ex.end()) {
                ex.push_back(gp);
                slot = ex.end() - 1;
            }
            m.bSlot.push_back(static_cast<int>(slot - ex.begin()));
            m.port.push_back(gp);  // appended after P below
        }
    }
    // Lay each module out: P ports, then B ports.
    for (int mi = 0; mi < M0; ++mi) {
        auto& m = mods[static_cast<size_t>(mi)];
        m.nB = static_cast<int>(m.bOwner.size());
        m.nq = static_cast<int>(m.port.size());
        m.K = m.nq - m.nB;
        m.nc = static_cast<int>(m.cap.size());
        m.nop = static_cast<int>(m.amp.size());
        m.n = m.nc + m.nop;
        m.col.assign(static_cast<size_t>(m.nq), -1);
        for (int q = 0; q < m.nq; ++q)
            if (rootLayout_.redRow[static_cast<size_t>(m.port[static_cast<size_t>(q)])] >= 0) {
                m.col[static_cast<size_t>(q)] = static_cast<int>(m.act.size());
                m.act.push_back(q);
                m.nActP += q < m.K ? 1 : 0;
            } else if (q >= m.K || q < 2) {
                return;
            }
        m.nAct = static_cast<int>(m.act.size());
        m.na = m.nc + m.nAct;
        m.localOf.assign(static_cast<size_t>(K), -1);
        m.inQ.assign(static_cast<size_t>(K), 0);
        m.inC.assign(nc, 0);
        for (int q = 0; q < m.nq; ++q) {
            m.inQ[static_cast<size_t>(m.port[static_cast<size_t>(q)])] = 1;
            if (q < m.K)
                m.localOf[static_cast<size_t>(m.port[static_cast<size_t>(q)])] = q;
        }
        for (int k : m.cap)
            m.inC[static_cast<size_t>(k)] = 1;
        for (int j : m.amp) {
            const int lp = m.localOf[static_cast<size_t>(x->ampPortG[static_cast<size_t>(j)])];
            m.watch.push_back(lp + 1);
            m.watch.push_back(lp + 2);
        }
        m.ampWatch.resize(static_cast<size_t>(2 * m.nop));
        std::iota(m.ampWatch.begin(), m.ampWatch.end(), 0);
        for (auto& dd : m.diodes) {
            dd.port = m.localOf[static_cast<size_t>(dd.port)];
            m.watch.push_back(dd.port);
        }
        for (int gp : exports[static_cast<size_t>(mi)]) {
            m.exportPort.push_back(m.localOf[static_cast<size_t>(gp)]);
            m.exportWatch.push_back(static_cast<int>(m.watch.size()));
            m.watch.push_back(m.exportPort.back());
        }
        m.nw = static_cast<int>(m.watch.size());
        for (int k = 0; k < x->nc; ++k)
            if (!m.inC[static_cast<size_t>(k)])
                m.outCaps.push_back(k);
        for (int c = 0; c < K; ++c)
            if (!m.inQ[static_cast<size_t>(c)] && rootLayout_.redRow[static_cast<size_t>(c)] >= 0)
                m.outPorts.push_back(c);
        m.heldStart.reserve(static_cast<size_t>(m.nq + m.nc + 1));
        m.heldIndex.reserve(static_cast<size_t>(m.nq + m.nc) * (m.outCaps.size() + m.outPorts.size()));
        m.heldWeight.reserve(m.heldIndex.capacity());
        m.prQ.assign(static_cast<size_t>(m.nq * m.nc), 0.0);
        m.zQ.assign(static_cast<size_t>(m.nq * m.nAct), 0.0);
        m.pcC.assign(static_cast<size_t>(m.nc * m.nc), 0.0);
        m.xcC.assign(static_cast<size_t>(m.nc * m.nAct), 0.0);
        m.pzT.assign(static_cast<size_t>(m.na * m.nq), 0.0);
        m.pzStart.reserve(static_cast<size_t>(m.na + 1));
        m.pzRow.reserve(static_cast<size_t>(m.na * m.K));
        m.pzVal.reserve(static_cast<size_t>(m.na * m.K));
        m.quadratic = !m.switching && !m.smooth.empty();
        for (size_t d : m.smooth) {
            m.smoothBase.push_back(m.localOf[static_cast<size_t>(rootDevices_[d].portBase)]);
            m.smoothPorts.push_back(rootDevices_[d].numPorts);
        }
        const size_t n = static_cast<size_t>(m.n), na = static_cast<size_t>(m.na), km = static_cast<size_t>(m.K),
                     nw = static_cast<size_t>(m.nw), maxGuards = 4 * static_cast<size_t>(m.nop) + 2 * m.diodes.size();
        if (m.quadratic) {
            m.tans.resize(kTanSlots);
            for (auto& t : m.tans) {
                t.G.assign(km * km, 0.0);
                t.I.assign(km, 0.0);
            }
        }
        for (auto* v : {&m.iStep, &m.iKap, &m.vStep, &m.vKap, &m.kap, &m.em, &m.vPm, &m.dKnot, &m.iNow, &m.tanI, &m.d0, &m.d1, &m.dn, &m.vP})
            v->assign(km, 0.0);
        for (auto* v : {&m.bK, &m.bFix, &m.s0, &m.s, &m.s1, &m.s2, &m.bA, &m.bE, &m.pb0, &m.pbs, &m.sMid})
            v->assign(n, 0.0);
        for (auto* v : {&m.xm, &m.x, &m.wA, &m.wE, &m.rhs})
            v->assign(na, 0.0);
        for (auto* v : {&m.vwK, &m.vwA, &m.vwE})
            v->assign(nw, 0.0);
        for (auto* v : {&m.gdA, &m.gdE, &m.gStart, &m.gK})
            v->assign(maxGuards, 0.0);
        for (auto* v : {&m.wK, &m.qch})
            v->assign(static_cast<size_t>(m.nc), 0.0);
        m.heard.assign(static_cast<size_t>(m.nq + m.nc + 2 * m.nB), 0.0);
        m.heardNow = m.heard;
        m.sHeard.assign(n, 0.0);
        m.jNow.assign(km * km, 0.0);
        m.tanG.assign(km * km, 0.0);
        m.bnd.assign(static_cast<size_t>(3 * m.nB), 0.0);
        m.bndKnot.assign(static_cast<size_t>(m.nB), 0.0);
        m.knotRhsBuf.assign(static_cast<size_t>(3 * m.nAct), 0.0);
        m.knotB.assign(3 * n, 0.0);
        m.lo.assign(std::max(n, nw), 0.0);
        m.e.assign(std::max(na, km), 0.0);
        m.qh.assign(static_cast<size_t>(m.nq), 0.0);
        m.traj.resize(2 * kMaxEvents + 4 + 3 * (16 << kRefineDepth));
        m.refineStates.assign((kRefineDepth + 1) * n, 0.0);
        m.fv.assign(7 * m.exportPort.size(), 0.0);
        m.slope.assign(m.exportPort.size(), 0.0);
        m.pendT.assign(64, 0);
        m.pendV.assign(64 * m.exportPort.size(), 0.0);
        for (auto& pt : m.traj)
            pt.v.assign(m.exportPort.size(), 0.0);
        m.wins.reserve((1 << kWindowLevel) + 2);
        m.bps.reserve(static_cast<size_t>(m.nB) * m.traj.size() + m.wins.capacity());
        m.algs.resize(kAlgSlots);
        for (auto& al : m.algs) {
            al.lu.assign(na * na, 0.0);
            for (auto* v : {&al.sp.lRow, &al.sp.uRow})
                v->reserve(na * na);
            for (auto* v : {&al.sp.lVal, &al.sp.uVal})
                v->reserve(na * na);
            al.sp.lStart.reserve(na + 1);
            al.sp.uStart.reserve(na + 1);
            al.sp.diag.reserve(na);
            al.luT.assign(na * na, 0.0);
            al.piv.assign(na, 0);
            al.ws.assign(na * n, 0.0);
            al.vs.assign(static_cast<size_t>(m.nw) * n, 0.0);
            al.gd.assign(km * km, 0.0);
            al.jd.assign(km, 0.0);
            al.efix.assign(na, 0.0);
            al.gdStart.reserve(km + 1);
            al.gdCol.reserve(km * km);
            al.rows.assign((static_cast<size_t>(m.nc + m.nw)) * na, 0.0);
            al.rowsFix.assign(static_cast<size_t>(m.nc + m.nw), 0.0);
            al.bw.assign(n * static_cast<size_t>(m.nAct), 0.0);
        }
        m.newton = latches_.size() > 1 && m.quadratic;
        if (m.newton) {
            for (size_t d = 0; d < m.smooth.size(); ++d)
                for (int q = m.smoothBase[d]; q < m.smoothBase[d] + m.smoothPorts[d]; ++q)
                    if (m.col[static_cast<size_t>(q)] >= 0)
                        m.smoothAct.push_back(m.col[static_cast<size_t>(q)]);
            m.nResponse = 2 * m.K + 2 * m.n + m.na;
            const size_t size = 2 * m.smoothAct.size();
            m.newtonA.assign(size * size, 0.0);
            m.newtonRows = m.newtonA;
            m.newtonB.assign(size, 0.0);
            m.newtonD.assign(size, 0.0);
            m.newtonPiv.assign(size, 0);
            m.newtonAt.assign(size, 0);
            for (auto* v : {&m.linE, &m.linM})
                v->assign(km, 0.0);
            m.jMid.assign(km * km, 0.0);
            m.factorJ = m.jMid;
        }
        m.dyns.resize(kDynSlots);
        for (auto& dy : m.dyns) {
            dy.a.assign(n * n, 0.0);
            dy.phi.assign((kLevels + 1) * n * n, 0.0);
            dy.g1.assign((kLevels + 1) * n * n, 0.0);
            dy.g2.assign((kLevels + 1) * n * n, 0.0);
            dy.g3.assign((kLevels + 1) * n * n, 0.0);
            dy.quad.assign(6 * (kWindowLevel + 1) * n * n, 0.0);
            dy.quadHave.assign(kWindowLevel + 1, 0);
            dy.g.assign(maxGuards * n, 0.0);
            if (m.newton)
                dy.response.assign((kWindowLevel + 1) * 2 * m.smoothAct.size() * static_cast<size_t>(m.nResponse), 0.0);
            dy.responseHave.assign(kWindowLevel + 1, 0);
            dy.guards.reserve(maxGuards);
            dy.have.assign(kLevels + 1, 0);
        }
        m.ampMode.assign(static_cast<size_t>(m.nop), Follow);
        m.seg.assign(m.diodes.size(), 0);
        m.ampMode0 = m.ampModeS = m.ampMode;
        m.seg0 = m.segS = m.seg;
    }
    // Every port and capacitor in exactly one module; drop modules with neither.
    for (int p = 0; p < K; ++p)
        if (portModule[static_cast<size_t>(p)] < 0)
            return;
    size_t biggest = 0;
    for (const auto& m : mods)
        biggest = std::max(biggest, static_cast<size_t>(std::max(m.n, std::max(m.nw, m.na))));
    auto& e = *x;
    e.modules = std::move(mods);
    const size_t k = static_cast<size_t>(K), nopAll = static_cast<size_t>(e.nopAll);
    e.zAct.reserve(k * k);
    for (auto* v : {&e.ampI, &e.qr, &e.vb, &e.vTmp, &e.iTmp, &e.iCur, &e.vCur, &e.limited, &e.limitFrom})
        v->assign(k, 0.0);
    for (auto* v : {&e.qc, &e.cv, &e.capSaved, &e.aCur})
        v->assign(nc, 0.0);
    e.ampG.assign(k * k, 0.0);
    e.jTmp.assign(k * k, 0.0);
    e.ampHv.assign(k * nopAll, 0.0);
    e.pr.assign(k * nc, 0.0);
    e.pc.assign(nc * nc, 0.0);
    e.xc.assign(nc * k, 0.0);
    for (auto* v : {&e.aug, &e.term, &e.sq, &e.t2, &e.t3, &e.t4, &e.t5})
        v->assign(biggest * biggest, 0.0);
    e.isBoundary.assign(k, 0);
    for (const auto& ex : exports)
        for (int gp : ex)
            if (!e.isBoundary[static_cast<size_t>(gp)]) {
                e.isBoundary[static_cast<size_t>(gp)] = 1;
                e.boundary.push_back(gp);
            }
    e.nbAll = static_cast<int>(e.boundary.size());
    e.zbb.assign(static_cast<size_t>(e.nbAll * e.nbAll), 0.0);
    e.zbbPiv.assign(static_cast<size_t>(e.nbAll), 0);
    e.bRhs.assign(static_cast<size_t>(e.nbAll), 0.0);
    exact_.section = x.release();
}

void EngineStep::resetExactSection() noexcept {
    if (exact_)
        for (auto& m : exact_->modules)
            m.tanValid = false;
}

bool EngineStep::stepExactSection() {
    auto& x = *exact_.section;
    const int K = x.K, nc = x.nc;
    ++x.sample;
    // A knob turned while playing corrects the transfer in place: the modules read it again.
    if (x.revision != linearRebuilds() || x.liveRevision != liveControlRevision())
        x.probe(*this);
    const bool adjusted = hasAdjustedLiveTransfer();
    if (!x.ampReady)
        x.prepareAmps(*this);
    // Held values: the last accepted capacitor waves and root currents.
    std::copy(capState_.begin(), capState_.end(), x.capSaved.begin());
    std::copy(iiSafe_.begin(), iiSafe_.end(), x.iCur.begin());
    std::copy(capPrior_.begin(), capPrior_.end(), x.aCur.begin());
    std::copy(vvSafe_.begin(), vvSafe_.end(), x.vCur.begin());
    // This sample's sources: the offsets of the root and capacitor voltages at zero waves and currents.
    std::fill(ii_.begin(), ii_.end(), 0.0);
    ExactSection::network(*this, adjusted);
    for (int r = 0; r < K; ++r) {
        double v = vOc_[static_cast<size_t>(r)];
        for (int k = 0; k < nc; ++k)
            v -= x.pr[static_cast<size_t>(r * nc + k)] * capState_[static_cast<size_t>(k)];
        x.qr[static_cast<size_t>(r)] = v;
    }
    for (int k = 0; k < nc; ++k) {
        double v = x.capVolts(*this, k);
        for (int c = 0; c < nc; ++c)
            v -= x.pc[static_cast<size_t>(k * nc + c)] * capState_[static_cast<size_t>(c)];
        x.qc[static_cast<size_t>(k)] = v;
    }
    for (auto& m : x.modules) {
        if (m.na == 0)
            continue;
        m.passes = 0;
        const bool stepped = x.stepModule(*this, m);
        cap_.passes = std::max(cap_.passes, m.passes);
        if (!stepped) {
            // The step it carried led the remainder passes off and would again on every later sample.
            m.dStepValid = false;
            for (auto& md : x.modules) {
                md.ampMode = md.ampMode0;
                md.seg = md.seg0;
            }
            std::copy(iiSafe_.begin(), iiSafe_.end(), ii_.begin());
            return false;
        }
        for (int k = 0; k < m.nc; ++k)
            x.aCur[static_cast<size_t>(m.cap[static_cast<size_t>(k)])] = m.x[static_cast<size_t>(k)];
        for (int p = 0; p < m.K; ++p) {
            const size_t g = static_cast<size_t>(m.port[static_cast<size_t>(p)]);
            const int c = m.col[static_cast<size_t>(p)];
            // A BJT's emitter port carries the return of its collector and base, the two ports before it.
            x.iCur[g] = c >= 0 ? m.x[static_cast<size_t>(m.nc + c)]
                               : -(m.x[static_cast<size_t>(m.nc + m.col[static_cast<size_t>(p - 2)])] +
                                   m.x[static_cast<size_t>(m.nc + m.col[static_cast<size_t>(p - 1)])]);
            x.vCur[g] = m.vP[static_cast<size_t>(p)];
        }
        for (int j = 0; j < m.nop; ++j)
            spanVp_[x.ampIndex[static_cast<size_t>(m.amp[static_cast<size_t>(j)])]] = m.s[static_cast<size_t>(m.nc + j)];
    }
    // A boundary's current as the whole circuit now draws it at the voltage its owner reached.
    if (x.nbAll > 0) {
        for (int b = 0; b < x.nbAll; ++b) {
            const int g = x.boundary[static_cast<size_t>(b)];
            double v = x.qr[static_cast<size_t>(g)] - x.vCur[static_cast<size_t>(g)];
            for (int k = 0; k < nc; ++k)
                v += x.pr[static_cast<size_t>(g * nc + k)] * x.aCur[static_cast<size_t>(k)];
            for (int c = 0; c < K; ++c)
                if (!x.isBoundary[static_cast<size_t>(c)])
                    v -= x.zData[static_cast<size_t>(g * K + c)] * x.iCur[static_cast<size_t>(c)];
            x.bRhs[static_cast<size_t>(b)] = v;
        }
        luSolve(x.zbb.data(), x.zbbPiv.data(), x.bRhs.data(), x.nbAll);
        for (int b = 0; b < x.nbAll; ++b)
            x.iCur[static_cast<size_t>(x.boundary[static_cast<size_t>(b)])] = x.bRhs[static_cast<size_t>(b)];
    }
    // Commit: the waves and currents of the end state, and the nodes the engine reads from them.
    std::copy(capState_.begin(), capState_.end(), capFrom_.begin());
    std::copy(x.aCur.begin(), x.aCur.end(), capState_.begin());
    std::copy(x.iCur.begin(), x.iCur.end(), ii_.begin());
    std::copy(x.vCur.begin(), x.vCur.end(), vv_.begin());
    ExactSection::network(*this, adjusted);
    for (size_t l = 0; l < latches_.size(); ++l) {
        auto& latch = latches_[l];
        const int j = x.latchAmp[l];
        const auto& m = x.modules[static_cast<size_t>(x.ampModule[static_cast<size_t>(j)])];
        const int lj = x.latchAmpLocal[l];
        const int mode = m.ampMode[static_cast<size_t>(lj)];
        const OpAmpModel& oa = opAmps_[latch.amp];
        latch.moving = mode != RailHigh && mode != RailLow;
        latch.dir = mode == RailHigh ? 1 : mode == RailLow ? -1 : m.s[static_cast<size_t>(m.nc + lj)] >= 0.5 * (oa.railHigh() + oa.railLow()) ? 1 : -1;
    }
    for (auto& m : x.modules)
        if (m.switching && !x.tangentsHold(*this, m))
            m.tanValid = false;
    split_ = true;
    lastConverged_ = true;
    lastResidual_ = 0.0;
    keptBest_ = false;
    vvPrev_ = vv_;
    vvPrev2_ = vv_;
    return true;
}

}  // namespace wdf
