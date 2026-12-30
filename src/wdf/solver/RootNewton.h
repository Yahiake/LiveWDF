#pragma once

#include <vector>
#include <cmath>
#include <algorithm>
#include <chrono>
#include <limits>
#include <cstddef>
#include <cstring>
#include <utility>

#include "wdf/solver/HeldFactors.h"
#include "wdf/DenseTopology.h"
#include "wdf/RuntimeKernels.h"
#include "wdf/solver/RootResidual.h"
#include "wdf/solver/PentodePairSolve.h"
#include "wdf/solver/RootJacobian.h"
#include "wdf/solver/RootClosedForms.h"
#include "wdf/solver/OpAmpPieces.h"
#include "wdf/solver/PiecePicks.h"
#include "wdf/solver/RescueNet.h"

#if defined(_MSC_VER)
#define LIVEWDF_RESTRICT __restrict
#elif defined(__GNUC__) || defined(__clang__)
#define LIVEWDF_RESTRICT __restrict__
#else
#define LIVEWDF_RESTRICT
#endif

namespace wdf::solver {


struct NewtonContext {
    // Buffers and topology references
    std::vector<double>& vv;
    std::vector<double>& ii;
    std::vector<double>& J;
    std::vector<double>& F;
    const std::vector<double>& vOc;
    const std::vector<double>& Z;
    const std::vector<double>& Zred;
    const std::vector<double>& vvPrev;
    const std::vector<double>& vvPrev2;
    const std::vector<double>& predUp;
    const std::vector<double>& predDown;
    const std::vector<double>& stepUp;
    const std::vector<double>& stepDown;
    const std::vector<int>& redCol;
    std::vector<double>& Mr;
    std::vector<double>& rN;
    std::vector<double>& dv;
    std::vector<double>& vt;
    std::vector<double>& ft;
    std::vector<double>& Jt;
    std::vector<double>& iv;
    std::vector<double>& bestV;
    std::vector<double>& bestI;
    const std::vector<GridJunctionLimiter>& gridJunctionLimiters;
    const std::vector<JunctionLimiter>& junctionLimiters;
    const RootLayout& rootLayout;
    const std::vector<BjtModel>& bjts;
    const std::vector<RootDevice>& rootDevices;
    const Compiled& comp;
    const std::vector<double>& ctrlResValues;
    const std::vector<Pentode>& pentodes;
    const std::vector<OpAmpModel>& opAmps;
    const std::vector<double>& opAmpVp;
    const std::vector<double>& opAmpAlpha;
    const std::vector<double>& opAmpMaxDv;
    const std::vector<unsigned char>& triodeDomainPin;
    bool staticMode = false;
    int K = 0;
    int nRed = 0;
    bool keepBestOn = true;
    PhaseProfile* prof = nullptr;
    bool profileOn = false;

    // Diagnostics and counters
    int& remaining;
    long long& newtonIters;
    long long& lineTrials;
    long long& limitHits;
    long long& gridLimitHits;
    long long& deviceEvals;
    double& bestFn;
    bool& keptBest;
    bool& lastConverged;
    double& lastResidual;
    const SolvePolicy& policy;
    bool powerTubes = false;
    double modeTol = 0.0;
    bool acceptFirstStep = false;
    const unsigned char* frozen = nullptr;  ///< Replayed ports, or those a lamp recorded alone skips: their residual is not the solve's
    std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::time_point::max();
    bool dropZeroCorrections = false;
    long long evalCap = std::numeric_limits<long long>::max();
    const double* zPanels = nullptr;
    bool tangentEnd = false;  ///< the last allowed step leaves its linearisation's currents and the network's voltages
    enum Raw { NoStepLimit = 1, NoJunctionLimit = 2, NoLineSearch = 4, NoPlates = 8, FullLastStep = 16, LawEnd = 32, ExactPair = 64, Nonmonotone = 128, LoadLine = 256, Sharpen = 512, NetworkGrids = 1024, KeptStart = 2048,
               Mix = 4096, NoRemix = 8192, NoRestart = 16384, NoDomainResolve = 32768, MixThree = 65536, Rails = 131072, SharpRails = 262144, DriveSteps = 524288, Descent = 1048576,
               NoPlatePair = 2097152, Eliminate = 4194304, KeepBest = 8388608, PlateSides = 16777216 };
    int raw = 0;
    double* trace = nullptr;
    std::vector<double>* events = nullptr;  ///< a dump's log: kind, values
    Rescue* rescue = nullptr;
    PiecePicks* picks = nullptr;
    int freeChanges = 0;  ///< changes of side or region that take no step from `remaining`
    HeldFactors* factors = nullptr;
    std::vector<double>* goOn[2]{};  ///< with `best`: where a cut leaves the on-law iterate the next sample continues from
    double runaway = 10.;            ///< a cut keeps its last tangents unless the residual grew more than this in the sample
    bool keptStart = false;  ///< ii and J are the laws' at vv already
    int softened = 0;  ///< steps `sharp` softened
    double gridExtra[4]{};   ///< a pentode grid's current above its tangent, by component
    void note(double kind, double a, double b, const double* v = nullptr, int n = 0) const {
        if (events) {
            events->insert(events->end(), {kind, a, b, double(n)});
            events->insert(events->end(), v, v + n);
        }
    }
    static constexpr int kPlacing = 96;
    mutable int placing = kPlacing * static_cast<int>(rootDevices.size());  ///< law evaluations left for placing the junctions of held pieces
    bool spent() const noexcept {
        return remaining < 0 || deviceEvals >= evalCap || (deadline != deadline.max() && std::chrono::steady_clock::now() >= deadline);
    }
};

class RootNewton {
public:
    static inline double maxAbs(const std::vector<double>& v, int n) noexcept {
        double m = 0.0;
        const double* d = v.data();
        for (int i = 0; i < n; ++i)
            m = std::max(m, std::abs(d[i]));
        return m;
    }

    /// A device's law; held on a piece, past that piece's end the tangent there goes on.
    static void lawInto(NewtonContext& ctx, const RootDevice& dev, const double* v, double* i, double* J) noexcept {
        const int o = dev.portBase, n = dev.numPorts, K = ctx.K;
        const bool holds = ctx.picks && dev.kind != DeviceKind::OpAmp && ctx.picks->holds(o);
        double at[3], *ports = const_cast<double*>(v) + o;
        if (holds) {
            std::copy_n(ports, n, at);
            ontoPiece(ctx, dev, ctx.picks->piece(o), ports);
            J = J ? J : ctx.picks->slopes.data();
            if (dev.kind == DeviceKind::Triode)
                const_cast<unsigned char&>(ctx.triodeDomainPin[o]) = ctx.picks->piece(o) & 2;  // 2: cut off
        }
        RootResidual::currentsForDevice(dev, ctx.comp, ctx.ctrlResValues.data(), ctx.pentodes.data(), ctx.bjts.data(), ctx.opAmps.data(),
            ctx.opAmpVp.data(), ctx.opAmpAlpha.data(), ctx.opAmpMaxDv.data(), ctx.staticMode, ctx.triodeDomainPin.data(), ctx.Z.data(), K, v, i, J, ctx.deviceEvals);
        if (!holds)
            return;
        const bool cut = tube(dev) ? ctx.picks->piece(o) & 2 : fet(dev) && ctx.picks->piece(o) == 1;  // cut-off
        for (int r = 0; r < n; ++r) {
            double* row = J + static_cast<size_t>(o + r) * K + o;
            if (cut)
                i[o + r] = 0., std::fill_n(row, n, 0.);
            for (int c = 0; c < n; ++c)
                i[o + r] += row[c] * (at[c] - ports[c]);
        }
        std::copy_n(at, n, ports);
    }
    static bool tube(const RootDevice& dev) noexcept { return dev.kind == DeviceKind::Triode || dev.kind == DeviceKind::Pentode; }
    static bool fet(const RootDevice& dev) noexcept { return dev.kind == DeviceKind::Jfet || dev.kind == DeviceKind::Mosfet; }
    /// Moves a device's own ports to the end of its piece where they are past it.
    static void ontoPiece(const NewtonContext& ctx, const RootDevice& dev, int piece, double* v) noexcept {
        const auto side = [](double x, double end, bool above) { return above ? std::max(x, end) : std::min(x, end); };
        if (dev.kind == DeviceKind::Bjt) {
            const auto& m = ctx.bjts[dev.compIndex];
            const double s = m.pnp ? -1. : 1., be = side(s * v[1], m.diode.vcrit, piece & 1), bc = side(s * (v[1] - v[0]), m.diodeBc.vcrit, piece & 2);
            v[1] = s * be, v[0] = s * (be - bc);
        } else if (dev.kind == DeviceKind::Diode)
            v[0] = side(v[0], ctx.comp.of<DiodeDevice>()[dev.compIndex].model.vcrit, piece);
        else if (tube(dev)) {
            double& grid = v[dev.kind == DeviceKind::Triode ? 2 : 1];
            grid = side(grid, 0., piece & 1);
        }
    }

    static inline void currentsInto(NewtonContext& ctx, const std::vector<double>& v,
                                    std::vector<double>& i, std::vector<double>& J) noexcept {
        const double* LIVEWDF_RESTRICT vData = v.data();
        double* LIVEWDF_RESTRICT iData = i.data();
        double* LIVEWDF_RESTRICT jData = J.data();
        for (const auto& dev : ctx.rootDevices) {
            lawInto(ctx, dev, vData, iData, jData);
        }
    }

    static inline void currentsOnlyInto(NewtonContext& ctx, const std::vector<double>& v,
                                        std::vector<double>& i) noexcept {
        const double* LIVEWDF_RESTRICT vData = v.data();
        double* LIVEWDF_RESTRICT iData = i.data();
        for (const auto& dev : ctx.rootDevices) {
            lawInto(ctx, dev, vData, iData, nullptr);
        }
    }

    // Residual starts at v - vOc. The correction subtracts Z*u from -F after the dot product.
    template<bool Residual>
    static void applyPanels(const NewtonContext& ctx, const double* x, const double* v, double* out) noexcept {
        constexpr int w = detail::transferPanelWidth;
        const double* z = ctx.zPanels;
        for (int r = 0; r < ctx.K; r += w) {
            const int count = std::min(w, ctx.K - r);
            double sum[w]{};
            if constexpr (Residual)
                for (int i = 0; i < count; ++i)
                    sum[i] = v[r + i] - ctx.vOc[r + i];
            for (int j = 0; j < ctx.nRed; ++j, z += w) {
                const double current = x[Residual ? ctx.redCol[j] : j];
                for (int i = 0; i < w; ++i)
                    sum[i] += z[i] * current;
            }
            for (int i = 0; i < count; ++i)
                out[r + i] = Residual ? sum[i] : -v[r + i] - sum[i];
        }
    }

    static inline void residualInto(const NewtonContext& ctx, const std::vector<double>& v,
                                    const std::vector<double>& vOc, const std::vector<double>& Z,
                                    const std::vector<double>& i, std::vector<double>& F) noexcept {
        if (ctx.factors && ctx.factors->packed) {
            ctx.factors->map.apply(i);
            for (int r = 0; r < ctx.K; ++r)
                F[r] = v[r] - vOc[r] + ctx.factors->map.out[r];
        } else if (ctx.zPanels)
            applyPanels<true>(ctx, i.data(), v.data(), F.data());
        else
            RootResidual::residualInto(v.data(), vOc.data(), ctx.Zred.empty() ? Z.data() : ctx.Zred.data(),
                i.data(), F.data(), ctx.redCol.data(), ctx.nRed, ctx.K, !ctx.Zred.empty());
        for (int r = 0; ctx.frozen && r < ctx.K; ++r)
            F[static_cast<size_t>(r)] *= !ctx.frozen[r];
    }

    static double rowFloor(const NewtonContext& ctx, int r) noexcept {
        const int K = ctx.K;
        double row = std::abs(ctx.vv[r]) + std::abs(ctx.vOc[r]);
        for (int j = 0; j < K; ++j) {
            if (ctx.Z[r * K + j] == 0.0)
                continue;
            double scale = std::abs(ctx.ii[j]);
            for (int k = 0; k < K; ++k)
                scale += std::abs(ctx.J[j * K + k] * ctx.vv[k]);
            row += std::abs(ctx.Z[r * K + j]) * scale;
        }
        return 64.0 * std::numeric_limits<double>::epsilon() * row;
    }

    static double roundingFloor(const NewtonContext& ctx) noexcept {
        double floor = 0.0;
        for (int r = 0; r < ctx.K; ++r)
            floor = std::max(floor, rowFloor(ctx, r));
        return floor;
    }

    static bool rowsAtFloor(const NewtonContext& ctx, double tol) noexcept {
        for (int r = 0; r < ctx.K; ++r)
            if (std::abs(ctx.F[r]) > tol && std::abs(ctx.F[r]) > rowFloor(ctx, r))
                return false;
        return true;
    }

    static const RootDevice* coupledPentodes(const NewtonContext& ctx) noexcept {
        if (ctx.staticMode || ctx.pentodes.size() != 2 || ctx.rootDevices.size() < 2)
            return nullptr;
        const auto& devices = ctx.rootDevices;
        const auto left = std::find_if(devices.begin(), devices.end(), [](const RootDevice& d) {
            return d.kind == DeviceKind::Pentode;
        });
        if (left == devices.end() || left + 1 == devices.end() || left[1].kind != DeviceKind::Pentode)
            return nullptr;
        const int l = left[0].portBase, r = left[1].portBase;
        const double* zl = ctx.Z.data() + l * ctx.K;
        const double* zr = ctx.Z.data() + r * ctx.K;
        // Grid current is held fixed. Screen current changes with plate voltage,
        // so an isolated plate-pair map requires no screen-to-plate transfer.
        if (zl[l + 2] != 0. || zl[r + 2] != 0. || zr[l + 2] != 0. || zr[r + 2] != 0. ||
            zl[r] == 0. || !(std::abs(zl[r] - zr[l]) <= 1e-12 * std::abs(zl[r])))
            return nullptr;
        return &*left;
    }

    static double projectPentodePlates(NewtonContext& ctx, const RootDevice* pair, std::vector<double>& v,
                                     std::vector<double>& i, std::vector<double>* jacobian,
                                     std::vector<double>& residual, double initialNorm) noexcept {
        const auto& left = pair[0];
        const auto& right = pair[1];
        const int l = left.portBase, r = right.portBase;
        // Near the solution a further ordinary Newton step costs less.
        if (std::max(std::abs(residual[l]), std::abs(residual[r])) < .05)
            return initialNorm;
        const double* zl = ctx.Z.data() + l * ctx.K;
        const double* zr = ctx.Z.data() + r * ctx.K;
        const auto& model1 = ctx.pentodes[left.compIndex];
        const auto& model2 = ctx.pentodes[right.compIndex];
        DerkDPlate law1, law2;
        if (!law1.at(model1, v.data() + l, i[l + 2]) || !law2.at(model2, v.data() + r, i[r + 2]))
            return initialNorm;
        const double drive1 = v[l] - residual[l] + zl[l] * i[l] + zl[r] * i[r];
        const double drive2 = v[r] - residual[r] + zr[l] * i[l] + zr[r] * i[r];
        double plate1, plate2;
        if (!solvePentodePlatePair(law1, law2, drive1, drive2, zl[l], zr[r], zl[r], plate1, plate2))
            return initialNorm;

        // A plate crossing can abruptly change screen current. Accept the
        // projection only if every row stays within the original residual norm.
        const auto screenDelta = [&](int port, double plate, const DerkDPlate& law, const ReefmanPentode& m) {
            return (plate >= 0. || m.quadric ? law.screenBase * m.split().screenShare(std::max(plate, 0.)) : 0.) - i[port + 2];
        };
        const double dIp1 = law1.current(plate1) - i[l], dIp2 = law2.current(plate2) - i[r];
        const double dIs1 = screenDelta(l, plate1, law1, model1.reefman);
        const double dIs2 = screenDelta(r, plate2, law2, model2.reefman);
        for (int j = 0; j < ctx.K; ++j) {
            const double* row = ctx.Z.data() + j * ctx.K;
            const double dv = j == l ? plate1 - v[l] : (j == r ? plate2 - v[r] : 0.);
            const double projected = residual[j] + dv + row[l] * dIp1 + row[r] * dIp2 +
                                     row[l + 2] * dIs1 + row[r + 2] * dIs2;
            if (!(std::abs(projected) <= initialNorm))
                return initialNorm;
        }
        v[l] = plate1;
        v[r] = plate2;
        for (const auto* device : {&left, &right}) {
            RootResidual::currentsForDevice(*device, ctx.comp, ctx.ctrlResValues.data(), ctx.pentodes.data(),
                ctx.bjts.data(), ctx.opAmps.data(), ctx.opAmpVp.data(), ctx.opAmpAlpha.data(), ctx.opAmpMaxDv.data(),
                ctx.staticMode, ctx.triodeDomainPin.data(), ctx.Z.data(), ctx.K, v.data(), i.data(),
                jacobian ? jacobian->data() : nullptr, ctx.deviceEvals);
        }
        residualInto(ctx, v, ctx.vOc, ctx.Z, i, residual);
        return maxAbs(residual, ctx.K);
    }

    static inline int limitDiodePorts(NewtonContext& ctx, double* v, const double* vOld) noexcept {
        return RootResidual::limitDiodePorts(
            v, vOld, ctx.junctionLimiters.data(), ctx.junctionLimiters.size(),
            ctx.gridJunctionLimiters.data(), ctx.raw & NewtonContext::LoadLine ? 0 : ctx.gridJunctionLimiters.size(), ctx.gridLimitHits);
    }

    static inline int limitBjtJunctions(NewtonContext& ctx, double* v, const double* vOld) noexcept {
        return RootResidual::limitBjtJunctions(v, vOld, ctx.rootLayout, ctx.bjts.data());
    }

    // Select a trial just beyond the last hard-clamp boundary on a
    // rejected Newton step. The residual still certifies the trial using
    // the original device law.
    static inline double clampAwareStep(const NewtonContext& ctx, double rejected) noexcept {
        if (ctx.opAmps.empty())
            return rejected * .5;
        double boundary = 0.0;
        for (const RootDevice& dev : ctx.rootDevices) {
            if (dev.kind != DeviceKind::OpAmp)
                continue;
            const auto j = dev.compIndex;
            const OpAmpModel& amp = ctx.opAmps[j];
            const int o = dev.portBase;
            const double prev = ctx.opAmpVp[j];
            const double alpha = std::clamp(ctx.opAmpAlpha[j], 0.0, 1.0);
            const double gain = ctx.staticMode ? amp.openLoopGain : alpha * amp.openLoopGain / (1.0 + alpha);
            const double bias = ctx.staticMode ? 0.0 : prev / (1.0 + alpha);
            const double raw = bias + gain * (ctx.vv[o + 1] - ctx.vv[o + 2]);
            const double delta = gain * (ctx.dv[o + 1] - ctx.dv[o + 2]);
            if (delta == 0.0)
                continue;
            const double maxDv = ctx.opAmpMaxDv[j];
            double lo = amp.softRails ? -std::numeric_limits<double>::infinity() : amp.railLow();
            double hi = amp.softRails ? std::numeric_limits<double>::infinity() : amp.railHigh();
            if (!ctx.staticMode) {
                lo = std::max(lo, prev - maxDv);
                hi = std::min(hi, prev + maxDv);
            }
            if (lo >= hi)
                continue;
            for (double limit : {lo, hi}) {
                const double hit = (limit - raw) / delta;
                if (hit > boundary && hit < rejected * .95)
                    boundary = hit;
            }
        }
        if (boundary < 1e-6)
            return rejected * .5;
        return std::min(boundary * 1.01, rejected * .95);
    }

    static double predict(double last, double older, double down, double up) noexcept {
        return last + std::clamp(last - older, -down, up);
    }

    static bool predictionChangesSeed(const NewtonContext& ctx) noexcept {
        for (int r = 0; r < ctx.K; ++r) {
            const double seed = predict(ctx.vvPrev[r], ctx.vvPrev2[r], ctx.predDown[r], ctx.predUp[r]);
            if (std::memcmp(&seed, &ctx.vvPrev[r], sizeof(seed)) != 0)
                return true;
        }
        return false;
    }

    /// `dv` from the reduced currents in `rN`.
    static void expand(NewtonContext& ctx) noexcept {
        if (ctx.factors && ctx.factors->packed) {
            // The ports the reduction dropped carry no current.
            std::fill_n(ctx.dv.begin(), ctx.K, 0.);
            for (int j = 0; j < ctx.nRed; ++j)
                ctx.dv[ctx.redCol[j]] = ctx.rN[j];
            ctx.factors->map.apply(ctx.dv);
            for (int r = 0; r < ctx.K; ++r)
                ctx.dv[r] = -ctx.F[r] - ctx.factors->map.out[r];
        } else if (ctx.zPanels)
            applyPanels<false>(ctx, ctx.rN.data(), ctx.F.data(), ctx.dv.data());
        else
            RootJacobian::expandStep(ctx.rN.data(), ctx.Zred.empty() ? ctx.Z.data() : ctx.Zred.data(), ctx.F.data(),
                ctx.Zred.empty() ? ctx.redCol.data() : nullptr, ctx.nRed, ctx.K, ctx.dv.data());
    }

    /// Moves `dv` to where a conducting pentode grid's exact law, not its tangent, meets the rest of the linearised network.
    /// The network's answer to a unit current there is one more right-hand side; a tangent alone walks down the exponential
    /// one thermal voltage a step.
    template<class Solve>
    static void gridOnNetwork(NewtonContext& ctx, const RootDevice& dev, Solve&& solve) noexcept {
        const int g = dev.portBase + 1, K = ctx.K, n = ctx.nRed;
        const double slope = ctx.J[static_cast<size_t>(g) * K + g];
        const double tangent = ctx.vv[g] + ctx.dv[g];
        if (!(tangent > 0. || (slope * ctx.Z[static_cast<size_t>(g) * K + g] > .01 && std::abs(ctx.dv[g]) > 1e-3)))
            return;
        const int j = static_cast<int>(std::find(ctx.redCol.data(), ctx.redCol.data() + n, g) - ctx.redCol.data());
        if (j == n)
            return;
        double own[64];
        double* answer = ctx.factors ? ctx.factors->columns.data() + static_cast<size_t>(dev.compIndex) * K : own;
        if (!(ctx.factors && ctx.factors->answered >> dev.compIndex & 1)) {
            double unit[64]{};
            unit[j] = 1.;
            solve(unit);
            if (ctx.factors && ctx.factors->packed) {
                std::fill_n(answer, K, 0.);
                for (int c = 0; c < n; ++c)
                    answer[ctx.redCol[c]] = unit[c];
                ctx.factors->map.apply(answer);
                std::copy_n(ctx.factors->map.out.data(), K, answer);
            } else for (int r = 0; r < K; ++r) {
                double v = 0.;
                for (int c = 0; c < n; ++c)
                    v += (ctx.Zred.empty() ? ctx.Z[static_cast<size_t>(r) * K + ctx.redCol[c]] : ctx.Zred[static_cast<size_t>(r) * n + c]) * unit[c];
                answer[r] = v;
            }
            if (ctx.factors)
                ctx.factors->answered |= 1u << dev.compIndex;
        }
        const double y = answer[g], rest = 1. - y * slope;
        if (!(y > 0. && rest > 1e-12))
            return;
        const double base = ctx.ii[g] - slope * ctx.vv[g];
        double ig, dig;
        const auto& model = ctx.pentodes[dev.compIndex];
        const double drive = (tangent + y * base) / rest, z = y / rest;
        const double x = model.modelKind == PentodeModelKind::Reefman ? PentodePairSolve::grid(model.reefman, drive, z, ig, dig)
                                                                      : PentodePairSolve::grid(model.koren, drive, z, ig, dig);
        const double extra = ig - (base + slope * x);
        for (int r = 0; r < K; ++r)
            ctx.dv[r] -= answer[r] * extra;
        ctx.gridExtra[dev.compIndex] = extra;
    }

    /// The Newton step `dv` from `F` and `J` at `vv`; `assembled` runs between the reduced assembly and its solve.
    template<class Mark>
    static inline bool newtonStep(NewtonContext& ctx, Mark&& assembled) noexcept {
        const double* z = ctx.Zred.empty() ? ctx.Z.data() : ctx.Zred.data();
        const int* colOf = ctx.Zred.empty() ? ctx.redCol.data() : nullptr;
        if (ctx.factors)
            return heldStep(ctx, z, colOf, assembled);
        RootJacobian::reducedAssemble(z, ctx.J.data(), ctx.F.data(), colOf, ctx.nRed, ctx.K,
            ctx.rootDevices.data(), ctx.rootDevices.size(), ctx.Mr.data(), ctx.rN.data());
        assembled();
        std::ranges::fill(ctx.gridExtra, 0.);
        // The kept factors cost more than the plain solve, so only a step from near a grid's conduction asks for them.
        const bool grids = ctx.raw & NewtonContext::NetworkGrids && !(smoothLaws() & WideJoins) && ctx.pentodes.size() <= std::size(ctx.gridExtra) && ctx.nRed <= 64 && ctx.K <= 64 &&
            std::ranges::any_of(ctx.rootDevices, [&](const RootDevice& dev) { return dev.kind == DeviceKind::Pentode && ctx.vv[dev.portBase + 1] > -1.; });
        if (grids || ctx.raw & NewtonContext::Rails) {
            if (!detail::factorLUData(ctx.Mr.data(), pivots, ctx.nRed))
                return false;
            detail::solveLUData(ctx.Mr.data(), pivots, ctx.rN.data(), ctx.nRed);
            expand(ctx);
            for (const auto& dev : ctx.rootDevices)
                if (grids && dev.kind == DeviceKind::Pentode)
                    gridOnNetwork(ctx, dev, [&](double* unit) { detail::solveLUData(ctx.Mr.data(), pivots, unit, ctx.nRed); });
            return true;
        }
        const bool drop = ctx.dropZeroCorrections && !ctx.staticMode && ctx.nRed >= 8 && !ctx.Zred.empty();
        const bool solved = drop ? detail::solveDroppingZeroCorrections(ctx.Mr.data(), ctx.rN.data(), ctx.nRed)
                          : ctx.nRed == 1 ? detail::solve1(ctx.Mr.data(), ctx.rN.data())
                                          : detail::solveData(ctx.Mr.data(), ctx.rN.data(), ctx.nRed);
        if (solved)
            expand(ctx);
        return solved;
    }

    /// `newtonStep` through the kept factors, made anew when a slope moved too far.
    template<class Mark>
    static bool heldStep(NewtonContext& ctx, const double* z, const int* colOf, Mark&& assembled) noexcept {
        auto& f = *ctx.factors;
        const int n = ctx.nRed;
        f.reused = f.fits(ctx.rootDevices, ctx.J, ctx.K);
        if (f.reused) {
            for (const auto& dev : ctx.rootDevices)
                for (int k = 0; k < dev.numActiveRows; ++k) {
                    double sum = 0.;
                    for (int c = dev.portBase; c < dev.portBase + dev.numPorts; ++c)
                        sum -= ctx.J[static_cast<size_t>(activePort(dev, k)) * ctx.K + c] * ctx.F[c];
                    ctx.rN[dev.activeRowBase + k] = sum;
                }
        } else {
            f.lu.resize(detail::plainFactorsSize(n)), f.pivots.resize(n), f.columns.resize(ctx.pentodes.size() * ctx.K), f.answers.resize(static_cast<size_t>(n) * n), f.asked.assign(static_cast<size_t>(n), 0);
            RootJacobian::reducedAssemble(z, ctx.J.data(), ctx.F.data(), colOf, n, ctx.K, ctx.rootDevices.data(), ctx.rootDevices.size(), ctx.Mr.data(), ctx.rN.data());
            f.pivoted = !(f.plain && n <= 64 && detail::factorPlainData(ctx.Mr.data(), f.lu.data(), n));
            if (f.pivoted) {
                f.unpivotable += f.plain;
                std::copy_n(ctx.Mr.data(), static_cast<size_t>(n) * n, f.lu.data());
                if (!(f.held = detail::factorLUData(f.lu.data(), f.pivots.data(), n)))
                    return false;
            }
            f.remember(ctx.rootDevices, ctx.J, ctx.K);
            f.held = true, f.answered = 0;
        }
        ++(f.reused ? f.kept : f.factored);
        assembled();
        std::ranges::fill(ctx.gridExtra, 0.);
        f.solve(ctx.rN.data(), n);
        expand(ctx);
        if (ctx.raw & NewtonContext::NetworkGrids && !(smoothLaws() & WideJoins) && ctx.pentodes.size() <= std::size(ctx.gridExtra) && n <= 64)
            for (const auto& dev : ctx.rootDevices)
                if (dev.kind == DeviceKind::Pentode)
                    gridOnNetwork(ctx, dev, [&](double* unit) { f.solve(unit, n); });
        return true;
    }

    static inline thread_local int pivots[256];

    /// Leaves in `rN` the currents that answer `a` amperes more drawn at `port` and `b` at the next, every law on its tangent.
    static void draw(NewtonContext& ctx, int port, double a, double b) noexcept {
        const auto amps = [&](int j) { return ctx.redCol[j] == port ? a : ctx.redCol[j] == port + 1 ? b : 0.0; };
        for (int j = 0; j < ctx.nRed; ++j)
            ctx.rN[j] = ctx.factors ? 0.0 : amps(j);
        for (int j = 0; ctx.factors && j < ctx.nRed; ++j)
            if (const double x = amps(j); x != 0.0) {
                const double* unit = ctx.factors->answer(j, ctx.nRed);
                for (int k = 0; k < ctx.nRed; ++k)
                    ctx.rN[k] += x * unit[k];
            }
        if (!ctx.factors)
            detail::solveLUData(ctx.Mr.data(), pivots, ctx.rN.data(), ctx.nRed);
    }
    /// What the last `draw` takes off v[row].
    static double drop(const NewtonContext& ctx, int row) noexcept {
        double sum = 0.0;
        for (int j = 0; j < ctx.nRed; ++j)
            sum += ctx.Z[static_cast<size_t>(row) * ctx.K + ctx.redCol[j]] * ctx.rN[j];
        return sum;
    }

    static int tubeRegion(double grid, double plate) noexcept { return (grid > 0.0) + 2 * (plate < 1e-7); }
    /// The region of its law a device stands in at `v`, where it draws `i`.
    static int region(const NewtonContext& ctx, const RootDevice& dev, const double* v, const double* i) noexcept {
        const int o = dev.portBase;
        if (ctx.picks && ctx.picks->holds(o))
            return ctx.picks->piece(o);
        switch (dev.kind) {
        case DeviceKind::Bjt: {
            const auto& m = ctx.bjts[dev.compIndex];
            const double s = m.pnp ? -1.0 : 1.0;
            return (s * v[o + 1] > m.diode.vcrit) + 2 * (s * (v[o + 1] - v[o]) > m.diodeBc.vcrit);
        }
        case DeviceKind::Diode:
            return v[o] > ctx.comp.of<DiodeDevice>()[dev.compIndex].model.vcrit;
        case DeviceKind::Jfet:
        case DeviceKind::Mosfet:
            return withFet(ctx.comp, dev.kind, dev.compIndex, [&](const auto& m) { return static_cast<int>(m.evaluate(v[o + 1], v[o]).region); });
        case DeviceKind::Triode:
        case DeviceKind::Pentode:
            return tubeRegion(v[dev.kind == DeviceKind::Triode ? o + 2 : o + 1], i[o]);
        default:
            return 0;
        }
    }

    /// After a step from `v`, `i` to `to`, `now`: holds the devices that came back to a region they had left, and takes
    /// the currents of those held where they came from again. True if any were.
    static bool pickRegions(NewtonContext& ctx, const double* v, const double* i, const double* to, double* now, double* J) noexcept {
        bool again = false;
        for (const auto& dev : ctx.rootDevices) {
            const int o = dev.portBase;
            if (!ctx.picks || ctx.picks->ampsOnly || dev.kind == DeviceKind::OpAmp || dev.kind == DeviceKind::ControlledRes || ctx.picks->holds(o))
                continue;
            const int from = region(ctx, dev, v, i), next = region(ctx, dev, to, now);
            ctx.picks->stand(o, from);
            const int piece = ctx.picks->go(o, from, next, ctx.remaining);
            ctx.picks->stand(o, piece);
            if (piece != next)
                lawInto(ctx, dev, to, now, J), again = true;
        }
        return again;
    }

    /// Whether the section holds more than tubes, and the held-piece steps cover it.
    static bool railTrials(const NewtonContext& ctx) noexcept {
        return ctx.nRed <= static_cast<int>(std::size(pivots)) && ctx.opAmps.size() <= OpAmpPieces::kAmps && std::ranges::none_of(ctx.opAmps, &OpAmpModel::softRails) &&
               std::ranges::any_of(ctx.rootDevices, [](const RootDevice& dev) { return dev.kind != DeviceKind::Triode && dev.kind != DeviceKind::Pentode && dev.kind != DeviceKind::ControlledRes; });
    }

    /// The linearised start: one full Newton step from the last root, whose currents and Jacobian `ii` and `J` still
    /// hold, with this sample's residual. No law is evaluated; the step costs one factorisation.
    static inline bool linearisedStart(NewtonContext& ctx) noexcept {
        residualInto(ctx, ctx.vv, ctx.vOc, ctx.Z, ctx.ii, ctx.F);
        if (ctx.remaining-- <= 0 || !newtonStep(ctx, [] {}))
            return false;
        for (int r = 0; r < ctx.K; ++r)
            ctx.vv[static_cast<size_t>(r)] += ctx.dv[static_cast<size_t>(r)];
        return true;
    }

    /// Nonlinear elimination: a triode's trial `vp`, `vg` moved to its exact solution, domain included, on the load line its
    /// tangent currents and the rest of the linearised network define. Quadratic convergence stays, the knees go.
    static void triodeOnLoadLine(NewtonContext& ctx, const RootDevice& dev, double& vp, double& vg, double& ip, double& ig) noexcept {
        const int o = dev.portBase, K = ctx.K;
        if (ctx.picks && ctx.picks->holds(o))
            return;
        const auto z = [&](int a, int b) { return ctx.Z[static_cast<size_t>(o + a) * K + o + b]; };
        const double plate = vp + z(0, 0) * ip + z(0, 2) * ig, grid = vg + z(2, 0) * ip + z(2, 2) * ig;
        auto& pin = const_cast<unsigned char&>(ctx.triodeDomainPin[o]);
        pin = RootClosedForms::solveTriode(ctx.comp.of<TriodeDevice>()[dev.compIndex].model, plate, grid, ctx.Z.data(), o, K, ip, ig);
        vp = pin == 1 ? ip * TriodeModel::kShort * z(0, 0) : plate - z(0, 0) * ip - z(0, 2) * ig;
        vg = grid - z(2, 0) * ip - z(2, 2) * ig;
    }

    /// Adds what the slopes give for the step `dv` to the currents `i`.
    static void addTangent(const NewtonContext& ctx, double* i) noexcept {
        const auto add = [&]<int N>(int o) {
            for (int r = o; r < o + N; ++r) {
                const double* slope = ctx.J.data() + static_cast<size_t>(r) * ctx.K + o;
                double sum = i[r];
                for (int c = 0; c < N; ++c)
                    sum += slope[c] * ctx.dv[o + c];
                i[r] = sum;
            }
        };
        for (const auto& dev : ctx.rootDevices)
            dev.numPorts == 1 ? add.template operator()<1>(dev.portBase) : dev.numPorts == 2 ? add.template operator()<2>(dev.portBase) : add.template operator()<3>(dev.portBase);
    }

    /// The currents the last iterate's tangent gives at its step `dv`.
    static void tangentCurrents(const NewtonContext& ctx, double* i) noexcept {
        std::copy_n(ctx.ii.data(), ctx.K, i);
        addTangent(ctx, i);
        for (const auto& dev : ctx.rootDevices)
            if (dev.kind == DeviceKind::Pentode && dev.compIndex < std::size(ctx.gridExtra))
                i[dev.portBase + 1] += ctx.gridExtra[dev.compIndex];
    }

    /// What `tubesOnLoadLines` solves against at `v`, `i`: a tube port's voltage with its own currents taken out, a coupled
    /// plate's with both plates', a screen's as it is.
    static void tubeDrives(const NewtonContext& ctx, const double* v, const double* i, double* drive) noexcept {
        const auto z = [&](int a, int b) { return ctx.Z[static_cast<size_t>(a) * ctx.K + b]; };
        std::copy_n(v, ctx.K, drive);
        for (const auto& dev : ctx.rootDevices) {
            const int o = dev.portBase;
            if (dev.kind == DeviceKind::Triode) {
                for (int r : {o, o + 2})
                    drive[r] += z(r, o) * i[o] + z(r, o + 2) * i[o + 2];
            } else if (dev.kind == DeviceKind::Pentode) {
                drive[o + 1] += z(o + 1, o + 1) * i[o + 1];
                drive[o] += z(o, o) * i[o];
                if (ctx.raw & NewtonContext::PlateSides) {
                    for (const auto& mate : ctx.rootDevices)
                        if (&mate != &dev && mate.kind == DeviceKind::Pentode)
                            drive[o] += z(o, mate.portBase) * i[mate.portBase];
                } else if (const RootDevice* mate = plateMate(ctx, dev))
                    drive[o] += z(o, mate->portBase) * i[mate->portBase];
            }
        }
    }

    /// The same for every triode, pentode grid and coupled plate pair at `v`, the last iterate's `ii`, `J` and step `dv`;
    /// `i` takes the devices' currents there, the other ports' tangent ones.
    static void devicesOnLoadLines(NewtonContext& ctx, double* v, double* i) noexcept {
        tangentCurrents(ctx, i);
        tubesOnLoadLines(ctx, v, i);
    }

    /// The curve: how far a step undoes the last one softens the whole circuit at once. The step is cut to land between the two and
    /// every slope averaged over the stretch its device crossed, sharp again as the error falls (Jacobian smoothing, Chen, Qi and
    /// Sun 1998). Both are measured on the devices' drives q = v + Zown i, where no slope exceeds 1 / Zown; in port volts a
    /// conducting grid hides the stretch it crossed.
    struct Sharpness {
        static constexpr double kFade = .25;  ///< the share of the last step's gentleness that stays
        static constexpr double kStuck = .3;  ///< a step that leaves less than this of the error is no cycle: nothing is measured
        double gentle = 0.;

        /// The factor the next step takes; `ahead` its move of the drives.
        static double cut(const double* ahead, const double* moved, int n) noexcept {
            double undone = 0., length = 0.;
            for (int r = 0; r < n; ++r)
                undone -= ahead[r] * moved[r], length += moved[r] * moved[r];
            return undone > .7 * length ? 1. - .5 * std::min(undone / length, 1.) : 1.;
        }
        /// After a step that moved the drives by `now` (which replaces `moved`): whether to soften the slopes there.
        bool update(const double* now, double* moved, int n, double error, double last) noexcept {
            double back = 0., size = 0.;
            for (int r = 0; r < n; ++r)
                back -= now[r] * moved[r], size += moved[r] * moved[r], moved[r] = now[r];
            const double reversed = size > 0. ? std::clamp(back / size, 0., 1.) : 0.;
            gentle = std::max(reversed * std::min(1., error / last), kFade * gentle);
            return gentle > 1e-3;
        }
        /// J (n x n at stride `w`), the slopes di/dv at the new ports, moved `gentle` of the way to the secant of di over dq.
        /// `z` is the diagonal of Zown; a port without one (a screen) is no corner and keeps its slope.
        void soften(double* J, int w, int n, const double* z, const double* di, const double* dq) const noexcept {
            double length = 0., S[9], T[9];
            for (int c = 0; c < n; ++c)
                length += z[c] > 0. ? dq[c] * dq[c] : 0.;
            if (!(length > 1e-6))
                return;
            // S = J (I + Z J)^-1, the slopes on the drives, and back.
            const auto through = [&](double sign) {
                for (int r = 0; r < n; ++r)
                    for (int c = 0; c < n; ++c)
                        T[r * n + c] = (r == c) + sign * z[r] * S[r * n + c];
                return rightDivide(S, T, n);
            };
            for (int r = 0; r < n; ++r)
                std::copy_n(J + r * w, n, S + r * n);
            if (!through(1.))
                return;
            for (int r = 0; r < n; ++r) {
                double off = di[r];
                for (int c = 0; c < n; ++c)
                    off -= S[r * n + c] * dq[c];
                for (int c = 0; c < n; ++c)
                    S[r * n + c] += z[c] > 0. ? gentle * off * dq[c] / length : 0.;
            }
            if (through(-1.))
                for (int r = 0; r < n; ++r)
                    std::copy_n(S + r * n, n, J + r * w);
        }
        /// S := S T^-1.
        static bool rightDivide(double* S, double* T, int n) noexcept {
            for (int k = 0; k < n; ++k) {
                if (!(std::abs(T[k * n + k]) > 1e-9))
                    return false;
                const double p = 1. / T[k * n + k];
                for (int r = 0; r < n; ++r)
                    T[r * n + k] *= p, S[r * n + k] *= p;
                for (int c = 0; c < n; ++c)
                    if (const double f = T[k * n + c]; c != k)
                        for (int r = 0; r < n; ++r)
                            T[r * n + c] -= f * T[r * n + k], S[r * n + c] -= f * S[r * n + k];
            }
            return true;
        }
    };

    /// The ports of `dev` its law reads, with the impedance its trial solves itself.
    static int lawPorts(const NewtonContext& ctx, const RootDevice& dev, int* port, double* z) noexcept {
        const int skip = dev.kind == DeviceKind::Triode ? 1 : dev.kind == DeviceKind::Pentode || dev.kind == DeviceKind::OpAmp ? -1 : 2;
        int n = 0;
        for (int k = 0; k < dev.numPorts; ++k)
            if (k != skip) {
                port[n] = dev.portBase + k;
                z[n] = dev.kind == DeviceKind::Pentode && k == 2 ? 0. : ctx.Z[static_cast<size_t>(port[n]) * (ctx.K + 1)];
                ++n;
            }
        return n;
    }

    /// Moves every device's trial slopes toward its secant over the step from (vv, ii) to (vt, iv).
    static void secantSlopes(NewtonContext& ctx, const Sharpness& sharp) noexcept {
        for (const auto& dev : ctx.rootDevices) {
            if (dev.kind == DeviceKind::OpAmp && ctx.raw & NewtonContext::Rails)
                continue;
            int port[3];
            double z[3], di[3], dq[3], J[9];
            const int n = lawPorts(ctx, dev, port, z);
            for (int r = 0; r < n; ++r) {
                di[r] = ctx.iv[port[r]] - ctx.ii[port[r]];
                dq[r] = ctx.vt[port[r]] - ctx.vv[port[r]] + z[r] * di[r];
                for (int c = 0; c < n; ++c)
                    J[r * n + c] = ctx.Jt[static_cast<size_t>(port[r]) * ctx.K + port[c]];
            }
            sharp.soften(J, n, n, z, di, dq);
            for (int r = 0; r < n; ++r)
                for (int c = 0; c < n; ++c)
                    ctx.Jt[static_cast<size_t>(port[r]) * ctx.K + port[c]] = J[r * n + c];
        }
    }

    /// The devices' drives move by `out` when their ports move by dv(r) and their currents by di(r); ports no law reads stay 0.
    template<class Dv, class Di>
    static void driveMove(const NewtonContext& ctx, double* out, Dv&& dv, Di&& di) noexcept {
        std::fill_n(out, ctx.K, 0.);
        for (const auto& dev : ctx.rootDevices) {
            int port[3];
            double z[3];
            for (int n = lawPorts(ctx, dev, port, z), k = 0; k < n; ++k)
                out[port[k]] = dv(port[k]) + z[k] * di(port[k], dev);
            for (const auto& other : ctx.rootDevices)  // the plates on one output transformer answer together
                if (dev.kind == DeviceKind::Pentode && other.kind == DeviceKind::Pentode && &other != &dev)
                    out[port[0]] += ctx.Z[static_cast<size_t>(port[0]) * ctx.K + other.portBase] * di(other.portBase, other);
        }
    }

    /// The pentode whose plate shares `dev`'s output transformer, or null.
    static const RootDevice* plateMate(const NewtonContext& ctx, const RootDevice& dev) noexcept {
        for (const auto& other : ctx.rootDevices)
            if (const double z = ctx.Z[static_cast<size_t>(dev.portBase) * ctx.K + other.portBase];
                &other != &dev && other.kind == DeviceKind::Pentode && (ctx.raw & NewtonContext::PlateSides ? z < -.1 * ctx.Z[static_cast<size_t>(dev.portBase) * (ctx.K + 1)] : z != 0.))
                return &other;
        return nullptr;
    }

    /// Whether `other`'s plate hangs on the transformer of the pair on ports `l` and `r`, rather than being a preamp tube's.
    static bool sharesPlates(const NewtonContext& ctx, const RootDevice& other, int l, int r) noexcept {
        const double* z = &ctx.Z[static_cast<size_t>(l) * ctx.K];
        return other.kind == DeviceKind::Pentode && std::abs(z[other.portBase]) > .5 * std::abs(z[r]);
    }

    /// Whether every device has an exact trial below: only then may a solve go without the limiters and the line search.
    static bool exactTrials(const NewtonContext& ctx) noexcept {
        return std::ranges::all_of(ctx.rootDevices, [&](const RootDevice& dev) {
            switch (dev.kind) {
            case DeviceKind::Triode: case DeviceKind::Pentode: case DeviceKind::ControlledRes: return true;
            case DeviceKind::Diode: {
                const auto& m = ctx.comp.of<DiodeDevice>()[dev.compIndex].model;
                return !m.stack && m.perveance == 0. && m.isat > 0.;
            }
            case DeviceKind::OpAmp: return !ctx.opAmps[dev.compIndex].hasClassABOutput() && !ctx.opAmps[dev.compIndex].softRails;
            default: return false;
            }
        });
    }

    /// An op-amp on its load line: its source is a clamped line in its input, its input a line in its output current.
    static void opAmpOnLoadLine(const NewtonContext& ctx, const RootDevice& dev, double* v, double* i) noexcept {
        const auto& amp = ctx.opAmps[dev.compIndex];
        const int o = dev.portBase;
        const auto z = [&](int a) { return ctx.Z[static_cast<size_t>(o + a) * ctx.K + o]; };
        double low, high, gain;
        const double prev = ctx.opAmpVp[dev.compIndex], alpha = ctx.opAmpAlpha[dev.compIndex], slew = ctx.opAmpMaxDv[dev.compIndex];
        const auto source = [&](double d, double& slope) { return OpAmpEngineLaw::sourceVoltage(amp, d, prev, alpha, slew, ctx.staticMode, &slope); };
        low = source(-1e9, gain), high = source(1e9, gain);
        gain = ctx.staticMode ? amp.openLoopGain : alpha * amp.openLoopGain / (1. + alpha);
        const double bias = ctx.staticMode ? 0. : prev / (1. + alpha);
        const double weight = amp.outputVoltageWeight(), g = 1. / (amp.outputImpedance + weight * z(0));
        const double out = v[o] + z(0) * i[o], in = v[o + 1] - v[o + 2] + (z(1) - z(2)) * i[o];
        // i = g (weight out - S), S = clamp(bias + gain (in - (z1 - z2) i)).
        const double loop = gain * (z(1) - z(2)) * g, open = bias + gain * in - loop * weight * out;
        const double S = loop < 1. ? std::clamp(open / (1. - loop), low, high) : open + loop * high >= high ? high : low;
        const double now = g * (weight * out - S), moved = now - i[o];
        for (int r = 0; r < 3; ++r)
            v[o + r] -= z(r) * moved;
        i[o] = now;
    }

    static void tubesOnLoadLines(NewtonContext& ctx, double* v, double* i) noexcept {
        const bool placed = ctx.raw & NewtonContext::Rails;  // op-amps and junctions stand on their held pieces already
        const auto z = [&](int a, int b) { return ctx.Z[static_cast<size_t>(a) * ctx.K + b]; };
        for (const auto& dev : ctx.rootDevices) {
            const int o = dev.portBase;
            if (dev.kind == DeviceKind::Triode)
                triodeOnLoadLine(ctx, dev, v[o], v[o + 2], i[o], i[o + 2]);
            else if (dev.kind == DeviceKind::OpAmp && !placed)
                opAmpOnLoadLine(ctx, dev, v, i);
            else if (dev.kind == DeviceKind::Diode && !placed) {
                // The junction with the load line's resistance in series is the same closed law.
                const auto& m = ctx.comp.of<DiodeDevice>()[dev.compIndex].model;
                const double drive = v[o] + z(o, o) * i[o];
                if (z(o, o) > 0. && (m.bv == 0. || drive > -m.bv)) {
                    double slope;
                    DiodeModel(m.isat, m.n, m.rs + z(o, o), m.rp).eval(drive, i[o], slope);
                    v[o] = drive - z(o, o) * i[o];
                }
            } else if (dev.kind == DeviceKind::Pentode && z(o + 1, o + 1) > 0. && !(sharedCathode(ctx, dev) > 0.)) {
                const auto& model = ctx.pentodes[dev.compIndex];
                const int g = o + 1;
                const double drive = v[g] + z(g, g) * i[g];
                double dig;
                v[g] = model.modelKind == PentodeModelKind::Reefman ? PentodePairSolve::grid(model.reefman, drive, z(g, g), i[g], dig)
                                                                    : PentodePairSolve::grid(model.koren, drive, z(g, g), i[g], dig);
            }
        }
        const RootDevice *left = nullptr, *right = nullptr;  // the pair whose further tubes went along
        for (const auto& dev : ctx.rootDevices)
            if (dev.kind == DeviceKind::Pentode && sharedCathode(ctx, dev) > 0.)
                followerOnLoadLine(ctx, dev, v, i);
            else if (const RootDevice* mate = dev.kind == DeviceKind::Pentode ? plateMate(ctx, dev) : nullptr; dev.kind == DeviceKind::Pentode && !(mate && (mate < &dev || ctx.raw & NewtonContext::NoPlatePair)) &&
                !(left && sharesPlates(ctx, dev, left->portBase, right->portBase))) {
                platesOnLoadLine(ctx, dev, mate, v, i);
                if (mate && ctx.raw & NewtonContext::PlateSides)
                    left = &dev, right = mate;
            }
    }

    /// The resistance all three ports of a lone pentode share, its load when it stands under the cathode; 0 without one.
    static double sharedCathode(const NewtonContext& ctx, const RootDevice& dev) noexcept {
        const double* z = &ctx.Z[static_cast<size_t>(dev.portBase) * (ctx.K + 1)];
        const double shared = std::min({z[1], z[2], z[ctx.K + 2]});
        return shared > .01 * z[0] && z[ctx.K + 1] > shared && !plateMate(ctx, dev) ? shared : 0.;
    }

    /// Grid, plate and screen together where the cathode current moves all three: the drop over the shared resistance is one
    /// unknown, and the current only falls as it grows, so regula falsi (Illinois) closes in from any start.
    static void followerOnLoadLine(const NewtonContext& ctx, const RootDevice& dev, double* v, double* i) noexcept {
        const int o = dev.portBase;
        const auto z = [&](int a, int b) { return ctx.Z[static_cast<size_t>(o + a) * ctx.K + o + b]; };
        const double shared = sharedCathode(ctx, dev);
        double drive[3];
        for (int r = 0; r < 3; ++r)
            drive[r] = v[o + r] + z(r, 0) * i[o] + z(r, 1) * i[o + 1] + z(r, 2) * i[o + 2];
        const auto& model = ctx.pentodes[dev.compIndex];
        double ig, dig;
        const auto miss = [&](double drop) {
            v[o + 1] = model.modelKind == PentodeModelKind::Reefman ? PentodePairSolve::grid(model.reefman, drive[1] - drop, z(1, 1) - shared, ig, dig)
                                                                    : PentodePairSolve::grid(model.koren, drive[1] - drop, z(1, 1) - shared, ig, dig);
            v[o + 2] = drive[2] - drop - (z(2, 2) - shared) * i[o + 2];
            v[o] = drive[0] - drop - (z(0, 0) - shared) * i[o];
            const auto now = model.eval(v[o + 1], v[o + 2], v[o]);
            i[o] = now.ip, i[o + 1] = ig, i[o + 2] = now.is;
            return drop - shared * (now.ip + now.is + ig);
        };
        double at = shared * (i[o] + i[o + 1] + i[o + 2]), off = miss(at), was = at - off, wasOff = miss(was);
        for (int round = 0; round < 8 && std::abs(wasOff) > 1e-9 && wasOff != off; ++round) {
            const double next = was - wasOff * (was - at) / (wasOff - off), nextOff = miss(next);
            if ((nextOff < 0.) == (wasOff < 0.) && (off < 0.) != (wasOff < 0.))
                off *= .5;
            else
                at = was, off = wasOff;
            was = next, wasOff = nextOff;
        }
    }

    /// One plate, or two on a transformer, at the grids and screens in `v`. A plate law of its own (Koren's arctangent) goes
    /// through the hyperbola that touches it, which a few rounds make exact.
    static void platesOnLoadLine(const NewtonContext& ctx, const RootDevice& left, const RootDevice* right, double* v, double* i) noexcept {
        const RootDevice* dev[] = {&left, right};
        const int tubes = right ? 2 : 1, l = left.portBase, r = right ? right->portBase : l;
        // With PlateSides a further tube on a side plays its first one: its column of Z joins that one's.
        const auto side = [&](const RootDevice& d) { return right && ctx.Z[static_cast<size_t>(l) * ctx.K + d.portBase] < 0. ? 1 : 0; };
        const auto further = [&](auto&& f) {
            if (right && ctx.raw & NewtonContext::PlateSides)
                for (const auto& d : ctx.rootDevices)
                    if (&d != &left && &d != right && sharesPlates(ctx, d, l, r))
                        f(d.portBase, dev[side(d)]->portBase);
        };
        const auto z = [&](int a, int b) {
            const double* row = &ctx.Z[static_cast<size_t>(a) * ctx.K];
            double sum = row[b];
            further([&](int port, int lead) { sum += lead == b ? row[port] : 0.; });
            return sum;
        };
        DerkDPlate law[2];
        double scale[2]{}, width[2]{}, drive[2], plate[2];
        for (int t = 0; t < tubes; ++t) {
            const int o = dev[t]->portBase;
            const auto& model = ctx.pentodes[dev[t]->compIndex];
            drive[t] = v[o] + z(o, l) * i[l] + (right ? z(o, r) * i[r] : 0.);
            plate[t] = v[o] > 0. ? v[o] : 1.;
            if (model.modelKind == PentodeModelKind::Koren) {
                width[t] = model.koren.kvb;
                scale[t] = model.koren.eval(v[o + 1], v[o + 2], width[t]).ip / std::atan(1.);
                law[t] = {1., 0., 0., 0.};
            } else if (const double cold[] = {-1., v[o + 1], v[o + 2]}; !law[t].at(model, cold, 0.))
                return;
        }
        const int rounds = width[0] > 0. || width[1] > 0. ? 5 : 1;
        for (int round = 0; round < rounds; ++round) {
            for (int t = 0; t < tubes; ++t)
                if (scale[t] > 0.)
                    law[t] = DerkDPlate::through(scale[t], width[t], std::max(plate[t], .05));
            const double before[] = {plate[0], plate[1]};
            if (!right)
                plate[0] = law[0].isolatedVoltage(drive[0], z(l, l));
            else if (!solvePentodePlatePair(law[0], law[1], drive[0], drive[1], z(l, l), z(r, r), z(l, r), plate[0], plate[1]))
                return;
            if (std::abs(plate[0] - before[0]) < 1e-2 && (!right || std::abs(plate[1] - before[1]) < 1e-2))
                break;
        }
        for (int t = 0; t < tubes; ++t)
            v[dev[t]->portBase] = plate[t], i[dev[t]->portBase] = law[t].current(plate[t]);
        further([&](int port, int lead) { v[port] = v[lead], i[port] = i[lead]; });
    }

    static void advanceCurrents(NewtonContext& ctx) noexcept {
        addTangent(ctx, ctx.ii.data());
        for (const auto& dev : ctx.rootDevices)
            if (dev.kind == DeviceKind::Pentode && dev.compIndex < std::size(ctx.gridExtra))
                ctx.ii[dev.portBase + 1] += ctx.gridExtra[dev.compIndex];
    }

    static void projectCurrents(NewtonContext& ctx) noexcept {
        residualInto(ctx, ctx.vOc, ctx.vOc, ctx.Z, ctx.ii, ctx.F);
        for (int r = 0; r < ctx.K; ++r)
            ctx.vv[r] = ctx.vOc[r] - ctx.F[r];
    }

    /// One pass of `solveRootsNewton`, with or without the extrapolated seed.
    static inline bool solveRootsNewtonPass(NewtonContext& ctx, int maxIter, double tol,
                                           bool usePrediction, bool useCurrentSeed = false,
                                           bool allowExtraBacktracking = true) noexcept {
        if (ctx.remaining < 0) return false;
        bool usedExtraBacktracking = false;
        using clk = std::chrono::steady_clock;
        const auto tick = [&] { return ctx.profileOn ? clk::now() : clk::time_point{}; };
        clk::time_point tPhase = tick();
        const auto tock = [&](double& acc) {
            if (ctx.profileOn)
                acc += std::chrono::duration<double>(clk::now() - tPhase).count();
        };


        const double* LIVEWDF_RESTRICT vPrev = ctx.vvPrev.data();
        const double* LIVEWDF_RESTRICT vPrev2 = ctx.vvPrev2.data();
        double* LIVEWDF_RESTRICT vCur = ctx.vv.data();
        const double* LIVEWDF_RESTRICT pUp = ctx.predUp.data();
        const double* LIVEWDF_RESTRICT pDown = ctx.predDown.data();

        if (!useCurrentSeed) {
            if (!usePrediction) {
                std::memcpy(vCur, vPrev, static_cast<size_t>(ctx.K) * sizeof(double));
            } else {
                for (int r = 0; r < ctx.K; ++r) {
                    vCur[r] = predict(vPrev[r], vPrev2[r], pDown[r], pUp[r]);
                }
            }
        }

        if (!(ctx.raw & (NewtonContext::NoJunctionLimit | NewtonContext::LoadLine))) {
            for (const auto& gl : ctx.gridJunctionLimiters) {
                const int r = gl.port;
                bool limited = false;
                ctx.vv[static_cast<size_t>(r)] =
                    gl.limitGrid(ctx.vvPrev[static_cast<size_t>(r)],
                                 ctx.vv[static_cast<size_t>(r)], limited);
            }
        }
        if (ctx.prof)
            tock(ctx.prof->predict);

        const RootDevice* platePair = ctx.raw & NewtonContext::NoPlates ? nullptr : coupledPentodes(ctx);
        bool curValid = false;
        bool reached = false;
        const bool poweredPreview = ctx.powerTubes && !ctx.staticMode;
        ctx.bestFn = std::numeric_limits<double>::infinity();
        double base = 0.0;
        bool cut = false;
        // At the bound: of the solutions of the network met on the way, the one nearest to a point on every device's law. The
        // next sample continues from the point with the smallest residual.
        const bool linear = ctx.raw & NewtonContext::KeepBest && ctx.goOn[0];
        double nearest = std::numeric_limits<double>::infinity();
        const auto keepLinear = [&] {
            if (newtonStep(ctx, [] {}) && maxAbs(ctx.dv, ctx.K) < ctx.bestFn)
                advanceCurrents(ctx);
            else if (std::isfinite(ctx.bestFn))
                ctx.ii = ctx.bestI;
            else
                return;
            if (!std::isfinite(nearest))
                (*ctx.goOn[1])[0] = NAN;  // nothing to go on from
            projectCurrents(ctx);
            cut = true;
        };
        double recent[2]{}, lastStep[64], back[2][64], moved[128];
        Sharpness sharp;
        bool crossed = false;  ///< `moved` holds a step
        const bool mixes = ctx.raw & (NewtonContext::Mix | NewtonContext::MixThree) && ctx.K <= static_cast<int>(std::size(lastStep));
        const bool soften = ctx.raw & NewtonContext::Sharpen && ctx.K <= static_cast<int>(std::size(moved));
        int swaps = 0;
        bool mixed = false;
        OpAmpPieces pieces, held;
        pieces.on = ctx.raw & NewtonContext::Rails;
        pieces.sharpen = ctx.raw & NewtonContext::SharpRails;
        const auto all = [&](auto&& f) {
            for (const auto& dev : ctx.rootDevices)
                f(dev);
        };
        for (int it = 0, extra = 0; it < maxIter + extra && !(it > 0 && ctx.spent()); ++it) {
            ++ctx.newtonIters;
            const auto evaluate = [&] {
                tPhase = tick();
                if (pieces.on) {
                    pieces.choose(ctx, all, ctx.vv.data(), 0, true);
                    pieces.stand(ctx, all);
                    pieces.start(ctx, all, ctx.vv.data(), ctx.ii.data());
                }
                currentsInto(ctx, ctx.vv, ctx.ii, ctx.J);
                if (pieces.on)
                    pieces.apply(ctx, all, ctx.vv.data(), ctx.ii.data(), ctx.J.data());
                residualInto(ctx, ctx.vv, ctx.vOc, ctx.Z, ctx.ii, ctx.F);
                base = maxAbs(ctx.F, ctx.K);
                if (ctx.prof)
                    tock(ctx.prof->device);
                curValid = true;
            };
            if (it == 0 && ctx.keptStart && !pieces.on) {
                residualInto(ctx, ctx.vv, ctx.vOc, ctx.Z, ctx.ii, ctx.F);
                base = maxAbs(ctx.F, ctx.K);
                curValid = true;
            }
            if (!curValid)
                evaluate();
            if ((!linear || it == 0) && base < ctx.bestFn) {
                ctx.bestFn = base;
                ctx.bestV = ctx.vv;
                ctx.bestI = ctx.ii;
                if (linear)
                    nearest = base, *ctx.goOn[0] = ctx.vv, *ctx.goOn[1] = ctx.ii;
            }
            // An iterate inside the loose Preview tolerance still carries an error that jumps from sample to
            // sample. Land it with the Newton step its own residual and Jacobian define instead.
            const bool landing = poweredPreview && base < tol && base >= ctx.modeTol;
            if (base < tol && !landing) {
                reached = true;
                break;
            }

            if (ctx.remaining-- <= 0) {
                if (linear)
                    keepLinear();
                break;
            }
            const double firstBase = base;
            tPhase = tick();
            const bool solved = newtonStep(ctx, [&] {
                if (ctx.prof)
                    tock(ctx.prof->jacobian);
                tPhase = tick();
            });
            if (ctx.prof)
                tock(ctx.prof->lu);
            if (!solved) {
                if (ctx.tangentEnd && !(ctx.raw & NewtonContext::KeepBest))
                    projectCurrents(ctx);
                break;
            }

            const bool last = ctx.tangentEnd && ctx.remaining == 0 && !(ctx.raw & (NewtonContext::LawEnd | NewtonContext::KeepBest));
            const int raw = last && ctx.raw & NewtonContext::FullLastStep ? ~0 : ctx.raw;
            // Josephy's Newton: settle the clamps against the tangents before any junction leaves them.
            if (pieces.on && pieces.stage == OpAmpPieces::kSharp && (!last || ctx.freeChanges > 0) && swaps < OpAmpPieces::kSwaps) {
                for (int r = 0; r < ctx.K; ++r)
                    ctx.vt[r] = ctx.vv[r] + ctx.dv[r];
                pieces.choose(ctx, all, ctx.vt.data(), it);
                if (pieces.moved) {
                    ++swaps;
                    pieces.stand(ctx, all);
                    if (ctx.freeChanges > 0)
                        --ctx.freeChanges, ++ctx.remaining, --it;
                    pieces.swap(ctx, all, ctx.vv.data(), ctx.ii.data(), ctx.J.data());
                    residualInto(ctx, ctx.vv, ctx.vOc, ctx.Z, ctx.ii, ctx.F);
                    continue;
                }
            }
            swaps = 0;
            double scale = 1.0;
            const double* LIVEWDF_RESTRICT dvData = ctx.dv.data();
            const double* LIVEWDF_RESTRICT sUp = ctx.stepUp.data();
            const double* LIVEWDF_RESTRICT sDown = ctx.stepDown.data();
            for (int r = 0; !(raw & NewtonContext::NoStepLimit) && r < ctx.K; ++r) {
                const double d = dvData[r];
                const double lim = (d >= 0.0) ? sUp[r] : sDown[r];
                const double mag = std::abs(d);
                if (mag * scale > lim)
                    scale = lim / mag;
            }
            if (scale < 1.0) {
                ++ctx.limitHits;
                for (int r = 0; r < ctx.K; ++r)
                    ctx.dv[static_cast<size_t>(r)] *= scale;
            }
            ctx.note(3, base, scale, ctx.vv.data(), ctx.K);
            if (ctx.trace && it < 16)
                ctx.trace[3 * it] = base, ctx.trace[3 * it + 1] = scale, ctx.trace[3 * it + 2] = maxAbs(ctx.dv, ctx.K);
            // A landing step over 10 mV crosses a tube's knee, where the linear currents land volts off: iterate instead.
            if (landing && std::ranges::all_of(ctx.dv, [](double d) { return std::abs(d) <= 1e-2; })) {
                advanceCurrents(ctx);
                for (int r = 0; r < ctx.K; ++r)
                    ctx.vv[static_cast<size_t>(r)] += ctx.dv[static_cast<size_t>(r)];
                reached = true;
                break;
            }

            if (soften && crossed && !last) {
                double ahead[std::size(moved)];
                driveMove(ctx, ahead, [&](int r) { return ctx.dv[r]; }, [&](int r, const RootDevice& dev) {
                    double di = 0.;
                    for (int c = dev.portBase; c < dev.portBase + dev.numPorts; ++c)
                        di += ctx.J[static_cast<size_t>(r) * ctx.K + c] * ctx.dv[c];
                    return di;
                });
                if (const double keep = Sharpness::cut(ahead, moved, ctx.K); keep < 1.) {
                    for (double& d : ctx.dv)
                        d *= keep;
                    for (double& extra : ctx.gridExtra)
                        extra *= keep;
                }
            }

            double stepSize = 1.0;
            tPhase = tick();
            bool stepHasJ = false, offered = false;
            double ftNorm = 0.0;
            // Near a hard op-amp rail the fourth trial can still worsen the
            // full residual. A few more backtracks avoid a discarded sample in
            // Preview. Fast and Accurate always retry a failed pass, which gets
            // past the rail in a few steps; there they only creep along it.
            // Directly coupled stages can switch each other round a cycle of any length: past the second step the residual has to fall.
            const bool descend = ctx.raw & NewtonContext::Descent && it >= 2;
            const int maxTrials = descend ? 8 : raw & NewtonContext::NoLineSearch ? 1 : allowExtraBacktracking && !ctx.opAmps.empty() ? ctx.policy.railBacktracks : 4;
            int h = 0;
            for (; h < maxTrials; ++h) {
                ++ctx.lineTrials;
                for (int r = 0; r < ctx.K; ++r)
                    ctx.vt[static_cast<size_t>(r)] = ctx.vv[static_cast<size_t>(r)] + stepSize * ctx.dv[static_cast<size_t>(r)];

                // `vt` from the full step to every device's own answer there; asked again, the clamps choose from where they were.
                const auto settle = [&] {
                    if (pieces.on) {
                        if (h > 0 || mixed)
                            pieces = held;
                        else if (raw & (NewtonContext::Mix | NewtonContext::Descent))
                            held = pieces;
                        const auto place = [&](bool inOrder) {
                            pieces.place(ctx, all, it, ctx.vv.data(), ctx.dv.data(), ctx.ii.data(), ctx.J.data(), ctx.vt.data(),
                                         [&](int port, double a, double b) { draw(ctx, port, a, b); }, [&](int row) { return drop(ctx, row); }, inOrder);
                        };
                        const auto miss = [&] {
                            currentsOnlyInto(ctx, ctx.vt, ctx.iv);
                            pieces.apply(ctx, all, ctx.vt.data(), ctx.iv.data(), ctx.Jt.data());
                            residualInto(ctx, ctx.vt, ctx.vOc, ctx.Z, ctx.iv, ctx.ft);
                            return maxAbs(ctx.ft, ctx.K);
                        };
                        OpAmpPieces before;
                        double full[128], best[128];
                        const bool orders = ctx.bjts.size() > 1 && ctx.K <= 128;
                        if (orders)
                            before = pieces, std::copy_n(ctx.vt.data(), ctx.K, full);
                        place(false);
                        if (pieces.reordered && orders && ctx.placing > 0) {
                            const OpAmpPieces after = pieces;
                            const double furthestFirst = miss();
                            std::copy_n(ctx.vt.data(), ctx.K, best);
                            std::copy_n(full, ctx.K, ctx.vt.data());
                            pieces = before;
                            place(true);
                            if (!(miss() < furthestFirst))
                                pieces = after, std::copy_n(best, ctx.K, ctx.vt.data());
                        }
                    }
                    if (ctx.raw & NewtonContext::LoadLine && !(smoothLaws() & WideJoins))
                        devicesOnLoadLines(ctx, ctx.vt.data(), ctx.iv.data());
                };
                // Its own current only pulls a screen down from its supply, which the other currents can raise; an averaged
                // slope can throw it past either end.
                if (soften)
                    for (const auto& dev : ctx.rootDevices)
                        if (const size_t sc = dev.portBase + 2; dev.kind == DeviceKind::Pentode)
                            ctx.vt[sc] = std::clamp(ctx.vt[sc], 0., std::max({ctx.vOc[sc], ctx.vv[sc] + ctx.Z[sc * (ctx.K + 1)] * ctx.ii[sc] - ctx.F[sc], 0.}));
                const bool again = std::exchange(mixed, false);
                settle();
                if (!pieces.on && !(raw & (NewtonContext::NoJunctionLimit | NewtonContext::LoadLine))) {
                    ctx.limitHits += limitDiodePorts(ctx, ctx.vt.data(), ctx.vv.data());
                    ctx.limitHits += limitBjtJunctions(ctx, ctx.vt.data(), ctx.vv.data());
                }
                if (ctx.raw & NewtonContext::LoadLine && !(smoothLaws() & WideJoins)) {
                    // A step that undoes the last one is a cycle between two active sets: take Anderson's depth one mix
                    // (Walker and Ni 2011), the midpoint of a pure two-cycle.
                    double dot = 0., now = 0., was = 0.;
                    for (int r = 0; mixes && it > 0 && r < ctx.K; ++r) {
                        const double d = ctx.vt[r] - ctx.vv[r];
                        dot += d * lastStep[r], now += d * d, was += lastStep[r] * lastStep[r];
                    }
                    if (mixes && ctx.raw & NewtonContext::Mix && !descend && !(again && ctx.raw & NewtonContext::NoRemix) && dot < -.5 * std::sqrt(now * was) && now > .25 * was) {
                        mixed = true;  // never twice in a row: that shrinks onto a knee that is no root
                        ++ctx.limitHits;
                        const double keep = (was - dot) / (now - 2. * dot + was);
                        for (int r = 0; r < ctx.K; ++r)
                            ctx.vt[r] = ctx.vv[r] + (ctx.dv[r] *= keep);
                        for (double& extra : ctx.gridExtra)
                            extra *= keep;
                        settle();
                    }
                    // A step back to the third last iterate is a cycle of three: go on from its centre.
                    if (mixes && ctx.raw & NewtonContext::MixThree && !descend && it >= 2 && !mixed) {
                        double miss = 0., step = 0.;
                        for (int r = 0; r < ctx.K; ++r)
                            miss += (ctx.vt[r] - back[1][r]) * (ctx.vt[r] - back[1][r]), step += (ctx.vt[r] - ctx.vv[r]) * (ctx.vt[r] - ctx.vv[r]);
                        if (miss < .01 * step) {
                            mixed = true;
                            ++ctx.limitHits;
                            std::ranges::fill(ctx.gridExtra, 0.);
                            for (int r = 0; r < ctx.K; ++r)
                                ctx.vt[r] = ctx.vv[r] + (ctx.dv[r] = (back[0][r] + back[1][r] - 2. * ctx.vv[r]) / 3.);
                            settle();
                        }
                    }
                    if (auto* net = last || (it != 0 && it != 3) ? nullptr : ctx.rescue; net && ((it == net->after && base >= net->least) || net->log.cost)) {
                        for (int r = 0; r < ctx.K; ++r)
                            net->F[r] = ctx.vv[r] + ctx.dv[r];
                        tangentCurrents(ctx, net->i.data());
                        tubeDrives(ctx, net->F.data(), net->i.data(), net->v.data());
                        if (net->log.cost)
                            net->stand(it != 0, ctx.vv.data(), ctx.F.data(), ctx.dv.data(), net->v.data());
                        offered = it == net->after && base >= net->least && net->propose(ctx.vv.data(), ctx.F.data(), ctx.dv.data(), ctx.Z.data(), ctx.K);
                        if (offered) {
                            std::fill_n(net->i.data(), ctx.K, 0.);
                            for (int r = 0; r < ctx.K; ++r)
                                if (std::find(net->row.begin(), net->row.end(), r) == net->row.end())
                                    net->v[r] = ctx.vt[r];
                            tubesOnLoadLines(ctx, net->v.data(), net->i.data());
                            if (!net->compares())
                                ctx.vt.swap(net->v), ++net->used, net->took = true;
                        }
                    }
                    for (int r = 0; mixes && r < ctx.K; ++r)
                        lastStep[r] = ctx.vt[r] - ctx.vv[r];
                }
                if (h == 0) {
                    currentsInto(ctx, ctx.vt, ctx.iv, ctx.Jt);
                    stepHasJ = true;
                } else {
                    currentsOnlyInto(ctx, ctx.vt, ctx.iv);
                    stepHasJ = false;
                }
                if (pieces.on)
                    pieces.apply(ctx, all, ctx.vt.data(), ctx.iv.data(), ctx.Jt.data());
                residualInto(ctx, ctx.vt, ctx.vOc, ctx.Z, ctx.iv, ctx.ft);
                ftNorm = std::max(maxAbs(ctx.ft, ctx.K), pieces.pending ? 1.0 : 0.0);
                if (offered && ctx.rescue->compares()) {
                    auto& net = *ctx.rescue;
                    currentsInto(ctx, net.v, net.i, net.J);
                    residualInto(ctx, net.v, ctx.vOc, ctx.Z, net.i, net.F);
                    if (const double norm = maxAbs(net.F, ctx.K); norm < net.slack() * ftNorm) {
                        ctx.vt.swap(net.v), ctx.iv.swap(net.i), ctx.Jt.swap(net.J), ctx.ft.swap(net.F);
                        ftNorm = norm;
                        ++net.used, net.took = true;
                        for (int r = 0; mixes && r < ctx.K; ++r)
                            lastStep[r] = ctx.vt[r] - ctx.vv[r];
                    }
                }
                if (platePair && !(raw & (NewtonContext::NoPlates | NewtonContext::LoadLine)) && (ftNorm >= base || h > 0))
                    ftNorm = projectPentodePlates(ctx, platePair, ctx.vt, ctx.iv, stepHasJ ? &ctx.Jt : nullptr, ctx.ft, ftNorm);
                // Nonmonotone search (Grippo, Lampariello, Lucidi 1986): a step may rise above the last residual but has to
                // stay clearly below the worst of the last three, which a two-cycle across a kink does not.
                const bool enough = ctx.raw & NewtonContext::Nonmonotone
                    ? ftNorm <= .8 * std::max({firstBase, recent[0], recent[1]}) : ftNorm <= base;
                if (enough || h + 1 == maxTrials || ctx.spent())
                    break;
                if (descend) {
                    for (double& d : ctx.dv)
                        d *= .5;
                    for (double& extra : ctx.gridExtra)
                        extra *= .5;
                } else
                    stepSize = clampAwareStep(ctx, stepSize);
            }
            usedExtraBacktracking |= h >= 4;
            if (ctx.prof)
                tock(ctx.prof->linesearch);

            if (last && !(ftNorm < tol)) {
                // Commit the last tangent at the actual trial displacement, including any limiting. Held pieces take the
                // nearest of the whole step's tangent, the placed laws and the iterates before.
                double off = 0.;
                for (int r = 0; r < ctx.K; ++r)
                    off = std::max(off, std::abs(ctx.vv[r] + ctx.dv[r] - ctx.vt[r]));
                const bool lines = ctx.raw & NewtonContext::LoadLine && !(smoothLaws() & WideJoins) &&
                                   (!pieces.on || std::ranges::any_of(ctx.rootDevices, [](const RootDevice& dev) { return dev.kind == DeviceKind::Triode || dev.kind == DeviceKind::Pentode; }));
                for (int r = 0; r < ctx.K; ++r)
                    if (lines)
                        ctx.vt[r] = ctx.vv[r] + ctx.dv[r];
                    else if (!pieces.on)
                        ctx.dv[r] = ctx.vt[r] - ctx.vv[r];
                if (lines)
                    devicesOnLoadLines(ctx, ctx.vt.data(), ctx.iv.data()), ctx.ii.swap(ctx.iv);
                else if (pieces.on && ctx.bestFn < std::min(off, ftNorm))
                    ctx.ii = ctx.bestI;
                else if (pieces.on && !(off <= ftNorm))
                    ctx.ii.swap(ctx.iv);
                else
                    advanceCurrents(ctx);
                projectCurrents(ctx);
                ctx.remaining = -1;
                base = pieces.on ? std::max(tol, std::min({off, ftNorm, ctx.bestFn})) : ftNorm;
                break;
            }

            if (soften && !(ftNorm > Sharpness::kStuck * firstBase))
                crossed = false, sharp.gentle = 0.;
            else if (soften && !(ftNorm < tol)) {
                double now[std::size(moved)];
                driveMove(ctx, now, [&](int r) { return ctx.vt[r] - ctx.vv[r]; }, [&](int r, const RootDevice&) { return ctx.iv[r] - ctx.ii[r]; });
                if (!std::exchange(crossed, true))
                    std::copy_n(now, ctx.K, moved);
                else if (sharp.update(now, moved, ctx.K, ftNorm, firstBase) && stepHasJ && ctx.remaining > 0) {  // a cut commits the sharp tangents
                    ++ctx.softened;
                    secantSlopes(ctx, sharp);
                }
            }

            if (pieces.on)
                pieces.stand(ctx, all);
            if (!(ftNorm < tol) && pickRegions(ctx, ctx.vv.data(), ctx.ii.data(), ctx.vt.data(), ctx.iv.data(), stepHasJ ? ctx.Jt.data() : nullptr)) {
                residualInto(ctx, ctx.vt, ctx.vOc, ctx.Z, ctx.iv, ctx.ft);
                ftNorm = std::max(maxAbs(ctx.ft, ctx.K), pieces.pending ? 1. : 0.);
            }
            if (ctx.factors && ctx.factors->reused && ftNorm > .5 * firstBase)
                ctx.factors->held = false;
            recent[1] = std::exchange(recent[0], firstBase);
            if (linear && !(ftNorm < tol)) {
                if (ftNorm < nearest)
                    nearest = ftNorm, *ctx.goOn[0] = ctx.vt, *ctx.goOn[1] = ctx.iv;
                double off = 0.;  // the linearised solution from the point the laws moved it to; `ftNorm` is theirs from the network
                for (int r = 0; r < ctx.K; ++r)
                    off = std::max(off, std::abs(ctx.vv[r] + ctx.dv[r] - ctx.vt[r]));
                if (std::isfinite(off) && off <= ftNorm && off < ctx.bestFn) {
                    ctx.bestFn = off;
                    ctx.bestI = ctx.ii;
                    ctx.bestI.swap(ctx.ii);
                    advanceCurrents(ctx);
                    ctx.bestI.swap(ctx.ii);
                } else if (ftNorm < ctx.bestFn)
                    ctx.bestFn = ftNorm, ctx.bestI = ctx.iv;
            }
            if (ctx.freeChanges > 0 && ctx.remaining >= 0 && !(ftNorm < tol) &&
                std::ranges::any_of(ctx.rootDevices, [&](const RootDevice& dev) { return region(ctx, dev, ctx.vv.data(), ctx.ii.data()) != region(ctx, dev, ctx.vt.data(), ctx.iv.data()); }))
                --ctx.freeChanges, ++ctx.remaining, ++extra;
            double maxDelta = 0.0, maxV = 0.0;
            for (int r = 0; r < ctx.K; ++r) {
                const size_t rs = static_cast<size_t>(r);
                maxDelta = std::max(maxDelta, std::abs(ctx.vt[rs] - ctx.vv[rs]));
                if (mixes && ctx.raw & NewtonContext::MixThree)
                    back[1][r] = std::exchange(back[0][r], ctx.vv[rs]);
                ctx.vv[rs] = ctx.vt[rs];
                maxV = std::max(maxV, std::abs(ctx.vv[rs]));
            }

            ctx.ii.swap(ctx.iv);
            if (stepHasJ)
                ctx.J.swap(ctx.Jt);
            ctx.F.swap(ctx.ft);
            curValid = stepHasJ;
            base = ftNorm;
            if (!linear && base < ctx.bestFn) {
                ctx.bestFn = base;
                ctx.bestV = ctx.vv;
                ctx.bestI = ctx.ii;
            }

            if (base < tol && !(poweredPreview && base >= ctx.modeTol)) {
                reached = true;
                break;
            }
            // Preview with no root partition: keep a full first step that cut the residual a
            // hundredfold, a second joint step costs a whole LU for polish only.
            if (ctx.acceptFirstStep && it == 0 && h == 0 && scale == 1.0 && base <= 0.01 * firstBase && base < 100.0 * tol) {
                reached = true;
                break;
            }
            // SPICE-style per-node test: a step that no longer halves the residual may leave each row at its own rounding.
            if (curValid && !pieces.pending && base >= tol && base > 0.5 * firstBase && rowsAtFloor(ctx, tol)) {
                reached = true;
                break;
            }
            if (it > 0 && maxDelta < 1e-13 * std::max(1.0, maxV)) {
                // A stalled step leaves only rounding, which a high-gain law such as an
                // op-amp's open loop amplifies past tol; whether that rounding lands under
                // tol must not decide a reject, it differs between compilers. A backtracked
                // trial kept the last iterate's Jacobian, the floor needs this one's; Preview
                // keeps its own retry rule.
                if (!curValid && !ctx.policy.skipIdenticalRetry) {
                    currentsInto(ctx, ctx.vv, ctx.ii, ctx.J);
                    curValid = true;
                }
                reached = curValid && base < roundingFloor(ctx);
                // A full step that still cut the residual tenfold is converging: near a kilovolt its last digits
                // sit under this step test.
                if (reached || (!ctx.tangentEnd && !(base < 0.1 * firstBase)))
                    break;
            }
        }

        if (!curValid) {
            tPhase = tick();
            currentsInto(ctx, ctx.vv, ctx.ii, ctx.J);
            residualInto(ctx, ctx.vv, ctx.vOc, ctx.Z, ctx.ii, ctx.F);
            if (ctx.prof)
                tock(ctx.prof->device);
            curValid = true;
            base = maxAbs(ctx.F, ctx.K);
        }
        if (!linear && base < ctx.bestFn) {
            ctx.bestFn = base;
            ctx.bestV = ctx.vv;
            ctx.bestI = ctx.ii;
        }
        if (linear && !reached && !cut && !(base < tol))
            keepLinear();

        bool kept_best = false;
        const double finalFn = base;
        if (!reached && !linear && ctx.keepBestOn && ctx.bestFn < finalFn) {
            ctx.vv = ctx.bestV;
            ctx.ii = ctx.bestI;
            kept_best = true;
        }
        ctx.keptBest = (kept_best && !cut) || (linear && !reached && !cut && !(finalFn < tol));
        ctx.lastResidual = kept_best || (linear && !reached && !(finalFn < tol)) ? ctx.bestFn : finalFn;
        ctx.lastConverged = reached || ((kept_best ? ctx.bestFn : finalFn) < tol);
        return usedExtraBacktracking;
    }

    static constexpr int kPairOuterRows = 8, kPairMostRows = 24;

    /// The pair `coupledPentodes` found, where solvePairPass can eliminate it: both laws quadric (Ip = E P(vp),
    /// Is = E S(vp)); inside the pair plates couple only to plates, grids to nothing (they solve first) and screens only
    /// to screens with a mutual >= 0 (a tube cut off stays off); every other device a triode with its grid row.
    static const RootDevice* eliminablePair(const NewtonContext& ctx, size_t rows = kPairOuterRows) noexcept {
        const RootDevice* pair = gPairSolve.load(std::memory_order_relaxed) && !ctx.frozen ? coupledPentodes(ctx) : nullptr;
        if (!pair || 2 * (ctx.rootDevices.size() - 2) > rows)
            return nullptr;
        for (const auto& d : ctx.rootDevices)
            if (d.kind != DeviceKind::Pentode && !(d.kind == DeviceKind::Triode && d.numActiveRows == 2))
                return nullptr;
        for (const RootDevice* d : {pair, pair + 1}) {
            const auto& m = ctx.pentodes[d->compIndex];
            if (m.modelKind != PentodeModelKind::Reefman || !m.useReefman || !m.reefman.quadric)
                return nullptr;
        }
        const auto z = [&](int a, int b) {
            return ctx.Z[static_cast<size_t>(pair[a / 3].portBase + a % 3) * ctx.K + pair[b / 3].portBase + b % 3];
        };
        for (int a = 0; a < 6; ++a)
            for (int b = 0; b < 6; ++b)
                if ((a % 3 != b % 3 || (a % 3 == 1 && a != b)) && z(a, b) != 0.)
                    return nullptr;
        return z(2, 5) >= 0. && z(1, 1) > 0. && z(4, 4) > 0. ? pair : nullptr;
    }

    /// A pass with the pentode pair eliminated exactly at every iterate (PentodePairSolve): Newton on the triodes' rows
    /// only, whose Jacobian takes the pair's sensitivity, I + (Z_TT - Z_TP Y Z_PT) J_T with Y = J_P (I + Z_PP J_P)^-1.
    /// Grid limiter, four halvings and stop as solveRootsNewtonPass, but every powered stop lands and no per-row step limits:
    /// they cut the output stage's big swings, which the exact pair takes in one step, and cost the hard samples extra steps.
    /// The pair's own solve starts from the outer step's tangent at its last root; the first one's is at `root` with ii and J,
    /// where vv is the linearised start. A pair miss or `maxIter` steps without the stop
    /// leave vv, ii and J as they were.
    static bool solvePairPass(NewtonContext& ctx, const RootDevice* pair, int maxIter, double tol, const double* root) noexcept {
        constexpr int nMax = kPairMostRows;
        constexpr double innerStop = 1e-4;  // the inner solves stop on a step that moves a port less, its square is left
        const int K = ctx.K;
        const auto at = [K](int r, int c) { return static_cast<size_t>(r) * K + c; };
        int pT[nMax], pP[6], n = 0;
        for (const auto& d : ctx.rootDevices)
            if (d.kind == DeviceKind::Triode)
                pT[n++] = d.portBase, pT[n++] = d.portBase + 2;
        double Zpp[6][6], Zpt[6][nMax], Ztp[nMax][6], Ztt[nMax][nMax], vRoot[6], iRoot[6];
        for (int c = 0; c < 6; ++c)
            pP[c] = pair[c / 3].portBase + c % 3, vRoot[c] = root[pP[c]], iRoot[c] = ctx.ii[pP[c]];
        for (int a = 0; a < 6; ++a) {
            for (int b = 0; b < 6; ++b)
                Zpp[a][b] = ctx.Z[at(pP[a], pP[b])];
            for (int t = 0; t < n; ++t)
                Zpt[a][t] = ctx.Z[at(pP[a], pT[t])], Ztp[t][a] = ctx.Z[at(pT[t], pP[a])];
        }
        for (int a = 0; a < n; ++a)
            for (int b = 0; b < n; ++b)
                Ztt[a][b] = ctx.Z[at(pT[a], pT[b])];
        const ReefmanPentode* tubes[2] = {&ctx.pentodes[pair[0].compIndex].reefman, &ctx.pentodes[pair[1].compIndex].reefman};

        struct Iterate {
            double v[nMax], i[nMax], J[nMax][nMax], F[nMax], qP[6], vP[6], iP[6], JP[6][6]{}, norm;
            bool open = false;  ///< the pair's own solve ran into its bound
            PentodePairSolve::Warm warm;
        } first, second, third;
        const Iterate* go = nullptr;
        Iterate goOn;
        double startNorm = 0.;
        Iterate *cur = &first, *trial = &second, *best = cur;
        // The triodes' laws at x.v and the pair eliminated at their drive: x's residual.
        const auto evaluate = [&](Iterate& x, const PentodePairSolve::Warm& ahead) {
            for (int t = 0; t < n; ++t)
                ctx.vt[pT[t]] = x.v[t];
            for (const auto& d : ctx.rootDevices)
                if (d.kind == DeviceKind::Triode)
                    lawInto(ctx, d, ctx.vt.data(), ctx.iv.data(), ctx.Jt.data());
            for (int r = 0; r < n; ++r) {
                x.i[r] = ctx.iv[pT[r]];
                for (int c = 0; c < n; ++c)
                    x.J[r][c] = r / 2 == c / 2 ? ctx.Jt[at(pT[r], pT[c])] : 0.;
            }
            double* q = x.qP;
            for (int c = 0; c < 6; ++c) {
                q[c] = ctx.vOc[pP[c]];
                for (int t = 0; t < n; ++t)
                    q[c] -= Zpt[c][t] * x.i[t];
            }
            if (PentodePairSolve::eliminate(tubes, q, Zpp, ahead, x.warm, innerStop, x.vP, x.iP, x.JP, ctx.deviceEvals) ==
                    PentodePairSolve::Miss)
                return false;
            x.open = PentodePairSolve::unfinished;
            x.norm = 0.;
            for (int r = 0; r < n; ++r) {
                double f = x.v[r] - ctx.vOc[pT[r]];
                for (int t = 0; t < n; ++t)
                    f += Ztt[r][t] * x.i[t];
                for (int c = 0; c < 6; ++c)
                    f += Ztp[r][c] * x.iP[c];
                x.F[r] = f, x.norm = std::isnan(f) ? f : std::max(x.norm, std::abs(f));
            }
            return std::isfinite(x.norm);
        };
        // The pass's Jacobian at x, I + (Z_TT - Z_TP J_P W) J_T with W = (I + Z_PP J_P)^-1 Z_PT, the pair's response.
        double W[6 * nMax], M[nMax * nMax];
        const auto linearise = [&](const Iterate& x) {
            for (int c = 0; c < 6; ++c)
                std::copy(Zpt[c], Zpt[c] + n, W + c * n);
            if (!PentodePairSolve::sensitivity(Zpp, x.JP, W, n))
                return false;
            double V[6][nMax]{};
            for (int c = 0; c < 6; ++c)
                for (int e = c / 3 * 3; e < c / 3 * 3 + 3; ++e)
                    for (int t = 0; t < n; ++t)
                        V[c][t] += x.JP[c][e] * W[e * n + t];
            for (int r = 0; r < n; ++r) {
                double g[nMax];
                for (int t = 0; t < n; ++t) {
                    g[t] = Ztt[r][t];
                    for (int c = 0; c < 6; ++c)
                        g[t] -= Ztp[r][c] * V[c][t];
                }
                for (int t = 0; t < n; ++t) {
                    M[r * n + t] = r == t;
                    for (int u = t / 2 * 2; u < t / 2 * 2 + 2; ++u)
                        M[r * n + t] += g[u] * x.J[u][t];
                }
            }
            return true;
        };
        // The pair's warm start at ports `to`, its currents by the laws' tangent at `v`.
        const auto tangent = [&](const double* to, const double* v, const double* i, const auto& law) {
            double iTo[6];
            for (int c = 0; c < 6; ++c) {
                iTo[c] = i[c];
                for (int e = c / 3 * 3; e < c / 3 * 3 + 3; ++e)
                    iTo[c] += law(c, e) * (to[e] - v[e]);
            }
            return PentodePairSolve::warmAt(tubes, to, iTo);
        };
        const auto limitGrids = [&](double* v, const auto& from) {
            for (const auto& gl : ctx.gridJunctionLimiters)
                for (int t = ctx.raw & (NewtonContext::NoJunctionLimit | NewtonContext::LoadLine) ? n : 1; t < n; t += 2)
                    if (gl.port == pT[t]) {
                        bool hit = false;
                        v[t] = gl.limitGrid(from(t), v[t], hit);
                        ctx.gridLimitHits += hit;
                    }
        };

        for (int t = 0; t < n; ++t)
            cur->v[t] = ctx.vv[pT[t]];
        limitGrids(cur->v, [&](int t) { return ctx.vvPrev[pT[t]]; });
        cur->warm = PentodePairSolve::warmAt(tubes, vRoot, iRoot);
        double to[6];
        for (int c = 0; c < 6; ++c)
            to[c] = ctx.vv[pP[c]];
        if (!evaluate(*cur, tangent(to, vRoot, iRoot, [&](int r, int c) { return ctx.J[at(pP[r], pP[c])]; }))) {
            ctx.note(2, 0, 0, cur->v, n);
            return false;
        }
        startNorm = cur->norm;
        const bool poweredPreview = ctx.powerTubes && !ctx.staticMode, soften = ctx.raw & NewtonContext::Sharpen;
        bool reached = false, landed = true, crossed = false, ran = false;
        int steps = 0;
        Sharpness sharp;
        double moved[nMax + 6];
        // The drives' move, triodes then the pair, when the triode ports move by dv and their currents by di.
        const auto driveMoves = [&](double* out, const double* dv, const double* di) {
            for (int t = 0; t < n; ++t)
                out[t] = dv[t] + Ztt[t][t] * di[t];
            for (int c = 0; c < 6; ++c) {
                out[n + c] = 0.;
                for (int t = 0; t < n; ++t)
                    out[n + c] -= Zpt[c][t] * di[t];
            }
        };
        // The curve at x, reached from `from`, on the triodes; averaging the pair's response as well gained nothing.
        const auto secants = [&](Iterate& x, const Iterate& from) {
            for (int t = 0; t < n; t += 2) {
                const double z[2] = {Ztt[t][t], Ztt[t + 1][t + 1]}, di[2] = {x.i[t] - from.i[t], x.i[t + 1] - from.i[t + 1]};
                sharp.soften(&x.J[t][t], nMax, 2, z, di, moved + t);
            }
        };
        for (int extra = 0;; ++steps) {
            // Every powered stop lands: the pair's rows are exact, so the triode rows' residual is all that is left and the
            // output stage multiplies it; one linear step from inside the mode's stop takes it out.
            const bool closed = cur->norm < tol && !cur->open, landing = poweredPreview && closed;
            if ((reached = closed && !landing) || steps == maxIter + extra || (steps > 0 && ctx.spent()))
                break;
            if (ctx.remaining-- <= 0) {
                reached = ctx.tangentEnd;
                landed = false;
                if (!(ctx.raw & NewtonContext::KeepBest))
                    break;
                goOn = *cur, go = &goOn;
                if (!(cur->norm <= ctx.runaway * startNorm)) {
                    cur = best, ran = true;
                    break;
                }
            }
            ctx.note(1, steps, cur->norm, cur->v, n);
            double dv[nMax];
            for (int r = 0; r < n; ++r)
                dv[r] = -cur->F[r];
            if (!linearise(*cur) || !detail::solveData(M, dv, n))
                break;
            const auto small = [](double d) { return std::abs(d) <= 1e-2; };
            const bool last = ctx.tangentEnd && ctx.remaining == 0 && !(ctx.raw & (NewtonContext::LawEnd | NewtonContext::KeepBest));
            if (last || go || (landing && std::all_of(dv, dv + n, small))) {
                double dvP[6], jdv[nMax];
                for (int u = 0; u < n; ++u) {
                    jdv[u] = 0.;
                    for (int t = 0; t < n; ++t)
                        jdv[u] += cur->J[u][t] * dv[t];
                }
                for (int c = 0; c < 6; ++c) {
                    dvP[c] = 0.;
                    for (int u = 0; u < n; ++u)
                        dvP[c] -= W[c * n + u] * jdv[u];
                }
                // The pair moves by its sensitivity: over 10 mV on its ports too the landing crosses a knee.
                if (last || go || std::all_of(dvP, dvP + 6, small)) {
                    for (int c = 0; c < 6; ++c) {
                        cur->vP[c] += dvP[c];
                        for (int e = 0; e < 6; ++e)
                            cur->iP[c] += cur->JP[c][e] * dvP[e];
                    }
                    for (int t = 0; t < n; ++t)
                        cur->i[t] += jdv[t], cur->v[t] += dv[t];
                    int t = 0;
                    for (const auto& d : ctx.rootDevices)
                        if (last && ctx.raw & NewtonContext::LoadLine && d.kind == DeviceKind::Triode)
                            triodeOnLoadLine(ctx, d, cur->v[t], cur->v[t + 1], cur->i[t], cur->i[t + 1]), t += 2;
                    reached = true;
                    landed = landing && std::all_of(dv, dv + n, small) && std::all_of(dvP, dvP + 6, small);
                    if (!landed)
                        ctx.remaining = -1;
                    ++steps;
                    break;
                }
            }
            if (soften && crossed) {
                double ahead[nMax + 6], di[nMax];
                for (int t = 0; t < n; ++t)
                    di[t] = cur->J[t][t / 2 * 2] * dv[t / 2 * 2] + cur->J[t][t / 2 * 2 + 1] * dv[t / 2 * 2 + 1];
                driveMoves(ahead, dv, di);
                const double keep = Sharpness::cut(ahead, moved, n + 6);
                for (int t = 0; t < n; ++t)
                    dv[t] *= keep;
            }
            double s = 1.;
            // The triodes at x.v and the pair started where they send it.
            const auto place = [&](Iterate& x) {
                x.warm = cur->warm;
                for (int c = 0; c < 6; ++c) {
                    to[c] = cur->vP[c];
                    for (int u = 0; u < n; ++u)
                        for (int t = u / 2 * 2; t < u / 2 * 2 + 2; ++t)
                            to[c] -= W[c * n + u] * cur->J[u][t] * (x.v[t] - cur->v[t]);
                }
                return evaluate(x, tangent(to, cur->vP, cur->iP, [&](int r, int c) { return cur->JP[r][c]; }));
            };
            Iterate* offer = nullptr;
            for (int h = 0; h < (ctx.raw & NewtonContext::NoLineSearch ? 1 : 4) && !(h > 0 && ctx.spent()); ++h, s *= .5) {
                ++ctx.lineTrials;
                for (int t = 0; t < n; ++t)
                    trial->v[t] = cur->v[t] + s * dv[t];
                limitGrids(trial->v, [&](int t) { return cur->v[t]; });
                if (ctx.raw & NewtonContext::LoadLine) {
                    int t = 0;
                    for (const auto& d : ctx.rootDevices)
                        if (d.kind == DeviceKind::Triode) {
                            const auto tangent = [&](int r) { return cur->i[r] + s * (cur->J[r][t] * dv[t] + cur->J[r][t + 1] * dv[t + 1]); };
                            double ip = tangent(t), ig = tangent(t + 1);
                            triodeOnLoadLine(ctx, d, trial->v[t], trial->v[t + 1], ip, ig);
                            t += 2;
                        }
                    if (auto* net = ctx.rescue; net && steps == 0 && h == 0 && ((net->after == 0 && cur->norm >= net->least) || net->log.cost)) {
                        const auto put = [&](int port, double v, double f, double d, double i) {
                            net->at[port] = v, net->F[port] = f, net->step[port] = d, net->v[port] = v + d, net->i[port] = i;
                        };
                        for (int u = 0; u < n; ++u) {
                            const int o = u / 2 * 2;
                            put(pT[u], cur->v[u], cur->F[u], dv[u], cur->i[u] + cur->J[u][o] * dv[o] + cur->J[u][o + 1] * dv[o + 1]);
                        }
                        for (int c = 0; c < 6; ++c) {
                            double i = cur->iP[c];
                            const auto moves = [&](int e) {
                                double m = 0.;
                                for (int u = 0; u < n; ++u)
                                    m -= W[e * n + u] * (cur->J[u][u / 2 * 2] * dv[u / 2 * 2] + cur->J[u][u / 2 * 2 + 1] * dv[u / 2 * 2 + 1]);
                                return m;
                            };
                            for (int e = c / 3 * 3; e < c / 3 * 3 + 3; ++e)
                                i += cur->JP[c][e] * moves(e);
                            put(pP[c], cur->vP[c], 0., moves(c), i);
                        }
                        std::copy(net->v.begin(), net->v.end(), net->J.begin());
                        tubeDrives(ctx, net->J.data(), net->i.data(), net->v.data());
                        if (net->log.cost)
                            net->stand(0, net->at.data(), net->F.data(), net->step.data(), net->v.data());
                        if (net->after == 0 && cur->norm >= net->least && net->propose(net->at.data(), net->F.data(), net->step.data(), ctx.Z.data(), K)) {
                            Iterate& x = net->compares() ? third : *trial;
                            t = 0;
                            for (const auto& d : ctx.rootDevices)
                                if (d.kind == DeviceKind::Triode) {
                                    double ip = 0., ig = 0.;
                                    x.v[t] = net->v[pT[t]], x.v[t + 1] = net->v[pT[t + 1]];
                                    triodeOnLoadLine(ctx, d, x.v[t], x.v[t + 1], ip, ig);
                                    t += 2;
                                }
                            if (net->compares())
                                offer = &x;
                            else
                                ++net->used, net->took = true;
                        }
                    }
                }
                if (!place(*trial)) {
                    ctx.note(2, steps, h, trial->v, n);
                    return false;
                }
                if (Iterate* const x = std::exchange(offer, nullptr); x && place(*x) && x->norm < ctx.rescue->slack() * trial->norm) {
                    trial = x;
                    ++ctx.rescue->used, ctx.rescue->took = true;
                }
                if (trial->norm <= cur->norm || cur->open)
                    break;
            }
            if (soften && !(trial->norm > Sharpness::kStuck * cur->norm))
                crossed = false, sharp.gentle = 0.;
            else if (soften && !(trial->norm < tol)) {
                double now[nMax + 6], dvs[nMax], di[nMax];
                for (int t = 0; t < n; ++t)
                    dvs[t] = trial->v[t] - cur->v[t], di[t] = trial->i[t] - cur->i[t];
                driveMoves(now, dvs, di);
                if (!std::exchange(crossed, true))
                    std::copy_n(now, n + 6, moved);
                else if (sharp.update(now, moved, n + 6, trial->norm, cur->norm) && ctx.remaining > 0) {
                    ++ctx.softened;
                    secants(*trial, *cur);
                }
            }
            if (!(trial->norm < tol) && ctx.picks && !ctx.picks->ampsOnly) {
                bool again = false;
                for (int t = 0; t < n; t += 2) {
                    if (ctx.picks->holds(pT[t]))
                        continue;
                    const int from = tubeRegion(cur->v[t + 1], cur->i[t]), next = tubeRegion(trial->v[t + 1], trial->i[t]);
                    ctx.picks->stand(pT[t], from);
                    const int piece = ctx.picks->go(pT[t], from, next, ctx.remaining);
                    ctx.picks->stand(pT[t], piece);
                    again |= piece != next;
                }
                if (again && !place(*trial))
                    return false;
            }
            const auto changed = [&] {
                bool any = false;
                for (int t = 0; t < n; t += 2)
                    any |= !(ctx.picks && ctx.picks->holds(pT[t])) && tubeRegion(cur->v[t + 1], cur->i[t]) != tubeRegion(trial->v[t + 1], trial->i[t]);
                for (int c = 0; c < 6; c += 3)
                    any |= tubeRegion(cur->vP[c + 1], cur->iP[c]) != tubeRegion(trial->vP[c + 1], trial->iP[c]);
                return any;
            };
            if (ctx.freeChanges > 0 && ctx.remaining >= 0 && !(trial->norm < tol) && changed())
                --ctx.freeChanges, ++ctx.remaining, ++extra;
            cur = trial;
            if (cur->norm < best->norm)
                best = cur;
            for (Iterate* x : {&first, &second, &third})
                if (x != cur && x != best)
                    trial = x;
        }
        ctx.newtonIters += std::max(steps, 1);
        if (!reached)
            return false;

        for (int t = 0; t < n; ++t) {
            ctx.vv[pT[t]] = cur->v[t], ctx.ii[pT[t]] = cur->i[t];
            for (int u = t / 2 * 2; u < t / 2 * 2 + 2; ++u)
                ctx.J[at(pT[t], pT[u])] = cur->J[t][u];
        }
        for (int c = 0; c < 6; ++c) {
            ctx.vv[pP[c]] = cur->vP[c], ctx.ii[pP[c]] = cur->iP[c];
            for (int e = c / 3 * 3; e < c / 3 * 3 + 3; ++e)
                ctx.J[at(pP[c], pP[e])] = cur->JP[c][e];
        }
        // The ports no law reads carry no current: their rows are linear and land on their own solution.
        for (int r = 0; r < K; ++r)
            if (std::find(pT, pT + n, r) == pT + n && std::find(pP, pP + 6, r) == pP + 6) {
                ctx.vv[r] = ctx.vOc[r];
                for (int t = 0; t < n; ++t)
                    ctx.vv[r] -= ctx.Z[at(r, pT[t])] * cur->i[t];
                for (int c = 0; c < 6; ++c)
                    ctx.vv[r] -= ctx.Z[at(r, pP[c])] * cur->iP[c];
            }
        if (go && ctx.goOn[0]) {
            *ctx.goOn[0] = ctx.vv, *ctx.goOn[1] = ctx.ii;
            for (int t = 0; t < n; ++t)
                (*ctx.goOn[0])[pT[t]] = go->v[t], (*ctx.goOn[1])[pT[t]] = go->i[t];
            for (int c = 0; c < 6; ++c)
                (*ctx.goOn[0])[pP[c]] = go->vP[c], (*ctx.goOn[1])[pP[c]] = go->iP[c];
        }
        ctx.keptBest = ran;
        ctx.lastResidual = cur->norm;
        ctx.lastConverged = landed;
        return true;
    }

    /// Replace the pentode pair's tangent currents by its exact ones at the drive the other devices' currents leave it: a
    /// linear step across a grid line or cutoff loses the whole plate current, which the transformer then stores.
    static void exactPair(NewtonContext& ctx, const double* v, const double* i) noexcept {
        const RootDevice* pair = eliminablePair(ctx);
        if (!pair)
            return;
        double q[6], Zpp[6][6], v0[6], i0[6], vP[6], iP[6], JP[6][6]{};
        const auto port = [&](int c) { return pair[c / 3].portBase + c % 3; };
        for (int a = 0; a < 6; ++a) {
            const double* z = ctx.Z.data() + static_cast<size_t>(port(a)) * ctx.K;
            q[a] = ctx.vOc[port(a)], v0[a] = v[port(a)], i0[a] = i[port(a)];
            for (int c = 0; c < ctx.K; ++c)
                q[a] -= z[c] * ctx.ii[c];
            for (int b = 0; b < 6; ++b)
                Zpp[a][b] = z[port(b)], q[a] += z[port(b)] * ctx.ii[port(b)];
        }
        const ReefmanPentode* tubes[2] = {&ctx.pentodes[pair[0].compIndex].reefman, &ctx.pentodes[pair[1].compIndex].reefman};
        auto warm = PentodePairSolve::warmAt(tubes, v0, i0);
        if (PentodePairSolve::eliminate(tubes, q, Zpp, warm, warm, 1e-4, vP, iP, JP, ctx.deviceEvals) != PentodePairSolve::Miss)
            for (int c = 0; c < 6; ++c)
                ctx.ii[port(c)] = iP[c];
    }

    /// The plate domains `vv` and `ii` were solved in: read again from the drive, a cut state's could change under it.
    static void heldDomains(NewtonContext& ctx) noexcept {
        for (const auto& dev : ctx.rootDevices)
            if (dev.kind == DeviceKind::Triode) {
                const double v = ctx.vv[dev.portBase], i = ctx.ii[dev.portBase];
                const_cast<unsigned char&>(ctx.triodeDomainPin[dev.portBase]) = i > 0. && std::abs(v) < 1e-3 ? 1 : i == 0. && v < 0. ? 2 : 0;
            }
    }

    static bool pinDomains(NewtonContext& ctx, const BlockView& view) noexcept {
        return RootClosedForms::pinTriodeDomains(
            view, ctx.Z.data(), ctx.vOc.data(), ctx.ii.data(),
            const_cast<unsigned char*>(ctx.triodeDomainPin.data()), ctx.comp,
            ctx.rootDevices.data(), ctx.K);
    }

    /// The callers pin from the previous sample's currents before solving, so
    /// re-read the pin from the solved ones -- the in-sample test the closed
    /// form makes -- and solve again while a triode changed domain, at most
    /// `view.count` more times.
    static inline void resolveTriodeDomains(NewtonContext& ctx, int maxIter, double tol,
                                            const BlockView& view, const RootDevice* pair = nullptr) noexcept {
        for (int pass = 0; !(ctx.raw & NewtonContext::NoDomainResolve) && pass < view.count && !ctx.spent() &&
                           pinDomains(ctx, view);
             ++pass) {
            ctx.note(4, pass, 0);
            if (!(pair && solvePairPass(ctx, pair, maxIter, std::min(tol, ctx.modeTol), ctx.vv.data())))
                solveRootsNewtonPass(ctx, maxIter, tol, false, true);
        }
    }

    /// Multiport Newton for the device currents.
    static inline void solveRootsNewton(NewtonContext& ctx, int maxIter, double tol,
                                        const BlockView& view, std::vector<double>& vvPrev,
                                        std::vector<double>& vvPrev2, int keptSteps = 0,
                                        bool fresh = false) noexcept {
        pinDomains(ctx, view);
        // Preview: the pass starts from the linearised start and gets `keptSteps` steps. A miss runs the passes below
        // unchanged (they reseed vv and re-read the laws), so this start can cost a sample some work but never its
        // convergence. The pass's first step is the sample's second, so it is not kept on a hundredfold cut. It runs
        // to the mode's own stop: landing linearly from just inside the powered stop leaves a knee in the answer.
        // An eliminable pentode pair takes solvePairPass instead, which lands with the pair's own sensitivity.
        const bool started = keptSteps > 0 && ((ctx.tangentEnd && fresh) || linearisedStart(ctx));
        const RootDevice* pair = started ? eliminablePair(ctx) : nullptr;
        if (started && ctx.raw & NewtonContext::LoadLine && !(ctx.tangentEnd && fresh))
            devicesOnLoadLines(ctx, ctx.vv.data(), ctx.iv.data());
        pair = pair && solvePairPass(ctx, pair, keptSteps, std::min(tol, ctx.modeTol), vvPrev.data()) ? pair : nullptr;
        if (started && !pair) {
            const bool firstStep = std::exchange(ctx.acceptFirstStep, false);
            solveRootsNewtonPass(ctx, keptSteps, std::min(tol, ctx.modeTol), false, true);
            ctx.acceptFirstStep = firstStep;
        }
        const bool once = ctx.raw & NewtonContext::NoRestart;
        const bool usedExtra = (!started || (!ctx.lastConverged && !once)) && solveRootsNewtonPass(ctx, maxIter, tol, true);
        // A failed deeply damped search can stall near a switching boundary.
        // With the usual four trials, the retry takes a different path even from the same voltage.
        if (!once && !ctx.lastConverged && !ctx.spent() && (usedExtra || !ctx.policy.skipIdenticalRetry || predictionChangesSeed(ctx)))
            solveRootsNewtonPass(ctx, maxIter, tol, false, false, !usedExtra);
        resolveTriodeDomains(ctx, maxIter, tol, view, pair);
        vvPrev2 = vvPrev;
        vvPrev = ctx.vv;
    }

    /// Multiport Newton seeded from the block solve's result.
    static inline void solveRootsNewtonSeeded(NewtonContext& ctx, int maxIter, double tol,
                                              const BlockView& view, std::vector<double>& vvPrev,
                                              std::vector<double>& vvPrev2) noexcept {
        pinDomains(ctx, view);
        const bool usedExtra = solveRootsNewtonPass(ctx, maxIter, tol, false, true);
        if (!ctx.lastConverged && !ctx.spent())
            solveRootsNewtonPass(ctx, maxIter, tol, false, false, !usedExtra);
        resolveTriodeDomains(ctx, maxIter, tol, view);
        vvPrev2 = vvPrev;
        vvPrev = ctx.vv;
    }

};

} // namespace wdf::solver
