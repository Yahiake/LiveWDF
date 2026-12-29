#pragma once

#include <vector>
#include <cmath>
#include <algorithm>
#include <chrono>
#include <limits>
#include <cstddef>
#include <cstring>
#include <utility>

#include "wdf/DenseTopology.h"
#include "wdf/RuntimeKernels.h"
#include "wdf/solver/RootResidual.h"
#include "wdf/solver/PentodePairSolve.h"
#include "wdf/solver/RootJacobian.h"
#include "wdf/solver/RootClosedForms.h"
#include "wdf/solver/SolveNet.h"

#if defined(_MSC_VER)
#define LIVEWDF_RESTRICT __restrict
#elif defined(__GNUC__) || defined(__clang__)
#define LIVEWDF_RESTRICT __restrict__
#else
#define LIVEWDF_RESTRICT
#endif

namespace wdf::solver {

struct SolveWork {
    bool record = false;
    int steps = 0, peak = 0;
    long long samples = 0, evals = 0, calls = 0, used = 0, pairs = 0, pairCalls = 0;
    std::array<long long, 4> tail{};
    enum Mark : uint32_t { Sample, Start, Joint, JointStep, Trial, Pair, PairStep, Inner, InnerEnd };
    std::vector<uint32_t> log;  ///< mark << 24 | the sample's evaluations so far
    void mark(uint32_t kind, long long evals) noexcept {
        if (log.size() < log.capacity())
            log.push_back(kind << 24 | static_cast<uint32_t>(evals));
    }
    std::vector<float> rows;  ///< per net call: sample, evaluations before it and in all, then F, dv, v - previous, root - v
    const int* called = nullptr;
    std::array<double, 10> from;
    void call(const int* ports, long long evals, const double* F, const double* dv, const double* v, const double* prev) noexcept {
        ++calls;
        if (rows.size() + 43 > rows.capacity())
            return;
        called = ports;
        rows.insert(rows.end(), {float(samples), float(evals), 0.f});
        for (int p = 0; p < 10; ++p)
            rows.push_back(float(F[ports[p]])), from[p] = v[ports[p]];
        for (int p = 0; p < 10; ++p)
            rows.push_back(float(dv[ports[p]]));
        for (int p = 0; p < 10; ++p)
            rows.push_back(float(from[p] - prev[ports[p]]));
    }
    void add(long long cost, const double* v) noexcept {
        mark(Sample, cost);
        if (called) {
            rows[rows.size() - 31] = float(cost);
            for (int p = 0; p < 10; ++p)
                rows.push_back(float(v[called[p]] - from[p]));
            called = nullptr;
        }
        ++samples;
        evals += cost;
        peak = std::max(peak, steps);
        int i = 0;
        for (int n : {8, 12, 16, 24})
            tail[i++] += steps > n;
    }
};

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
    SolveWork& work;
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
    const SolveNet* net = nullptr;
    const PairNet* pairNet = nullptr;
    bool pairTangent = false;  ///< start the pair's own solve from the outer step's tangent
    /// The net's start from `v` in place, false when it declines.
    bool tryNet(double* v) noexcept {
        const auto* n = std::exchange(net, nullptr);
        work.call(n->row, deviceEvals, F.data(), dv.data(), v, vvPrev.data());
        return n->start(v, vvPrev.data(), F.data(), dv.data());
    }
    bool spent() const noexcept {
        return deviceEvals >= evalCap || (deadline != deadline.max() && std::chrono::steady_clock::now() >= deadline);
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

    static inline void currentsInto(NewtonContext& ctx, const std::vector<double>& v,
                                    std::vector<double>& i, std::vector<double>& J) noexcept {
        const double* LIVEWDF_RESTRICT vData = v.data();
        double* LIVEWDF_RESTRICT iData = i.data();
        double* LIVEWDF_RESTRICT jData = J.data();
        for (const auto& dev : ctx.rootDevices) {
            RootResidual::currentsForDevice(
                dev, ctx.comp, ctx.ctrlResValues.data(), ctx.pentodes.data(), ctx.bjts.data(),
                ctx.opAmps.data(), ctx.opAmpVp.data(), ctx.opAmpAlpha.data(), ctx.opAmpMaxDv.data(),
                ctx.staticMode, ctx.triodeDomainPin.data(), ctx.Z.data(), ctx.K, vData, iData, jData,
                ctx.deviceEvals);
        }
    }

    static inline void currentsOnlyInto(NewtonContext& ctx, const std::vector<double>& v,
                                        std::vector<double>& i) noexcept {
        const double* LIVEWDF_RESTRICT vData = v.data();
        double* LIVEWDF_RESTRICT iData = i.data();
        for (const auto& dev : ctx.rootDevices) {
            RootResidual::currentsForDevice(
                dev, ctx.comp, ctx.ctrlResValues.data(), ctx.pentodes.data(), ctx.bjts.data(),
                ctx.opAmps.data(), ctx.opAmpVp.data(), ctx.opAmpAlpha.data(), ctx.opAmpMaxDv.data(),
                ctx.staticMode, ctx.triodeDomainPin.data(), ctx.Z.data(), ctx.K, vData, iData, nullptr,
                ctx.deviceEvals);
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
        if (ctx.zPanels)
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
            ctx.gridJunctionLimiters.data(), ctx.gridJunctionLimiters.size(), ctx.gridLimitHits);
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

    /// The Newton step `dv` from `F` and `J` at `vv`; `assembled` runs between the reduced assembly and its solve.
    template<class Mark>
    static inline bool newtonStep(NewtonContext& ctx, Mark&& assembled) noexcept {
        const double* z = ctx.Zred.empty() ? ctx.Z.data() : ctx.Zred.data();
        const int* colOf = ctx.Zred.empty() ? ctx.redCol.data() : nullptr;
        RootJacobian::reducedAssemble(z, ctx.J.data(), ctx.F.data(), colOf, ctx.nRed, ctx.K,
            ctx.rootDevices.data(), ctx.rootDevices.size(), ctx.Mr.data(), ctx.rN.data());
        assembled();
        const bool drop = ctx.dropZeroCorrections && !ctx.staticMode && ctx.nRed >= 8 && !ctx.Zred.empty();
        const bool solved = drop ? detail::solveDroppingZeroCorrections(ctx.Mr.data(), ctx.rN.data(), ctx.nRed)
                          : ctx.nRed == 1 ? detail::solve1(ctx.Mr.data(), ctx.rN.data())
                                          : detail::solveData(ctx.Mr.data(), ctx.rN.data(), ctx.nRed);
        if (solved) {
            if (ctx.zPanels)
                applyPanels<false>(ctx, ctx.rN.data(), ctx.F.data(), ctx.dv.data());
            else
                RootJacobian::expandStep(ctx.rN.data(), z, ctx.F.data(), colOf, ctx.nRed, ctx.K, ctx.dv.data());
        }
        return solved;
    }

    /// The linearised start: one full Newton step from the last root, whose currents and Jacobian `ii` and `J` still
    /// hold, with this sample's residual. No law is evaluated; the step costs one factorisation.
    static inline bool linearisedStart(NewtonContext& ctx) noexcept {
        residualInto(ctx, ctx.vv, ctx.vOc, ctx.Z, ctx.ii, ctx.F);
        ++ctx.work.steps;
        ctx.work.mark(SolveWork::Start, ctx.deviceEvals);
        if (!newtonStep(ctx, [] {}))
            return false;
        for (int r = 0; r < ctx.K; ++r)
            ctx.vv[static_cast<size_t>(r)] += ctx.dv[static_cast<size_t>(r)];
        return true;
    }

    /// One pass of `solveRootsNewton`, with or without the extrapolated seed.
    static inline bool solveRootsNewtonPass(NewtonContext& ctx, int maxIter, double tol,
                                           bool usePrediction, bool useCurrentSeed = false,
                                           bool allowExtraBacktracking = true) noexcept {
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

        for (const auto& gl : ctx.gridJunctionLimiters) {
            const int r = gl.port;
            bool limited = false;
            ctx.vv[static_cast<size_t>(r)] =
                gl.limitGrid(ctx.vvPrev[static_cast<size_t>(r)],
                             ctx.vv[static_cast<size_t>(r)], limited);
        }
        if (ctx.prof)
            tock(ctx.prof->predict);

        const RootDevice* platePair = coupledPentodes(ctx);
        bool curValid = false;
        bool reached = false;
        const bool poweredPreview = ctx.powerTubes && !ctx.staticMode;
        ctx.bestFn = std::numeric_limits<double>::infinity();
        double base = 0.0;
        ctx.work.mark(SolveWork::Joint, ctx.deviceEvals);
        for (int it = 0; it < maxIter && !(it > 0 && ctx.spent()); ++it) {
            ++ctx.newtonIters;
            if (!curValid) {
                tPhase = tick();
                currentsInto(ctx, ctx.vv, ctx.ii, ctx.J);
                residualInto(ctx, ctx.vv, ctx.vOc, ctx.Z, ctx.ii, ctx.F);
                base = maxAbs(ctx.F, ctx.K);
                if (ctx.prof)
                    tock(ctx.prof->device);
                curValid = true;
            }
            if (base < ctx.bestFn) {
                ctx.bestFn = base;
                ctx.bestV = ctx.vv;
                ctx.bestI = ctx.ii;
            }
            // An iterate inside the loose Preview tolerance still carries an error that jumps from sample to
            // sample. Land it with the Newton step its own residual and Jacobian define instead.
            const bool landing = poweredPreview && base < tol && base >= ctx.modeTol;
            if (base < tol && !landing) {
                reached = true;
                break;
            }

            ++ctx.work.steps;
            ctx.work.mark(SolveWork::JointStep, ctx.deviceEvals);
            const double firstBase = base;
            tPhase = tick();
            const bool solved = newtonStep(ctx, [&] {
                if (ctx.prof)
                    tock(ctx.prof->jacobian);
                tPhase = tick();
            });
            if (ctx.prof)
                tock(ctx.prof->lu);
            if (!solved)
                break;

            if (ctx.net && it == SolveNet::after && (ctx.vt = ctx.vv, ctx.tryNet(ctx.vt.data()))) {
                currentsInto(ctx, ctx.vt, ctx.iv, ctx.Jt);
                residualInto(ctx, ctx.vt, ctx.vOc, ctx.Z, ctx.iv, ctx.ft);
                if (const double norm = maxAbs(ctx.ft, ctx.K); norm < base) {
                    ++ctx.work.used;
                    ctx.vv.swap(ctx.vt), ctx.ii.swap(ctx.iv), ctx.J.swap(ctx.Jt), ctx.F.swap(ctx.ft);
                    base = norm;
                    continue;
                }
            }

            double scale = 1.0;
            const double* LIVEWDF_RESTRICT dvData = ctx.dv.data();
            const double* LIVEWDF_RESTRICT sUp = ctx.stepUp.data();
            const double* LIVEWDF_RESTRICT sDown = ctx.stepDown.data();
            for (int r = 0; r < ctx.K; ++r) {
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
            // A landing step over 10 mV crosses a tube's knee, where the linear currents land volts off: iterate instead.
            if (landing && std::ranges::all_of(ctx.dv, [](double d) { return std::abs(d) <= 1e-2; })) {
                for (const auto& dev : ctx.rootDevices)
                    for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r)
                        for (int q = dev.portBase; q < dev.portBase + dev.numPorts; ++q)
                            ctx.ii[static_cast<size_t>(r)] += ctx.J[static_cast<size_t>(r) * ctx.K + q] * ctx.dv[static_cast<size_t>(q)];
                for (int r = 0; r < ctx.K; ++r)
                    ctx.vv[static_cast<size_t>(r)] += ctx.dv[static_cast<size_t>(r)];
                reached = true;
                break;
            }

            double stepSize = 1.0;
            tPhase = tick();
            bool stepHasJ = false;
            double ftNorm = 0.0;
            // Near a hard op-amp rail the fourth trial can still worsen the
            // full residual. A few more backtracks avoid a discarded sample in
            // Preview. Fast and Accurate always retry a failed pass, which gets
            // past the rail in a few steps; there they only creep along it.
            const int maxTrials = allowExtraBacktracking && !ctx.opAmps.empty() ? ctx.policy.railBacktracks : 4;
            int h = 0;
            for (; h < maxTrials; ++h) {
                ++ctx.lineTrials;
                ctx.work.mark(SolveWork::Trial, ctx.deviceEvals);
                for (int r = 0; r < ctx.K; ++r)
                    ctx.vt[static_cast<size_t>(r)] = ctx.vv[static_cast<size_t>(r)] + stepSize * ctx.dv[static_cast<size_t>(r)];

                ctx.limitHits += limitDiodePorts(ctx, ctx.vt.data(), ctx.vv.data());
                ctx.limitHits += limitBjtJunctions(ctx, ctx.vt.data(), ctx.vv.data());
                if (h == 0) {
                    currentsInto(ctx, ctx.vt, ctx.iv, ctx.Jt);
                    stepHasJ = true;
                } else {
                    currentsOnlyInto(ctx, ctx.vt, ctx.iv);
                    stepHasJ = false;
                }
                residualInto(ctx, ctx.vt, ctx.vOc, ctx.Z, ctx.iv, ctx.ft);
                ftNorm = maxAbs(ctx.ft, ctx.K);
                if (platePair && (ftNorm >= base || h > 0))
                    ftNorm = projectPentodePlates(ctx, platePair, ctx.vt, ctx.iv, stepHasJ ? &ctx.Jt : nullptr, ctx.ft, ftNorm);
                if (ftNorm <= base || h + 1 == maxTrials || ctx.spent())
                    break;
                stepSize = clampAwareStep(ctx, stepSize);
            }
            usedExtraBacktracking |= h >= 4;
            if (ctx.prof)
                tock(ctx.prof->linesearch);

            double maxDelta = 0.0, maxV = 0.0;
            for (int r = 0; r < ctx.K; ++r) {
                const size_t rs = static_cast<size_t>(r);
                maxDelta = std::max(maxDelta, std::abs(ctx.vt[rs] - ctx.vv[rs]));
                ctx.vv[rs] = ctx.vt[rs];
                maxV = std::max(maxV, std::abs(ctx.vv[rs]));
            }

            ctx.ii.swap(ctx.iv);
            if (stepHasJ)
                ctx.J.swap(ctx.Jt);
            ctx.F.swap(ctx.ft);
            curValid = stepHasJ;
            base = ftNorm;
            if (base < ctx.bestFn) {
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
            if (curValid && base >= tol && base > 0.5 * firstBase && rowsAtFloor(ctx, tol)) {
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
                if (reached || !(base < 0.1 * firstBase))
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
        if (base < ctx.bestFn) {
            ctx.bestFn = base;
            ctx.bestV = ctx.vv;
            ctx.bestI = ctx.ii;
        }

        bool kept_best = false;
        const double finalFn = base;
        if (!reached && ctx.keepBestOn && ctx.bestFn < finalFn) {
            ctx.vv = ctx.bestV;
            ctx.ii = ctx.bestI;
            kept_best = true;
        }
        ctx.keptBest = kept_best;
        ctx.lastResidual = kept_best ? ctx.bestFn : finalFn;
        ctx.lastConverged = reached || ((kept_best ? ctx.bestFn : finalFn) < tol);
        return usedExtraBacktracking;
    }

    static constexpr int kPairOuterRows = 8;

    /// The pair `coupledPentodes` found, where solvePairPass can eliminate it: both laws quadric (Ip = E P(vp),
    /// Is = E S(vp)); inside the pair plates couple only to plates, grids to nothing (they solve first) and screens only
    /// to screens with a mutual >= 0 (a tube cut off stays off); every other device a triode with its grid row.
    static const RootDevice* eliminablePair(const NewtonContext& ctx) noexcept {
        const RootDevice* pair = gPairSolve.load(std::memory_order_relaxed) && !ctx.frozen ? coupledPentodes(ctx) : nullptr;
        if (!pair || 2 * (ctx.rootDevices.size() - 2) > kPairOuterRows)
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
    /// The pair's warm start comes from the root at `root` and the currents in ii. A pair miss or `maxIter` steps without the stop
    /// leave vv, ii and J as they were.
    static bool solvePairPass(NewtonContext& ctx, const RootDevice* pair, int maxIter, double tol, const double* root) noexcept {
        constexpr int nMax = kPairOuterRows;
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
            double v[nMax], i[nMax], J[nMax][nMax], F[nMax], vP[6], iP[6], JP[6][6]{}, norm;
            PentodePairSolve::Warm warm;
        } first, second;
        Iterate *cur = &first, *trial = &second;
        // The triodes' laws at x.v and the pair eliminated at their drive: x's residual.
        PentodePairSolve::Ahead ahead{.net = ctx.pairNet};
        const auto aheadOf = [&](const double* v, const double* i, const auto& jacobian) {
            double iTo[6];
            for (int c = 0; c < 6; ++c) {
                ahead.from[c] = v[c], ahead.fromI[c] = iTo[c] = i[c];
                for (int e = c / 3 * 3; e < c / 3 * 3 + 3; ++e)
                    iTo[c] += jacobian(c, e) * (ahead.to[e] - v[e]);
            }
            ahead.warm = PentodePairSolve::warmAt(tubes, ahead.to, iTo);
        };
        const auto evaluate = [&](Iterate& x) {
            for (int t = 0; t < n; ++t)
                ctx.vt[pT[t]] = x.v[t];
            for (const auto& d : ctx.rootDevices)
                if (d.kind == DeviceKind::Triode)
                    RootResidual::currentsForDevice(d, ctx.comp, ctx.ctrlResValues.data(), ctx.pentodes.data(),
                        ctx.bjts.data(), ctx.opAmps.data(), ctx.opAmpVp.data(), ctx.opAmpAlpha.data(),
                        ctx.opAmpMaxDv.data(), ctx.staticMode, ctx.triodeDomainPin.data(), ctx.Z.data(), K,
                        ctx.vt.data(), ctx.iv.data(), ctx.Jt.data(), ctx.deviceEvals);
            for (int r = 0; r < n; ++r) {
                x.i[r] = ctx.iv[pT[r]];
                for (int c = 0; c < n; ++c)
                    x.J[r][c] = r / 2 == c / 2 ? ctx.Jt[at(pT[r], pT[c])] : 0.;
            }
            double q[6];
            for (int c = 0; c < 6; ++c) {
                q[c] = ctx.vOc[pP[c]];
                for (int t = 0; t < n; ++t)
                    q[c] -= Zpt[c][t] * x.i[t];
            }
            ctx.work.mark(SolveWork::Inner, ctx.deviceEvals);
            const auto found = PentodePairSolve::eliminate(tubes, q, Zpp, x.warm, innerStop, x.vP, x.iP, x.JP, ctx.deviceEvals,
                ctx.pairTangent ? &ahead : nullptr);
            ctx.work.calls += std::exchange(ahead.calls, 0), ctx.work.used += std::exchange(ahead.used, 0);
            ctx.work.mark(SolveWork::InnerEnd + int(found), ctx.deviceEvals);
            if (found == PentodePairSolve::Miss)
                return false;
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
                    for (int u = 0; u < n; ++u)
                        M[r * n + t] += g[u] * x.J[u][t];
                }
            }
            return true;
        };
        const auto limitGrids = [&](double* v, const auto& from) {
            for (const auto& gl : ctx.gridJunctionLimiters)
                for (int t = 1; t < n; t += 2)
                    if (gl.port == pT[t]) {
                        bool hit = false;
                        v[t] = gl.limitGrid(from(t), v[t], hit);
                        ctx.gridLimitHits += hit;
                    }
        };

        for (int t = 0; t < n; ++t)
            cur->v[t] = ctx.vv[pT[t]];
        limitGrids(cur->v, [&](int t) { return ctx.vvPrev[pT[t]]; });
        ctx.work.mark(SolveWork::Pair, ctx.deviceEvals);
        cur->warm = PentodePairSolve::warmAt(tubes, vRoot, iRoot);
        if (ctx.pairTangent) {
            for (int c = 0; c < 6; ++c)
                ahead.to[c] = ctx.vv[pP[c]];
            aheadOf(vRoot, iRoot, [&](int r, int c) { return ctx.J[at(pP[r], pP[c])]; });
        }
        if (!evaluate(*cur))
            return false;
        const bool poweredPreview = ctx.powerTubes && !ctx.staticMode;
        bool reached = false;
        int steps = 0;
        for (;; ++steps) {
            // Every powered stop lands: the pair's rows are exact, so the triode rows' residual is all that is left and the
            // output stage multiplies it; one linear step from inside the mode's stop takes it out.
            const bool landing = poweredPreview && cur->norm < tol;
            if ((reached = cur->norm < tol && !landing) || steps == maxIter || (steps > 0 && ctx.spent()))
                break;
            ++ctx.work.steps;
            ctx.work.mark(SolveWork::PairStep, ctx.deviceEvals);
            double dv[nMax];
            for (int r = 0; r < n; ++r)
                dv[r] = -cur->F[r];
            if (!linearise(*cur) || !detail::solveData(M, dv, n))
                break;
            const auto small = [](double d) { return std::abs(d) <= 1e-2; };
            const bool estimate = ctx.net && steps == SolveNet::after && !landing;
            if (estimate || (landing && std::all_of(dv, dv + n, small))) {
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
                if (estimate) {
                    // The eliminated pair has zero residual. Lift its sensitivity back to the six law ports.
                    ++ctx.work.pairCalls;
                    for (int t = 0; t < n; ++t) {
                        ctx.vt[pT[t]] = cur->v[t];
                        ctx.F[pT[t]] = cur->F[t];
                        ctx.dv[pT[t]] = dv[t];
                    }
                    for (int c = 0; c < 6; ++c) {
                        ctx.vt[pP[c]] = cur->vP[c];
                        ctx.F[pP[c]] = 0.;
                        ctx.dv[pP[c]] = dvP[c];
                    }
                    if (ctx.tryNet(ctx.vt.data())) {
                        for (int t = 0; t < n; ++t)
                            trial->v[t] = ctx.vt[pT[t]];
                        limitGrids(trial->v, [&](int t) { return cur->v[t]; });
                        trial->warm = cur->warm;
                        if (evaluate(*trial) && trial->norm < cur->norm) {
                            ++ctx.work.used;
                            std::swap(cur, trial);
                            continue;
                        }
                    }
                }
                // The pair moves by its sensitivity: over 10 mV on its ports too the landing crosses a knee.
                if (landing && std::all_of(dvP, dvP + 6, small)) {
                    for (int c = 0; c < 6; ++c) {
                        cur->vP[c] += dvP[c];
                        for (int e = 0; e < 6; ++e)
                            cur->iP[c] += cur->JP[c][e] * dvP[e];
                    }
                    for (int t = 0; t < n; ++t)
                        cur->i[t] += jdv[t], cur->v[t] += dv[t];
                    reached = true;
                    ++steps;
                    break;
                }
            }
            double s = 1.;
            for (int h = 0; h < 4 && !(h > 0 && ctx.spent()); ++h, s *= .5) {
                ++ctx.lineTrials;
                ctx.work.mark(SolveWork::Trial, ctx.deviceEvals);
                for (int t = 0; t < n; ++t)
                    trial->v[t] = cur->v[t] + s * dv[t];
                limitGrids(trial->v, [&](int t) { return cur->v[t]; });
                trial->warm = cur->warm;
                if (ctx.pairTangent) {
                    for (int c = 0; c < 6; ++c) {
                        ahead.to[c] = cur->vP[c];
                        for (int u = 0; u < n; ++u)
                            for (int t = u / 2 * 2; t < u / 2 * 2 + 2; ++t)
                                ahead.to[c] -= W[c * n + u] * cur->J[u][t] * (trial->v[t] - cur->v[t]);
                    }
                    aheadOf(cur->vP, cur->iP, [&](int r, int c) { return cur->JP[r][c]; });
                }
                if (!evaluate(*trial))
                    return false;
                if (trial->norm <= cur->norm)
                    break;
            }
            std::swap(cur, trial);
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
        ctx.keptBest = false;
        ctx.lastResidual = cur->norm;
        ctx.lastConverged = true;
        return true;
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
        for (int pass = 0; pass < view.count && !ctx.spent() &&
                           pinDomains(ctx, view);
             ++pass)
            if (!(pair && solvePairPass(ctx, pair, maxIter, std::min(tol, ctx.modeTol), ctx.vv.data())))
                solveRootsNewtonPass(ctx, maxIter, tol, false, true);
    }

    /// Multiport Newton for the device currents.
    static inline void solveRootsNewton(NewtonContext& ctx, int maxIter, double tol,
                                        const BlockView& view, std::vector<double>& vvPrev,
                                        std::vector<double>& vvPrev2, int keptSteps = 0, const SolveNet* net = nullptr) noexcept {
        pinDomains(ctx, view);
        // Preview: the pass starts from the linearised start and gets `keptSteps` steps. A miss runs the passes below
        // unchanged (they reseed vv and re-read the laws), so this start can cost a sample some work but never its
        // convergence. The pass's first step is the sample's second, so it is not kept on a hundredfold cut. It runs
        // to the mode's own stop: landing linearly from just inside the powered stop leaves a knee in the answer.
        // An eliminable pentode pair takes solvePairPass instead, which lands with the pair's own sensitivity.
        const bool started = keptSteps > 0 && linearisedStart(ctx);
        ctx.net = started ? net : nullptr;
        const RootDevice* pair = started ? eliminablePair(ctx) : nullptr;
        ctx.work.pairs += pair != nullptr;
        pair = pair && solvePairPass(ctx, pair, keptSteps, std::min(tol, ctx.modeTol), vvPrev.data()) ? pair : nullptr;
        if (started && !pair) {
            const bool firstStep = std::exchange(ctx.acceptFirstStep, false);
            const double stop = std::min(tol, ctx.modeTol);
            solveRootsNewtonPass(ctx, keptSteps, stop, false, true);
            ctx.acceptFirstStep = firstStep;
        }
        ctx.net = nullptr;
        const bool usedExtra = (!started || !ctx.lastConverged) && solveRootsNewtonPass(ctx, maxIter, tol, true);
        // A failed deeply damped search can stall near a switching boundary.
        // With the usual four trials, the retry takes a different path even from the same voltage.
        if (!ctx.lastConverged && !ctx.spent() && (usedExtra || !ctx.policy.skipIdenticalRetry || predictionChangesSeed(ctx)))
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
