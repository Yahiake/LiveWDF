#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <vector>
#include <unistd.h>

#include "circuit/Network.h"
#include "circuit/RootLayout.h"
#include "devices/Bjt.h"
#include "devices/OpAmp.h"
#include "spice/Net.h"
#include "spice/RootTransfer.h"
#include "wdf/compile/DcStarts.h"
#include "wdf/DenseTopology.h"

namespace wdf::engine {

class DenseDc {
public:
    // Every rung of one DC search opens the same capacitors, so it reuses one transfer.
    struct DirectTransfer {
        Dense Xe, Xr;
        bool ok = false, built = false, replayed = false;
    };

    template <typename EngineType>
    static bool solveDcAt(const EngineType& eng,
                          std::vector<double>& node,
                          std::vector<double>& rootV,
                          double sourceScale,
                          double gminOverride,
                          double tol,
                          const std::vector<double>* warmStart,
                          const std::vector<double>* currentOverrides = nullptr,
                          double capStep = 0.0,
                          const std::vector<double>* capVolts = nullptr,
                          DirectTransfer* direct = nullptr,
                          bool gminOnEveryNode = false) {
        const bool savedStatic = eng.staticMode_;
        eng.staticMode_ = true;
        struct StaticModeGuard {
            bool& flag;
            bool saved;
            ~StaticModeGuard() { flag = saved; }
        } staticModeGuard{eng.staticMode_, savedStatic};

        std::vector<ElemPort> elements;
        elements.reserve(static_cast<size_t>(eng.P_));
        for (int j = 0; j < eng.P_; ++j) {
            double g = eng.net_.eG[j];
            if (eng.net_.capOf[j] >= 0) {
                const auto& cap = eng.circuit_.cap[static_cast<size_t>(eng.net_.capOf[j])];
                g = cap.holdsDc ? 1.0 : capStep > 0.0 ? cap.value / capStep : 0.0;
            } else if (eng.net_.indOf[j] >= 0)
                g = 1.0 / kIndDcR;
            elements.push_back({eng.net_.epA[j], eng.net_.epB[j], g});
        }
        // Move an op-amp's output conductance to the transfer matrix.
        // Subtracting the same term in the device currents leaves the circuit
        // equations unchanged. Class-AB outputs always get their idle
        // conductance: a clamped stage alone has none and Newton stalls.
        std::vector<std::pair<int, double>> embeddedConductances;
        const auto embedOutputs = [&](bool classAB) {
            for (const auto& dev : eng.rootLayout_.devices) {
                if (dev.kind != RootKind::OpAmp)
                    continue;
                const auto& model = eng.opAmps_[static_cast<size_t>(dev.compIndex)];
                if (model.hasClassABOutput() != classAB || model.outputResistanceEmbedded ||
                    !(model.outputImpedance > 0.0) || !std::isfinite(model.outputImpedance))
                    continue;
                const double g = 1.0 / model.outputImpedance;
                const auto& port = eng.net_.rp[static_cast<size_t>(dev.portBase)];
                elements.push_back({port[0], port[1], g});
                embeddedConductances.emplace_back(dev.portBase, g);
            }
        };
        embedOutputs(true);
        const size_t classABEmbedded = embeddedConductances.size();
        DirectTransfer local, &transfer = direct ? *direct : local;
        if (!transfer.built) {
            transfer.ok = rootTransfer(elements, eng.net_.allRoots, eng.N_, transfer.Xe, transfer.Xr,
                                       eng.net_.mutualPairs, eng.net_.vcvsList);
            transfer.built = true;
        }
        Dense Xe = transfer.Xe, Xr = transfer.Xr;
        const bool directTransfer = transfer.ok;

        // The other outputs move only if an unloaded output makes the passive
        // system singular or the direct nonlinear pass failed.
        if (!directTransfer || gminOverride > 0.0)
            embedOutputs(false);
        const bool stabilizedTransfer =
            !directTransfer && gminOverride == 0.0 && embeddedConductances.size() > classABEmbedded &&
            rootTransfer(elements, eng.net_.allRoots, eng.N_, Xe, Xr, eng.net_.mutualPairs, eng.net_.vcvsList);
        if ((!directTransfer && !stabilizedTransfer) || gminOverride > 0.0) {
            std::vector<ElemPort> leaky = elements;
            leaky.reserve(elements.size() + static_cast<size_t>(eng.N_));
            if (gminOnEveryNode) {
                for (int n = 0; n < eng.N_; ++n)
                    leaky.push_back({n, -1, gminOverride});
            } else if (gminOverride > 0.0) {
                // Removing capacitors can isolate a whole resistive island.
                // A nonzero diagonal only says a node has conductance to a
                // neighbor. Find the connected components and give each one
                // without a reference a single weak path to ground.
                const std::vector<int> floating = floatingNodes(elements, eng.N_);
                for (int n : floating)
                    leaky.push_back({n, -1, gminOverride});
            } else {
                for (int n = 0; n < eng.N_; ++n)
                    leaky.push_back({n, -1, kGminDc});
            }

            // With nothing added the direct transfer stands, and after the first
            // cold full-scale rung every later one replays it exactly.
            const bool sameAsDirect = directTransfer && embeddedConductances.size() == classABEmbedded &&
                                      leaky.size() == elements.size();
            if (sameAsDirect && sourceScale == 1.0 && warmStart == nullptr) {
                if (transfer.replayed)
                    return false;
                transfer.replayed = true;
            }
            if (!sameAsDirect && !rootTransfer(leaky, eng.net_.allRoots, eng.N_, Xe, Xr,
                                               eng.net_.mutualPairs, eng.net_.vcvsList)) {
                if (directTransfer || gminOverride <= 0.0)
                    return false;
                // The passive graph cannot account for an active element's
                // transconductance cancelling an otherwise valid path.
                // Retry with weak references on all nodes if still singular.
                leaky = elements;
                for (int n = 0; n < eng.N_; ++n)
                    leaky.push_back({n, -1, gminOverride});
                if (!rootTransfer(leaky, eng.net_.allRoots, eng.N_, Xe, Xr,
                                  eng.net_.mutualPairs, eng.net_.vcvsList))
                    return false;
            }
        }

        std::vector<double> eoff(eng.P_), roff(eng.K_);
        for (int j = 0; j < eng.P_; ++j) {
            eoff[static_cast<size_t>(j)] =
                sourceScale * eng.net_.eoffAff[static_cast<size_t>(j)].eval(eng.dcValues_);
            if (eng.net_.capOf[j] >= 0 && eng.circuit_.cap[static_cast<size_t>(eng.net_.capOf[j])].holdsDc)
                eoff[static_cast<size_t>(j)] -=
                    sourceScale * *eng.circuit_.cap[static_cast<size_t>(eng.net_.capOf[j])].initialVolts;
            else if (eng.net_.capOf[j] >= 0 && capStep > 0.0)
                eoff[static_cast<size_t>(j)] -= (*capVolts)[static_cast<size_t>(eng.net_.capOf[j])];
        }
        for (int r = 0; r < eng.K_; ++r)
            roff[static_cast<size_t>(r)] =
                sourceScale * eng.net_.roffAff[static_cast<size_t>(r)].eval(eng.dcValues_);

        const auto dcCurrents = [&](const auto& volts, auto& currents, auto& jacobian) {
            eng.currents(volts, currents, jacobian);
            for (const auto& [port, g] : embeddedConductances) {
                const size_t index = static_cast<size_t>(port);
                // The synthetic passive port sees node voltages only, with
                // no affine contribution from an ideal source on either pin.
                currents[index] -= g * (volts[index] - roff[index]);
                jacobian[index * eng.K_ + index] -= g;
            }
        };

        std::vector<double> iIsrc(static_cast<size_t>(eng.nIsrc_));
        for (int k = 0; k < eng.nIsrc_; ++k)
            iIsrc[static_cast<size_t>(k)] =
                sourceScale * (currentOverrides == nullptr ?
                    eng.comp_.isrc[static_cast<size_t>(k)].second.dc :
                    (*currentOverrides)[static_cast<size_t>(k)]);

        std::vector<double> u(static_cast<size_t>(eng.N_), 0.0);
        for (int n = 0; n < eng.N_; ++n) {
            double s = 0.0;
            for (int j = 0; j < eng.P_; ++j)
                s += Xe[n][j] * (0.0 - eoff[static_cast<size_t>(j)]);
            for (int k = 0; k < eng.nIsrc_; ++k)
                s -= Xr[n][eng.K_ + k] * iIsrc[static_cast<size_t>(k)];
            u[static_cast<size_t>(n)] = s;
        }
        std::vector<double> vOc(static_cast<size_t>(eng.K_));
        for (int r = 0; r < eng.K_; ++r)
            vOc[static_cast<size_t>(r)] = acrossVec(eng.net_.rp[static_cast<size_t>(r)], u) + roff[static_cast<size_t>(r)];

        std::vector<double> Z(static_cast<size_t>(eng.K_) * eng.K_);
        for (int r = 0; r < eng.K_; ++r)
            for (int c = 0; c < eng.K_; ++c)
                Z[static_cast<size_t>(r) * eng.K_ + c] =
                    acrossMat(eng.net_.rp[static_cast<size_t>(r)], Xr, c);

        std::vector<double> v = vOc, i, Jm;
        for (const auto& dev : eng.rootLayout_.devices) {
            switch (dev.kind) {
            case RootKind::Triode:
                break;
            case RootKind::Diode:
                v[static_cast<size_t>(dev.portBase)] = 0.0;
                break;
            case RootKind::Pentode:
                v[static_cast<size_t>(dev.portBase + 1)] = 0.0;
                break;
            case RootKind::Bjt: {
                const BjtModel& bjt = eng.bjts_[static_cast<size_t>(dev.compIndex)];
                v[static_cast<size_t>(dev.portBase + 1)] = bjt.pnp ? -0.3 : 0.3;
                break;
            }
            case RootKind::ControlledRes:
            case RootKind::OpAmp:
            case RootKind::Jfet:
            case RootKind::Mosfet:
                break;
            }
        }
        if (warmStart != nullptr)
            v = *warmStart;

        bool bjtOnlyNonlinear = !eng.rootLayout_.devices.empty();
        for (const auto& dev : eng.rootLayout_.devices) {
            if (dev.kind != RootKind::Bjt) {
                bjtOnlyNonlinear = false;
                break;
            }
            const int bePort = dev.portBase + 1;
            double zMax = 0.0;
            for (int c = 0; c < eng.K_; ++c) {
                double zVal = std::fabs(Z[static_cast<size_t>(bePort) * eng.K_ + c]);
                if (zVal > zMax) zMax = zVal;
            }
            if (zMax > 1e-6) {
                bjtOnlyNonlinear = false;
                break;
            }
        }

        // tol 0 asks for each port's residual within the rounding of its own terms: a node group held
        // only by device ports has a transfer near 1/gmin, so its terms reach 1e9 V and no fixed tol is met.
        const auto atRoundingFloor = [&](const std::vector<double>& F) {
            for (int r = 0; r < eng.K_; ++r) {
                double terms = std::fabs(v[static_cast<size_t>(r)]) + std::fabs(vOc[static_cast<size_t>(r)]);
                for (int c = 0; c < eng.K_; ++c)
                    terms += std::fabs(Z[static_cast<size_t>(r) * eng.K_ + c] * i[static_cast<size_t>(c)]);
                if (std::fabs(F[static_cast<size_t>(r)]) > 64.0 * std::numeric_limits<double>::epsilon() * terms)
                    return false;
            }
            return true;
        };
        bool converged = false;
        int lastIt = 0;
        for (int it = 0; it < 200; ++it) {
            lastIt = it;
            dcCurrents(v, i, Jm);
            std::vector<double> F = eng.residual(v, vOc, Z, i);
            double base = 0.0;
            for (double e : F)
                base = std::max(base, std::fabs(e));
            if (base < tol || (tol == 0.0 && atRoundingFloor(F))) {
                converged = true;
                break;
            }
            std::vector<double> A = eng.jacobian(Z, Jm);
            std::vector<double> rhs(static_cast<size_t>(eng.K_));
            for (int r = 0; r < eng.K_; ++r)
                rhs[static_cast<size_t>(r)] = -F[static_cast<size_t>(r)];
            if (!detail::solveSmall(A, rhs, eng.K_))
                break;

            double maxStep = 0.0;
            double maxV = 1.0;
            for (int r = 0; r < eng.K_; ++r) {
                maxStep = std::max(maxStep, std::fabs(rhs[static_cast<size_t>(r)]));
                maxV = std::max(maxV, std::fabs(v[static_cast<size_t>(r)]));
            }
            maxV = std::min(maxV, eng.limits().maxNodeVolts);
            if (eng.nOpAmp_ > 0 && maxStep <= 1e-9 * maxV &&
                base < std::max(tol, 1e-7 * maxV)) {
                converged = true;
                break;
            }

            if (eng.nOpAmp_ > 0) {
                double stepLimit = 1.0;
                for (const auto& dev : eng.rootLayout_.devices) {
                    if (dev.kind != RootKind::OpAmp)
                        continue;
                    const int o = dev.portBase;
                    const OpAmpModel& oa = eng.opAmps_[dev.compIndex];
                    const double vdOld = v[static_cast<size_t>(o + 1)] -
                                         v[static_cast<size_t>(o + 2)];
                    const double vdTrial = vdOld + rhs[static_cast<size_t>(o + 1)] -
                                           rhs[static_cast<size_t>(o + 2)];
                    const int region = OpAmpEngineLaw::staticRailRegion(oa, vdOld);
                    if (region == 0)
                        continue;
                    const double nodeScale = std::max(
                        {1.0, std::fabs(v[static_cast<size_t>(o + 1)]),
                         std::fabs(v[static_cast<size_t>(o + 2)])});
                    const double margin = 64.0 * std::numeric_limits<double>::epsilon() * nodeScale;
                    const double boundary = region > 0
                                                ? oa.railHigh() / oa.openLoopGain - margin
                                                : oa.railLow() / oa.openLoopGain + margin;
                    const bool crosses = region > 0 ? vdTrial < boundary : vdTrial > boundary;
                    if (!crosses)
                        continue;
                    const double denom = vdTrial - vdOld;
                    if (denom != 0.0)
                        stepLimit = std::min(stepLimit, (boundary - vdOld) / denom);
                }
                if (stepLimit < 1.0) {
                    stepLimit = std::clamp(stepLimit, 0.0, 1.0);
                    for (int r = 0; r < eng.K_; ++r)
                        rhs[static_cast<size_t>(r)] *= stepLimit;
                }
            }
            if (bjtOnlyNonlinear) {
                for (const auto& dev : eng.rootLayout_.devices) {
                    const int o = dev.portBase;
                    const BjtModel& m = eng.bjts_[static_cast<size_t>(dev.compIndex)];
                    const double vbe = v[static_cast<size_t>(o + 1)];
                    const double vbc = vbe - v[static_cast<size_t>(o)];
                    const double vbeRaw = vbe + rhs[static_cast<size_t>(o + 1)];
                    const double vbcRaw = vbc + rhs[static_cast<size_t>(o + 1)] -
                                          rhs[static_cast<size_t>(o)];
                    const double vbeNext = m.compensateBe(vbeRaw);
                    const double vbcNext = m.compensateBc(vbcRaw);
                    const double newBeStep = vbeNext - vbe;
                    const double newCeStep = (vbeNext - vbcNext) - (vbe - vbc);

                    const int e0 = o + 2;
                    const double rhs_e0_orig = rhs[static_cast<size_t>(e0)];
                    const double rhs_ce_orig = rhs[static_cast<size_t>(o)];
                    const double rhs_be_orig = rhs[static_cast<size_t>(o + 1)];

                    const double Z_e0_ce = Z[static_cast<size_t>(e0) * eng.K_ + o];
                    const double Z_e0_be = Z[static_cast<size_t>(e0) * eng.K_ + o + 1];
                    const double diC_dVce = Jm[static_cast<size_t>(o) * eng.K_ + o];
                    const double diC_dVbe = Jm[static_cast<size_t>(o) * eng.K_ + o + 1];
                    const double diB_dVce = Jm[static_cast<size_t>(o + 1) * eng.K_ + o];
                    const double diB_dVbe = Jm[static_cast<size_t>(o + 1) * eng.K_ + o + 1];
                    const double A_e0_ce = Z_e0_ce * diC_dVce + Z_e0_be * diB_dVce;
                    const double A_e0_be = Z_e0_ce * diC_dVbe + Z_e0_be * diB_dVbe;
                    rhs[static_cast<size_t>(o + 1)] = newBeStep;
                    rhs[static_cast<size_t>(o)] = newCeStep;
                    rhs[static_cast<size_t>(e0)] = rhs_e0_orig
                                                 + A_e0_ce * (rhs_ce_orig - newCeStep)
                                                 + A_e0_be * (rhs_be_orig - newBeStep);
                }
                for (int r = 0; r < eng.K_; ++r)
                    v[static_cast<size_t>(r)] += rhs[static_cast<size_t>(r)];
                continue;
            }
            double step = 1.0;
            std::vector<double> vt(static_cast<size_t>(eng.K_));
            for (int h = 0; h < 32; ++h) {
                for (int r = 0; r < eng.K_; ++r)
                    vt[static_cast<size_t>(r)] = v[static_cast<size_t>(r)] + step * rhs[static_cast<size_t>(r)];
                eng.limitDiodePorts(vt.data(), v.data());
                eng.limitBjtJunctions(vt.data(), v.data());
                std::vector<double> iv, Jt;
                dcCurrents(vt, iv, Jt);
                const std::vector<double> ft = eng.residual(vt, vOc, Z, iv);
                double m = 0.0;
                for (double e : ft)
                    m = std::max(m, std::fabs(e));
                if (m <= base)
                    break;
                step *= 0.5;
            }
            v = vt;
        }
        dcCurrents(v, i, Jm);
        node.assign(static_cast<size_t>(eng.N_), 0.0);
        for (int n = 0; n < eng.N_; ++n) {
            double s = u[static_cast<size_t>(n)];
            for (int c : eng.rootLayout_.nodeCol)
                s -= Xr[n][c] * i[static_cast<size_t>(c)];
            node[static_cast<size_t>(n)] = s;
        }
        if (!converged) {
            dcCurrents(v, i, Jm);
            const std::vector<double> F = eng.residual(v, vOc, Z, i);
            double m = 0.0;
            for (int r = 0; r < eng.K_; ++r)
                m = std::max(m, std::fabs(F[static_cast<size_t>(r)]));
            converged = m < 1e-10;
        }
        // A NaN residual passes every max-and-compare test above.
        for (double x : v)
            converged = converged && std::isfinite(x);
        rootV = v;
        return converged;
    }

    template <typename EngineType>
    static bool solveDc(const EngineType& eng, std::vector<double>& node, std::vector<double>& rootV) {
        if (eng.bucketBrigades_.empty() && eng.rmsDetectors_.empty())
            return solveDcWithCurrents(eng, node, rootV, nullptr);

        std::vector<double> currents;
        currents.reserve(eng.comp_.isrc.size());
        for (const auto& source : eng.comp_.isrc)
            currents.push_back(source.second.dc);

        // Dynamic outputs respond to a constant input at DC. Settle their
        // output currents from the solved input, including any DC feedback.
        // AC-coupled circuits ordinarily settle on the second pass.
        for (int pass = 0; pass < 24; ++pass) {
            if (!solveDcWithCurrents(eng, node, rootV, &currents))
                return false;
            bool settled = true;
            for (std::size_t i = 0; i < eng.bucketBrigades_.size(); ++i) {
                const auto& bbd = eng.bucketBrigades_[i];
                const auto& model = eng.comp_.bucketBrigades[i].model;
                const double input = bbd.input.voltage(node, eng.dcValues_.data(),
                                                       eng.dcValues_.size());
                const double current = model.dcOutputCurrent(input);
                auto& previous = currents[bbd.outputCurrentIndex];
                settled = settled && std::abs(current - previous) * model.outputOhms <= 1e-8;
                previous = current;
            }
            for (std::size_t i = 0; i < eng.rmsDetectors_.size(); ++i) {
                const auto& rms = eng.rmsDetectors_[i];
                const auto& model = eng.comp_.rmsDetectors[i].model;
                const double input = rms.input.voltage(node, eng.dcValues_.data(),
                                                       eng.dcValues_.size());
                const double current = model.dcOutputCurrent(input);
                auto& previous = currents[rms.outputCurrentIndex];
                settled = settled && std::abs(current - previous) * model.outputOhms <= 1e-8;
                previous = current;
            }
            if (settled)
                return true;
        }
        return false;
    }

    template <typename EngineType>
    static std::uint64_t topologyKey(const EngineType& eng) {
        std::uint64_t key = 14695981039346656037ull;
        const auto mix = [&](int x) { key = (key ^ static_cast<std::uint32_t>(x)) * 1099511628211ull; };
        for (const int x : {eng.N_, eng.P_, eng.K_, eng.nIsrc_})
            mix(x);
        for (int j = 0; j < eng.P_; ++j)
            for (const auto* v : {&eng.net_.epA, &eng.net_.epB, &eng.net_.capOf, &eng.net_.indOf})
                mix((*v)[static_cast<size_t>(j)]);
        for (const auto& port : eng.net_.rp)
            mix(port[0]), mix(port[1]);
        for (const auto& dev : eng.rootLayout_.devices)
            mix(static_cast<int>(dev.kind)), mix(dev.compIndex), mix(dev.portBase);
        return key;
    }

    template <typename EngineType>
    static bool solveDcWithCurrents(const EngineType& eng, std::vector<double>& node,
                                    std::vector<double>& rootV,
                                    const std::vector<double>* currentOverrides) {
        DirectTransfer direct;
        const bool shared = !eng.ownDcStartOnly_;
        const std::uint64_t key = topologyKey(eng);
        DcStart start = shared ? DcStart{} : eng.ownDcStart_;
        const bool found = shared ? findDcStart(key, static_cast<size_t>(eng.K_), start)
                                  : start.rootV.size() == static_cast<size_t>(eng.K_);
        if (!found && !shared)
            return false;  // a recovery reuses the load's answer, so a load that found none does not search again
        const auto fromStart = [&](std::vector<double>& n, std::vector<double>& r) {
            return solveDcAt(eng, n, r, 1.0, start.gmin, start.tol, &start.rootV, currentOverrides, 0.0,
                             nullptr, &direct);
        };
        // The start is kept, not replaced by each answer: Newton stops anywhere inside its
        // tolerance, so chaining starts gave the two channels and every recompile different
        // last bits, and a free-running LFO carries such a difference as a phase offset.
        if (!found || !fromStart(node, rootV)) {
            if (!solveDcCold(eng, node, rootV, currentOverrides, direct, start.gmin, start.tol))
                return false;
            start.rootV = rootV;
            if (shared && eng.circuit_.unit == 0)  // a unit seeds from the drawn device's start and keeps none, so rerolls never grow the cache
                keepDcStart(key, start);
            std::vector<double> warmNode, warmRoot;
            if (fromStart(warmNode, warmRoot))
                node = std::move(warmNode), rootV = std::move(warmRoot);
        }
        eng.ownDcStart_ = {rootV, start.gmin, start.tol};
        return true;
    }

    template <typename EngineType>
    static bool solveDcCold(const EngineType& eng, std::vector<double>& node,
                            std::vector<double>& rootV,
                            const std::vector<double>* currentOverrides, DirectTransfer& direct,
                            double& usedGmin, double& usedTol) {
        usedGmin = 0.0;
        usedTol = 1e-14;
        if (solveDcAt(eng, node, rootV, 1.0, 0.0, 1e-14, nullptr, currentOverrides, 0.0, nullptr, &direct))
            return true;

        std::vector<double> nodeTry(static_cast<size_t>(eng.N_));
        std::vector<double> rootTry(static_cast<size_t>(eng.K_));
        const double tol = 1e-10;
        usedTol = tol;

        for (double gmin : {1e-12, 1e-11, 1e-10, 1e-9, 1e-8}) {
            if (solveDcAt(eng, nodeTry, rootTry, 1.0, gmin, tol, nullptr, currentOverrides, 0.0, nullptr, &direct)) {
                usedGmin = gmin;
                node = nodeTry;
                rootV = rootTry;
                return true;
            }
        }

        // Not in a recovery from rejected samples: that one runs on the audio thread.
        const auto lastResort = [&] {
            return solvePseudoTransient(eng, node, rootV, currentOverrides) ||
                   (!eng.ownDcStartOnly_ &&
                    solveGminStepping(eng, node, rootV, currentOverrides, direct, usedGmin, usedTol));
        };
        const double gmin = 1e-10;
        if (!solveDcAt(eng, nodeTry, rootTry, 0.0, gmin, tol, nullptr, currentOverrides, 0.0, nullptr, &direct))
            return lastResort();

        std::vector<double> warm = rootTry;
        double reached = 0.0;
        double rung = 0.125;
        for (int guard = 0; guard < 64 && reached < 1.0; ++guard) {
            const double next = std::min(1.0, reached + rung);
            if (solveDcAt(eng, nodeTry, rootTry, next, gmin, tol, &warm, currentOverrides, 0.0, nullptr, &direct)) {
                reached = next;
                warm = rootTry;
                if (reached == 1.0) {
                    usedGmin = gmin;
                    node = nodeTry;
                    rootV = rootTry;
                    return true;
                }
                if (solveDcAt(eng, nodeTry, rootTry, 1.0, gmin, tol, &warm, currentOverrides, 0.0, nullptr, &direct)) {
                    usedGmin = gmin;
                    node = nodeTry;
                    rootV = rootTry;
                    return true;
                }
                rung = std::min(0.25, rung * 1.5);
            } else {
                rung *= 0.5;
                if (rung < 1.0 / 1024.0)
                    return lastResort();
            }
        }
        return lastResort();
    }

    // ngspice's gmin stepping (cktop.c dynamic_gmin): a conductance from every node to ground,
    // 1 mS first, divided down while Newton follows its last answer, then removed.
    template <typename EngineType>
    static bool solveGminStepping(const EngineType& eng, std::vector<double>& node,
                                  std::vector<double>& rootV,
                                  const std::vector<double>* currentOverrides, DirectTransfer& direct,
                                  double& usedGmin, double& usedTol) {
        std::vector<double> nodeTry, rootTry, warm;
        double gmin = 1e-3, solved = 0.0, factor = 10.0;
        for (int rung = 0; rung < 100 && factor > 1.00005 && solved != kGminDc; ++rung) {
            if (solveDcAt(eng, nodeTry, rootTry, 1.0, gmin, 0.0, warm.empty() ? nullptr : &warm,
                          currentOverrides, 0.0, nullptr, &direct, true)) {
                warm = rootTry;
                solved = gmin;
                factor = std::min(10.0, factor * std::sqrt(factor));
                gmin = std::max(kGminDc, gmin / factor);
            } else {
                factor = std::sqrt(std::sqrt(factor));
                gmin = (solved > 0.0 ? solved : 1e-2) / factor;
            }
        }
        usedTol = 0.0;
        int rungs = 0;
        { double g2 = 1e-3; (void)g2; }
        for (double g : {0.0, 1e-12, 1e-11, 1e-10, 1e-9, 1e-8})
            if (!warm.empty() && solveDcAt(eng, node, rootV, 1.0, g, 0.0, &warm, currentOverrides, 0.0, nullptr, &direct)) {
                usedGmin = g;
                if (const char* f = std::getenv("LIVEWDF_PT_LOG")) if (FILE* o = std::fopen(f, "a")) std::fprintf(o, "GS ok %d\n", int(::getpid())), std::fclose(o);
                return true;
            }
        (void)rungs;
        if (const char* f = std::getenv("LIVEWDF_PT_LOG")) if (FILE* o = std::fopen(f, "a")) std::fprintf(o, "GS fail %d\n", int(::getpid())), std::fclose(o);
        return false;
    }

    // ngspice's transient-op fallback, for circuits such as the CE-2 LFO that
    // no Newton start reaches: ramp the supplies with the capacitors as
    // backward-Euler companions until the state settles, then polish.
    template <typename EngineType>
    static bool solvePseudoTransient(const EngineType& eng, std::vector<double>& node,
                                     std::vector<double>& rootV,
                                     const std::vector<double>* currentOverrides) {
        std::vector<double> capV(eng.circuit_.cap.size(), 0.0), nodeTry, rootTry, warm;
        const auto across = [&](int j) {
            const int a = eng.net_.epA[j], b = eng.net_.epB[j];
            return (a >= 0 ? nodeTry[static_cast<size_t>(a)] : 0.0) -
                   (b >= 0 ? nodeTry[static_cast<size_t>(b)] : 0.0);
        };
        const double ramp = 1e-3;
        double t = 0.0, h = 1e-6;
        for (int step = 0; step < 2000 && h > 1e-12; ++step) {
            const double scale = std::min(1.0, (t + h) / ramp);
            if (!solveDcAt(eng, nodeTry, rootTry, scale, 0.0, 1e-10,
                           warm.empty() ? nullptr : &warm, currentOverrides, h, &capV)) {
                h *= 0.25;
                continue;
            }
            double moved = 0.0;
            for (int j = 0; j < eng.P_; ++j) {
                const int c = eng.net_.capOf[j];
                if (c < 0 || eng.circuit_.cap[static_cast<size_t>(c)].holdsDc)
                    continue;
                moved = std::max(moved, std::fabs(across(j) - capV[static_cast<size_t>(c)]));
                capV[static_cast<size_t>(c)] = across(j);
            }
            t += h;
            warm = rootTry;
            if (scale == 1.0 && (moved < 1e-9 || h > 1e6)) {
                const bool ok = solveDcAt(eng, node, rootV, 1.0, 0.0, 1e-10, &warm, currentOverrides);
                if (const char* f = std::getenv("LIVEWDF_PT_LOG")) if (FILE* o = std::fopen(f, "a")) std::fprintf(o, "PT %d %d %d\n", step, int(ok), int(::getpid())), std::fclose(o);
                return ok;
            }
            h *= 2.0;
        }
        if (const char* f = std::getenv("LIVEWDF_PT_LOG")) if (FILE* o = std::fopen(f, "a")) std::fprintf(o, "PT fail -1 %d\n", int(::getpid())), std::fclose(o);
        return false;
    }

    template <typename EngineType>
    static bool solveNetworkBias(const EngineType& eng, std::vector<double>& nodeBias) {
        nodeBias.assign(static_cast<size_t>(eng.N_), 0.0);
        if (eng.N_ <= 0)
            return false;

        for (int iter = 0; iter < 50; ++iter) {
            double maxDiff = 0.0;
            for (int n = 0; n < eng.N_; ++n) {
                double sumG = 0.0;
                double sumGV = 0.0;
                for (int j = 0; j < eng.P_; ++j) {
                    if (eng.net_.capOf[j] >= 0) continue;
                    if (eng.net_.indOf[j] >= 0) continue;
                    const int a = eng.net_.epA[j];
                    const int b = eng.net_.epB[j];
                    const double g = eng.net_.eG[j];
                    if (g <= 0.0) continue;
                    const double eoff = eng.net_.eoffAff[j].eval(eng.dcValues_);
                    if (a == n) {
                        const double vOther = (b >= 0) ? nodeBias[static_cast<size_t>(b)] : 0.0;
                        sumG += g;
                        sumGV += g * (vOther - eoff);
                    } else if (b == n) {
                        const double vOther = (a >= 0) ? nodeBias[static_cast<size_t>(a)] : 0.0;
                        sumG += g;
                        sumGV += g * (vOther + eoff);
                    }
                }
                if (sumG > 1e-15) {
                    const double vNew = sumGV / sumG;
                    maxDiff = std::max(maxDiff, std::abs(vNew - nodeBias[static_cast<size_t>(n)]));
                    nodeBias[static_cast<size_t>(n)] = vNew;
                }
            }
            if (maxDiff < 1e-9)
                break;
        }
        return true;
    }
};

}  // namespace wdf::engine
