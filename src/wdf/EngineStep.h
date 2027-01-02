#pragma once

#include "wdf/LoadedJunctionPlan.h"

// Reset seeds the reactive states from the DC operating point. Step advances
// one sample using the prepared root solver and its fallback.

#include "wdf/EngineCompile.h"

#include <optional>
#include <span>

namespace wdf {

struct ExactSection;

class EngineStep : public EngineCompile {
public:
    bool hasCompiledOptical() const noexcept { return sharedLamps_; }
    /// Play `routes` (the plugin passes `route::forMode(mode)`) under `route::policy(mode)`.
    void useRoutes(route::Mode mode, unsigned routes) {
        const unsigned changed = routes ^ routes_;
        mode_ = mode;
        policy_ = route::policy(mode);
        routes_ = routes;
        if (changed & route::junction) {
            settleNodes();
            loadedJunction_.seed = true;
        }
        if (changed & route::closed) refreshRootGroups();
    }
    void useRoutes(route::Mode mode) { useRoutes(mode, route::forMode(mode)); }
    static constexpr int kSolveCap = 12, kRouteSteps = 4, kMostSteps = kSolveCap + kRouteSteps, kSplitEnd = 5, kSweeps = 12, kPairRounds = 48, kPairCall = 16, kCheapSteps = 4, stageSteps = 6;
    static constexpr int kMostSolves = 16, kFreeChanges = 4;  ///< a sample's in all; its changes of side or region that take no step from the cap
    /// Preview's solve: one Newton pass of at most `kSolveCap` steps, `kRouteSteps` more where a junction route goes first, which keeps its last linearised solution at the cut.
    void capSolve(bool on) noexcept {
        using Raw = solver::NewtonContext;
        on = on && latches_.size() < 2;  // oscillators that flip each other need more solves than the cap holds
        if (on == capSolves_)
            return;
        capSolves_ = on;
        cap_.goesOn = false;
        cap_.raw = !on ? 0 : Raw::KeepBest;
        cap_.factors.held = false;
        const bool rails = on && K_ && latches_.empty() && playsPieces();
        if (!on || (!rails && !(latches_.empty() && exactTrials())))
            return;
        cap_.raw |= Raw::LoadLine | Raw::NoLineSearch | Raw::NoStepLimit | Raw::NetworkGrids | Raw::KeptStart | Raw::Eliminate | Raw::Sharpen | Raw::PlateSides;
        if (rails)  // held pieces commit the whole step's tangent: `best` keeps a feedback loop where it is cut again
            cap_.raw += Raw::Rails - Raw::KeepBest;
    }
    route::Mode mode() const noexcept { return mode_; }
    unsigned routes() const noexcept { return routes_; }

    /// Seed the reactive states so sample 1 reproduces the DC operating point.
    void reset() {
        choosePlainBjts();  // the laws the samples play, or a second reset lands on other last bits than the first
        prepareHeldRails();
        resetPreviewState();
        std::vector<double> node, rootV;
        const bool haveDc =
            solveDc(node, rootV) && node.size() >= static_cast<size_t>(N_) &&
            rootV.size() >= static_cast<size_t>(K_);
        if (haveDc && (!photoresistors_.empty() || !vcas_.empty() || !otas_.empty())) {
            // Seed the controllers from their DC operating point, then settle
            // the signal path at those initial control settings.
            for (auto& photo : photoresistors_)
                ctrlResValues_[photo.index] = 1.0 / photoTargetConductance(
                    photo, node, dcValues_.data(), dcValues_.size());
            updateVcas(node, dcValues_.data(), dcValues_.size());
            updateOtas(node, dcValues_.data(), dcValues_.size());
            std::vector<double> litNode, litRootV;
            if (solveDc(litNode, litRootV)) {
                node = std::move(litNode);
                rootV = std::move(litRootV);
            } else {
                resetControlledDevices();
            }
        }
        if (!haveDc) {
            std::vector<double> biasNode;
            if (solveNetworkBias(biasNode)) {
                node = std::move(biasNode);
                rootV.assign(static_cast<size_t>(K_), 0.0);
            } else {
                node.assign(static_cast<size_t>(N_), 0.0);
                rootV.assign(static_cast<size_t>(K_), 0.0);
            }
        }
        for (std::size_t i = 0; i < bucketBrigades_.size(); ++i) {
            auto& bbd = bucketBrigades_[i];
            const double input = haveDc ?
                bbd.input.voltage(node, dcValues_.data(), dcValues_.size()) :
                comp_.bucketBrigades[i].model.inputBias;
            bbd.delay.reset(input);
        }

        for (auto& rms : rmsDetectors_)
            rms.detector.reset(haveDc ? rms.input.voltage(node, dcValues_.data(), dcValues_.size())
                                     : 0.0);

        // The closed-form root groups use the previous sample's current as
        // their branch-continuity seed. Seed it from the DC operating point so
        // sample 1 starts on the same branch as `solveDc`, rather than on
        // whatever `ii_` happened to contain before reset.
        if (haveDc && K_ > 0) {
            std::vector<double> i, J;
            // The DC operating point uses the static op-amp law (no GBW
            // state, no slew). Compute the matching currents so the first
            // transient sample starts exactly on that branch.
            const bool savedStatic = staticMode_;
            staticMode_ = true;
            currents(rootV, i, J);
            staticMode_ = savedStatic;
            if (i.size() == static_cast<size_t>(K_)) {
                ii_ = i;
                // The internal source is the output port voltage plus the
                // drop across the output resistance: vSource = vOut - Ro*iOut.
                for (const auto& dev : rootDevices_) {
                    if (dev.kind != DeviceKind::OpAmp)
                        continue;
                    const size_t ci = dev.compIndex;
                    const int o = dev.portBase;
                    const auto& model = opAmps_[ci];
                    if (model.hasClassABOutput()) {
                        const double vDiff = rootV[static_cast<size_t>(o + 1)] -
                                             rootV[static_cast<size_t>(o + 2)];
                        opAmpVp_[ci] = model.evalStatic(vDiff);
                    } else {
                        opAmpVp_[ci] = model.sourceVoltageFromSolverCurrent(
                            rootV[static_cast<size_t>(o)], i[static_cast<size_t>(o)]);
                    }
                }
            }
            vv_ = rootV;
            vvPrev_ = rootV;
            vvPrev2_ = rootV;
        }
        if (powerSagEnabled_) {
            for (size_t i = 0; i < opAmpSagActive_.size(); ++i) {
                if (opAmpSagActive_[i]) {
                    opAmpPsuPos_[i].reset();
                    opAmpPsuNeg_[i].reset();
                    if (i < opAmps_.size() && i < opAmpNominalRailPos_.size()) {
                        opAmps_[i].setVRails(opAmpNominalRailPos_[i], opAmpNominalRailNeg_[i]);
                    }
                }
            }
        }
        for (int j = 0; j < P_; ++j) {
            if (net_.capOf[j] < 0)
                continue;
            const auto k = static_cast<size_t>(net_.capOf[j]);
            capState_[k] = circuit_.cap[k].initialVolts.value_or(
                acrossPort(static_cast<size_t>(j), node) +
                net_.eoffAff[static_cast<size_t>(j)].eval(dcValues_));
        }
        // Inductor state is the incident wave `a = i * 2L/T` (the port resistance
        // is 2L/T), or `a = R_L * i` for coupled groups. Seeding it is what makes
        // sample 1 reproduce the operating point instead of settling from zero over tau.
        const int nInd = static_cast<int>(comp_.ind.size());
        std::vector<double> iDc(static_cast<size_t>(nInd), 0.0);
        for (int j = 0; j < P_; ++j) {
            if (net_.indOf[j] < 0)
                continue;
            const double vPort =
                acrossPort(static_cast<size_t>(j), node) + net_.eoffAff[static_cast<size_t>(j)].eval(dcValues_);
            iDc[static_cast<size_t>(net_.indOf[j])] = vPort / kIndDcR;
        }
        for (int k = 0; k < nInd; ++k) {
            const double L = comp_.ind[static_cast<size_t>(k)].second;
            indState_[static_cast<size_t>(k)] = iDc[static_cast<size_t>(k)] * 2.0 * L / T_;
        }
        for (const auto& grp : net_.coupledGroups) {
            const size_t W = grp.indIndices.size();
            for (size_t r = 0; r < W; ++r) {
                double a = 0.0;
                for (size_t c = 0; c < W; ++c)
                    a += grp.R[r][c] * iDc[static_cast<size_t>(grp.indIndices[c])];
                indState_[static_cast<size_t>(grp.indIndices[r])] = a;
            }
        }
        resetSwitchLatches();
        saveRecoveryState(haveDc && K_ > 0);
        resetSolverHistory();
        cap_.goesOn = cap_.factors.held = false;
        cap_.rest = 0;
        cap_.picks.seed = solver::PiecePicks::kSeed;
        iiBefore_ = ii_;
        std::ranges::fill(keptV_, NAN);
        if (!haveDc) {
            // An oscillator has no stable DC point. Run it silently for two
            // seconds so its coupling capacitors start where the running circuit has them.
            // Stop before a stalled settle re-anchors: without a DC point that re-anchor is this reset again.
            const std::vector<double> sources = dcValues_;
            settling_ = true;
            for (long n = static_cast<long>(2.0 / T_); n > 0 && consecutiveStateRejects_ < 8; --n)
                step(sources);
            settling_ = false;
        }
        rest_ = {capState_, indState_, vv_, ii_, opAmpVp_, haveDc ? node : node_};
    }

    static constexpr int kDefaultMaxIterations = 60;
    static constexpr double kDefaultTolerance = 1e-9;
    static constexpr double kFastLiveTolerance = 1e-7;
    // Preview stops Newton at 20 µV: less work on hard picks, and the difference from a strict stop is silent by ear.
    static constexpr double kPreviewTolerance = 2e-5;
    // A plan tangent left from another operating point lets every sample stop just inside the tolerance, so a closed gate keeps leaking.
    static constexpr int kPlanTangentPeriod = 64;

    /// Prepare the nonlinear root preview at the current operating point off the audio thread.
    bool prepareLoadedJunctionPreview(size_t inputSource = size_t(-1), bool screenBenefit = true);
    const char* declineReason_ = "";
    bool decline(const char* reason) noexcept { declineReason_ = reason; return false; }
    /// The next samples have only modes to step, which `stepStates` plays a span at a time.
    bool stepsModes() const noexcept { return playsStateStep() && affineNodes_.ahead && affineNodes_.modes.built() && !affineNodes_.cooldown; }
    /// Where `stepsModes`: `modeSpan` samples of the source `input`, in `volts`, become what `step` would read at the output
    /// one by one. Returns how many: fewer where an op-amp leaves its linear range, and `step` takes the next one.
    int stepStates(const double* sources, size_t count, size_t input, double* volts) noexcept;
    long long affineNodePreviewHits() const noexcept { return affineNodeHits_; }
    bool hasLoadedJunctionPreview() const noexcept;
    long long loadedJunctionAttempts() const noexcept { return loadedJunctionAttempts_; }
    long long loadedJunctionHits() const noexcept { return loadedJunctionHits_; }
    long long junctionCorrections() const noexcept { return junctionCorrections_; }
    long long junctionRefusals() const noexcept { return junctionRefusals_; }

    /// The last step's derivatives, square and row by row: the next capacitor and inductor waves, op-amp poles, `outputNode`
    /// and the volts across `resistors`, by the waves, the poles, the source `input` and a current through each of `resistors`.
    /// `standing` takes the volts across them now. Empty when the devices have no single answer there. Setup only.
    std::vector<double> linearised(size_t input, int outputNode, std::span<const int> resistors, const std::vector<double>& sources,
                                   std::vector<double>& standing) const;

    void prepareCircuitPlan();
    /// The plain Ebers-Moll law scaled at the bias point, played in Fast and Preview; Accurate keeps the full cards.
    void preparePlainBjts();
    void prepareSlowLag();
    void copySlowLagFrom(const EngineStep& twin);
    void prepareLampReplay(bool quick = false);
    void stepLampReplay();
    void foldLamp();
    bool setParametersByIndex(const std::vector<std::pair<int, double>>& pots, const std::vector<std::pair<int, double>>& varRes,
                              const std::vector<std::pair<int, double>>& resistors) {
        settleNodes();
        return EngineCompile::setParametersByIndex(pots, varRes, resistors);
    }
    using EngineCore::capacitorStates, EngineCore::inductorStates;
    const std::vector<double>& capacitorStates() { return leaveModes(), capState_; }
    const std::vector<double>& inductorStates() { return leaveModes(), indState_; }
    /// Writes out the states the modes stand for, which go on playing.
    void readStates() noexcept {
        if (affineNodes_.ahead && affineNodes_.modes.built()) readModes(affineNodes_.modes, affineNodes_.inputs);
        if (auto& map = loadedJunction_.states; map.ahead && map.modes.built()) readModes(map.modes, map.inputs);
    }
    void copyStateFrom(EngineStep& other) {
        other.settleNodes();
        StateWalk walk{StateWalk::copy};
        walkState(walk, other);
        startFromState(), other.startFromState();
    }
    /// What a sample leaves for the next; the plan and the controls are not in it.
    void walkState(StateWalk& walk, EngineStep& other) {
        walk(capState_, other.capState_), walk(indState_, other.indState_);
        walk(vv_, other.vv_), walk(ii_, other.ii_), walk(vvPrev_, other.vvPrev_), walk(vvPrev2_, other.vvPrev2_);
        walk(triodeDomainPin_, other.triodeDomainPin_), walk(gridLag_, other.gridLag_);
        walk(ctrlResValues_, other.ctrlResValues_), walk(comp_.dbx200Crossover, other.comp_.dbx200Crossover);
        walk(opAmpVp_, other.opAmpVp_);
        walk(cap_.goesOn, other.cap_.goesOn), walk(cap_.goV, other.cap_.goV), walk(cap_.goI, other.cap_.goI);
        walk(cap_.rest, other.cap_.rest), walk(cap_.picks.seed, other.cap_.picks.seed);
        walk(blockFallbackCooldown_, other.blockFallbackCooldown_);
        walk(iiBefore_, other.iiBefore_), walk(keptV_, other.keptV_), walk(J_, other.J_);
        walk(loadedJunction_.cooldown, other.loadedJunction_.cooldown), walk(loadedJunction_.misses, other.loadedJunction_.misses);
        walk(lamp_.phase, other.lamp_.phase);
        walk(latches_, other.latches_), walk(capVolts_, other.capVolts_), walk(capPrior_, other.capPrior_);
        if (exact_ && other.exact_)
            walkExactSection(walk, other);
        for (size_t p = 0; p < photoresistors_.size(); ++p) {
            walk(photoresistors_[p].illumination, other.photoresistors_[p].illumination);
            walk(photoresistors_[p].lit, other.photoresistors_[p].lit);
        }
        for (size_t h = 0; h < heldRails_.size(); ++h) {
            walk(heldRails_[h].volts, other.heldRails_[h].volts);
            walk(heldRails_[h].current, other.heldRails_[h].current);
            walk(heldRails_[h].total, other.heldRails_[h].total);
        }
        for (size_t b = 0; b < bucketBrigades_.size(); ++b)
            bucketBrigades_[b].delay.walkState(walk, other.bucketBrigades_[b].delay);
        for (size_t d = 0; d < rmsDetectors_.size(); ++d)
            rmsDetectors_[d].detector.walkState(walk, other.rmsDetectors_[d].detector);
    }
    /// The next sample starts from the state alone, so two engines with the same one land on the same bits.
    void startFromState() noexcept {
        cap_.factors.held = false, loadedJunction_.seed = true;
        affineNodes_.ahead = loadedJunction_.states.ahead = false;
        resetExactSection();
    }
    bool slowLagActive() const noexcept {
        return plays(route::lag) && lagCount_ > 1 && lagRevision_ == linearRebuilds() && blockCount_ > 1;
    }
    long long triodePreviewHits() const noexcept { return triodePreviewHits_; }
    bool circuitPlanPrepared() const noexcept { return circuitPlanRevision_ == linearRebuilds(); }
    bool hasPackedDrivePlan() const noexcept {
        return packedDrive_.revision == linearRebuilds();
    }
    bool hasAffineRootPlan() const noexcept {
        return circuitPlanPrepared() && !hasAdjustedLiveTransfer() && !affineRoot_.rows.empty();
    }
    long long affineRootAttempts() const noexcept { return affineRootAttempts_; }
    long long affineRootHits() const noexcept { return affineRootHits_; }
    long long circuitPlanAttempts() const noexcept { return circuitPlanAttempts_; }
    long long circuitPlanHits() const noexcept { return circuitPlanHits_; }

    /// Advance one sample. Returns the node voltages (indexed like `nodeNames()`).
    const std::vector<double>& step(const std::vector<double>& sourceValues,
                                    int maxIter = kDefaultMaxIterations,
                                    double tol = kDefaultTolerance) {
        return step(sourceValues.data(), sourceValues.size(), maxIter, tol);
    }

    /// Same, for a caller that already holds the values as a pointer. The
    /// runtime facade uses this so its `step()` does not copy the source vector.
    // Keep the numeric path compiled once for the engine, plug-in, and audit.
    const std::vector<double>& step(const double* sourceValues, std::size_t sourceCount,
                                    int maxIter = kDefaultMaxIterations,
                                    double tol = kDefaultTolerance);

protected:
    // A held capacitor's current is what the elements at its `a` node and the other held capacitors there carry into
    // that node; the explicit step is stable because T/RC stays far below one on supply filter chains.
    struct HeldRail {
        size_t source;
        double farads, volts, current = 0.0, total = 0.0;
        std::vector<std::pair<int, double>> ports = {}, rails = {};  // index, +1 where it carries current into the node
    };
    std::vector<HeldRail> heldRails_;
    std::vector<double> heldSources_;

    void choosePlainBjts() noexcept { plainBjtsActive_ = policy_.plainBjts && plainBjtsRevision_ == linearRebuilds(); }

    void prepareHeldRails() {
        heldRails_.clear();
        for (size_t s = 0; s < circuit_.src.size(); ++s)
            if (circuit_.src[s].heldFarads > 0.0)
                heldRails_.push_back({s, circuit_.src[s].heldFarads, circuit_.src[s].dc});
        const int nRes = static_cast<int>(circuit_.res.size()), nCap = static_cast<int>(circuit_.cap.size());
        for (auto& h : heldRails_) {
            const auto& node = circuit_.src[h.source].a;
            const auto attach = [&](auto& list, int index, const std::string& a, const std::string& b) {
                if (a != b && (a == node || b == node)) list.emplace_back(index, b == node ? 1.0 : -1.0);
            };
            for (int k = 0; k < nRes; ++k) attach(h.ports, k, circuit_.res[size_t(k)].a, circuit_.res[size_t(k)].b);
            for (int k = 0; k < nCap; ++k) attach(h.ports, nRes + k, circuit_.cap[size_t(k)].a, circuit_.cap[size_t(k)].b);
            for (int k = 0; k < static_cast<int>(circuit_.ind.size()); ++k)
                if (std::ranges::none_of(net_.coupledGroups, [&](const auto& g) { return std::ranges::count(g.indIndices, k); }))
                    attach(h.ports, nRes + nCap + k, circuit_.ind[size_t(k)].a, circuit_.ind[size_t(k)].b);
            for (size_t t = 0; t < heldRails_.size(); ++t)
                if (&heldRails_[t] != &h)
                    attach(h.rails, int(t), circuit_.src[heldRails_[t].source].a, circuit_.src[heldRails_[t].source].b);
        }
    }

    void stepHeldRails() noexcept {
        for (auto& h : heldRails_) {
            h.current = 0.0;
            for (const auto& [j, sign] : h.ports) {
                const auto u = static_cast<size_t>(j);
                double v = (net_.epA[u] >= 0 ? node_[size_t(net_.epA[u])] : 0.0) -
                           (net_.epB[u] >= 0 ? node_[size_t(net_.epB[u])] : 0.0) + eoff_[u];
                if (net_.capOf[u] >= 0) v -= capState_[size_t(net_.capOf[u])];
                if (net_.indOf[u] >= 0) v += indState_[size_t(net_.indOf[u])];
                h.current += sign * net_.eG[u] * v;
            }
            h.total = h.current;
        }
        // Stacked capacitors pass their current on; one pass per capacitor in the deepest stack.
        for (size_t pass = 1; pass < heldRails_.size(); ++pass)
            for (auto& h : heldRails_) {
                h.total = h.current;
                for (const auto& [t, sign] : h.rails) h.total += sign * heldRails_[size_t(t)].total;
            }
        for (auto& h : heldRails_) h.volts += T_ * h.total / h.farads;
    }

    void resetPreviewState() {
        while (swapRailedJunctions(true)) {}  // back to the plan the first sample plays
        affineNodes_.ahead = loadedJunction_.states.ahead = false;
        resetAffineMotion();
        loadedJunction_.seed = true;
        loadedJunction_.cooldown = loadedJunction_.misses = 0;
        circuitPlanCooldown_ = 0;
        affineRootCooldown_ = 0;
        affineRootRetry_ = 8;
        circuitPlanRetry_ = 8;
        resetControlledDevices();
    }

    /// Back to the point the last `reset` settled on; copies only, so the audio thread may.
    void returnToRest() {
        resetPreviewState();
        capState_ = rest_.caps, indState_ = rest_.inductors, ii_ = rest_.currents, opAmpVp_ = rest_.poles;
        vv_ = vvPrev_ = vvPrev2_ = rest_.volts;
        std::copy_n(rest_.nodes.begin(), N_, node_.begin());
        std::ranges::fill(keptV_, NAN);
        resetSolverHistory();
        resetSwitchLatches();
    }
    /// A rejected sample went back to rest, whole.
    bool restarted() const noexcept { return lastStateRejected_ && !settling_; }

    void resetSolverHistory() {
        blockFallbackCooldown_ = 0;
        triodePreviewCooldown_ = 0;
    }

    // For a fixed netlist and sample rate these DC states depend only on
    // element conductances and the static amplifier law. Devices whose DC
    // laws depend on live control, tube domain or supply state use reset().
    struct RecoveryState {
        bool valid = false, hasRoot = false;
        std::vector<double> conductance, caps, inductors, volts, currents, poles;
        std::vector<unsigned char> softRails;
    } recovery_;

    bool staticRecoveryEligible() const noexcept {
        return K_ > 0 && nTri_ == 0 && nCtrl_ == 0 && !powerSagEnabled_ &&
               bucketBrigades_.empty() && rmsDetectors_.empty();
    }

    bool hasRecoveryState() const noexcept {
        return recovery_.valid && staticRecoveryEligible() && recovery_.conductance == net_.eG &&
               std::ranges::equal(recovery_.softRails, opAmps_, {}, {}, &OpAmpModel::softRails);
    }

    void saveRecoveryState(bool hasRoot) {
        if (!staticRecoveryEligible())
            return;
        recovery_.conductance = net_.eG;
        recovery_.softRails.resize(opAmps_.size());
        for (size_t i = 0; i < opAmps_.size(); ++i)
            recovery_.softRails[i] = opAmps_[i].softRails;
        recovery_.caps = capState_;
        recovery_.inductors = indState_;
        recovery_.volts = vv_;
        recovery_.currents = ii_;
        recovery_.poles = opAmpVp_;
        recovery_.hasRoot = hasRoot;
        recovery_.valid = true;
    }

    void recoverOperatingPoint() {
        if (!policy_.storedRecovery || !hasRecoveryState()) {
            ownDcStartOnly_ = true;
            reset();
            ownDcStartOnly_ = false;
            return;
        }
        resetPreviewState();
        capState_ = recovery_.caps;
        indState_ = recovery_.inductors;
        // With only a network-bias seed, reset() preserves the live root history.
        if (recovery_.hasRoot) {
            ii_ = recovery_.currents;
            opAmpVp_ = recovery_.poles;
            vv_ = vvPrev_ = vvPrev2_ = recovery_.volts;
        }
        resetSolverHistory();
    }

    struct AffineRootPlan {
        struct CurrentRow {
            int port, pole;
            double conductance, differential, poleGain;
        };
        std::vector<CurrentRow> rows;
        std::vector<double> inverse, impedance, drive, current;
    };
    struct AffineRootScratch {
        explicit AffineRootScratch(int n) :
            full(n*n), baseTranspose(n*n), comparison(n*n), factors(n*n), column(n), minors(n*n*n/3 + n), pivots(n) {}
        std::vector<double> full, baseTranspose, comparison, factors, column, minors;
        std::vector<int> pivots;
    };
    struct AffineMotion {
        explicit AffineMotion(int n) : scratch(n) {}
        AffineRootPlan root;
        AffineRootScratch scratch;
        long long revision = -1;
        bool certified = false;
        int cooldown = 0;
    };
    struct AffineNodePlan {
        long long revision = -1;
        struct Amp { int port, model; double impedanceBound; };
        std::vector<Amp> amps;
        std::vector<double> coefficients, inputs, outputs, residualBound;
        std::optional<AffineMotion> motion;
        // The same map from one sample's states to the next, for a caller that reads `output` alone (EngineAffineNodes.cpp).
        int output = -1;
        detail::TransferMap states;
        detail::ModalMap modes;  // plays for `states` where it is built; capState_ and indState_ wait for `settleNodes`
        std::vector<double> played;
        bool ahead = false;  // the states have moved past node_, vv_ and ii_
        int cooldown = 0, retry = 1;
    };
    AffineNodePlan affineNodes_;
    long long affineNodeHits_ = 0;
    bool tryTriodePreview() noexcept;
    bool sweepTriodes(double stop) noexcept;
    bool seedOtherRails() noexcept;

    // An instrument's comparators, each a latch outside Newton: held at its rail within a mode, its flip located
    // inside the sample, and the sample split there; between flip and rail it follows its own law (EngineStep.cpp).
    struct SwitchLatch {
        size_t amp, port;
        int dir, dirFrom;
        bool moving, movingFrom;
        double g;
    };
    std::vector<SwitchLatch> latches_;
    std::vector<int> capPorts_;
    std::vector<double> capVolts_, capFrom_, capPrior_, spanVolts_, spanAmps_, spanVp_, spanVv_, spanIi_, vpFrom_;
    double spanTau_ = 0.0, transferTau_ = 0.0;
    bool split_ = false;
    void detectSwitchLatches();
    void resetSwitchLatches() noexcept;
    // A section whose devices are all piecewise linear is stepped exactly within each mode (EngineExact.cpp).
    friend struct ExactSection;
    // Owns the section and copies it with the engine.
    struct ExactSectionPtr {
        ExactSection* section = nullptr;
        ExactSectionPtr() = default;
        ExactSectionPtr(const ExactSectionPtr& other);
        ExactSectionPtr& operator=(const ExactSectionPtr& other);
        ~ExactSectionPtr();
        ExactSection* operator->() const noexcept { return section; }
        explicit operator bool() const noexcept { return section != nullptr; }
    };
    ExactSectionPtr exact_;
    struct { std::vector<double> caps, inductors, volts, currents, poles, nodes; } rest_;
    void detectExactSection();
    void resetExactSection() noexcept;
    void walkExactSection(StateWalk& walk, EngineStep& other);
    bool stepExactSection();
    bool atRail(const SwitchLatch& latch, double vp) const noexcept;
    double latchDrive(const SwitchLatch& latch) const noexcept {
        return latch.dir * (vv_[latch.port + 1] - vv_[latch.port + 2]);
    }
    void setStepLength(double tau);
    bool solveSpan(double tau, bool adjustedTransfer, int maxIter, double tol);
    void commitSpan();
    void splitAtSwitchEvents(bool adjustedTransfer, int maxIter, double tol);
    const std::vector<double>& finishLatchedStep(const double* sourceValues, size_t sourceCount,
                                                 std::chrono::steady_clock::time_point phaseTime);
    void assembleDrive() noexcept;
    void openCircuitVoltages(bool adjustedTransfer) noexcept;
    void reconstructNodes(bool adjustedTransfer) noexcept;
    int triodePreviewCooldown_ = 0;
    long long triodePreviewHits_ = 0;

    bool buildAffineNodePreview(int outputNode = -1);
    void swapAffineNodePreview(EngineStep& prepared) noexcept;
    bool affineNodesReady(size_t sourceCount) const noexcept;
    void loadAffineInputs(std::vector<double>& inputs, const double* sources) const noexcept;
    double affineColumn(const AffineOffset& offset, int column) const noexcept;
    void openNodes(int column, std::vector<double>& nodes) const;
    void nextStates(int column, const double* nodes, double* next, int width) const;
    bool tryAffineNodes(const double* sources, size_t count, double tolerance) noexcept;
    bool playsStateStep() const noexcept { return plays(route::states) && !affineNodes_.states.panels.empty(); }
    bool tryStateStep(const double* sources, size_t count) noexcept;
    bool foldJunctionStates(LoadedJunctionPlan& plan, int outputNode, std::span<const int> readNodes = {});
    bool tryJunctionStep(const double* sources, size_t count) noexcept;
    void settleNodes() noexcept;
    void leaveModes(const detail::ModalMap& modes, std::vector<double>& played, std::vector<double>& inputs) noexcept;
    void readModes(const detail::ModalMap& modes, std::vector<double>& inputs) noexcept;
    void leaveModes() noexcept { if (affineNodes_.modes.built() || loadedJunction_.states.modes.built()) settleNodes(); }
    void loadSources(const double* sources, size_t count) noexcept;
    const std::vector<double>& finishStep(const double* sourceValues, size_t sourceCount,
                                          std::chrono::steady_clock::time_point phaseTime);
    void swapLoadedJunctionPreview(EngineStep& prepared) noexcept;
    LoadedJunctionPlan loadedJunction_;
    std::vector<LoadedJunctionPlan> railedJunctions_;  ///< each clamps more op-amps; the plans left behind wait in the slots before `railedAt_`
    size_t railedAt_ = 0;
    int offRails_ = 0;  ///< samples in a row with every op-amp the plan below holds linear off its rails and slew limit
    /// While an instrument's routes are prepared: a played note, every source's volts sample after sample.
    std::span<const double> note_;
    void loadNote(int sample, std::vector<double>& sources) const {
        std::copy_n(note_.begin() + static_cast<std::ptrdiff_t>(static_cast<size_t>(sample) * sources.size()), sources.size(), sources.begin());
    }
    long long loadedJunctionAttempts_ = 0, loadedJunctionHits_ = 0, junctionCorrections_ = 0, junctionRefusals_ = 0;
    bool tryLoadedJunctionRoot() noexcept;
    bool swapRailedJunctions(bool back = false) noexcept;
    void countOffRails() noexcept;
    bool railsReleased() const noexcept { return railedAt_ && offRails_ > .005 * fs_; }  // a 100 Hz half wave, so a clipped note does not swap twice a cycle
    bool stagesSaveWork(size_t inputSource) const;
    std::vector<bool> screenClippingAmps(size_t inputSource, std::vector<bool> linear) const;
    bool solveLoadedJunctions() noexcept;
    double resistorLaw(const LoadedJunctionPlan::Law& law, double x, double& slope) const noexcept;
    bool solveStages(int from, int end) noexcept;
    bool solveJunctionBlock(std::span<const int> block) noexcept;
    bool loadedJunctionsHold() noexcept;
    std::vector<LoadedJunctionPlan::OpposedPair> opposedPairs_;  ///< what the next plan plays as one law each
    std::vector<int> junctionReads_;                            ///< nodes the caller reads while a plan plays
    std::vector<LoadedJunctionPlan::OpposedPair> findOpposedPairs() const;
    bool prepareJunctionPlan(size_t inputSource, bool screenBenefit);
    bool buildLoadedJunctionPlan(const std::vector<bool>& linearAmps, const std::vector<bool>& buffers,
                                 bool omitReverse, bool& negativeReverse, std::span<const std::uint8_t> retained = {});
    bool screenJunctionBenefit(size_t inputSource, std::span<std::uint8_t> crossedCutoffs = {}, LoadedJunctionPlan* unfolded = nullptr);
    void screenJunctionDevices(size_t inputSource, std::vector<bool>& linearAmps,
                               std::vector<bool>& bufferTransistors) const;

    bool factorAffineRoot(AffineRootPlan&, AffineRootScratch&) const noexcept;
    bool buildAffineRoot(AffineRootPlan& result) const;
    void prepareAffineMotion();
    void resetAffineMotion() noexcept;
    bool tryAffineMotion(double tolerance) noexcept;
    void prepareAffineRoot();
    bool opAmpsOnLinearBranch(const std::vector<double>& voltage) const noexcept;
    bool tryAffineRoot(AffineRootPlan&, double tolerance) noexcept;
    bool circuitRootContinuous() const noexcept;
    void acceptCircuitRoot(double error) noexcept;
    void commitCompiledRoot(double error) noexcept;
    AffineRootPlan affineRoot_;
    std::vector<double> certifiedResistance_;
    long long affineRootAttempts_ = 0, affineRootHits_ = 0;
    int affineRootCooldown_ = 0, affineRootRetry_ = 8;
    bool factorCircuitTangent(const std::vector<double>& jacobian) noexcept;
    bool tryCompiledRoot(int maxIter, double tolerance) noexcept;
    bool solveRootByRoute(int maxIter, double tol) noexcept;
    struct PackedDrive {
        long long revision = -1;
        std::vector<detail::DrivePanel> panels;
        std::vector<int> nodes;
        std::vector<double> values;
        std::vector<SparseRowN> remaining;
    };
    PackedDrive packedDrive_;
    void preparePackedDrive();
    std::vector<double> rootFactors_, circuitResidualColumns_;
    std::vector<int> rootPivots_;
    long long circuitPlanRevision_ = -1, circuitPlanAttempts_ = 0, circuitPlanHits_ = 0, circuitPlanSamples_ = 0;
    int circuitPlanCooldown_ = 0, circuitPlanRetry_ = 8;
    void resetControlledDevices() {
        for (const auto& photo : photoresistors_)
            ctrlResValues_[photo.index] = circuit_.ctrlRes[photo.index].initialOhms;
        for (const auto& vca : vcas_)
            ctrlResValues_[vca.index] = circuit_.ctrlRes[vca.index].initialOhms;
        for (const auto& bias : dbx200Biases_) {
            comp_.dbx200Crossover[bias.pnp] = circuit_.ctrlRes[bias.pnp].dbx200Crossover;
            comp_.dbx200Crossover[bias.npn] = circuit_.ctrlRes[bias.npn].dbx200Crossover;
        }
        for (const auto& ota : otas_)
            ctrlResValues_[ota.index] = circuit_.ctrlRes[ota.index].initialOhms;
    }

    /// The devices the next solve holds still, moved on by the sample just accepted.
    void stepHeldDevices(const double* sources, std::size_t count) {
        updateVcas(node_, sources, count);
        updateOtas(node_, sources, count);
        for (auto& bbd : bucketBrigades_)
            bbd.delay.step(bbd.input.voltage(node_, sources, count), bbd.clock.voltage(node_, sources, count), T_);
        for (auto& rms : rmsDetectors_)
            rms.detector.step(rms.input.voltage(node_, sources, count));
    }

    void updateOtas(const std::vector<double>& nodes, const double* sources,
                    std::size_t sourceCount) {
        // Hold the slow input bias current for the next solve. The signal
        // differential and its tanh current law are solved together.
        for (const auto& ota : otas_)
            ctrlResValues_[ota.index] =
                OtaControl::slopeResistance(ota.bias.voltage(nodes, sources, sourceCount), comp_.otaPairVolts[ota.index]);
    }

    void updateVcas(const std::vector<double>& nodes, const double* sources,
                    size_t sourceCount) {
        // The control comes from the previous accepted circuit sample. The
        // signal current itself is solved on the current sample as a root.
        for (const auto& vca : vcas_) {
            const double control =
                (vca.control >= 0 ? nodes[static_cast<size_t>(vca.control)] : 0.0) -
                (vca.reference >= 0 ? nodes[static_cast<size_t>(vca.reference)] : 0.0) +
                vca.controlOffset.eval(sources, sourceCount);
            const auto& ctrl = circuit_.ctrlRes[vca.index];
            ctrlResValues_[vca.index] = ctrl.initialOhms * ctrl.vca->initialGain() /
                                       ctrl.vca->normalizedGain(control);
        }
        for (const auto& bias : dbx200Biases_) {
            const double v = bias.bases.voltage(nodes, sources, sourceCount);
            const double scale = std::exp(std::clamp(v / Dbx200Bias::twiceThermalVolts, -20.0, 20.0));
            comp_.dbx200Crossover[bias.pnp] = circuit_.ctrlRes[bias.pnp].dbx200Crossover * scale;
            comp_.dbx200Crossover[bias.npn] = circuit_.ctrlRes[bias.npn].dbx200Crossover * scale;
        }
    }

    double photoSenseVoltage(const PhotoresistorState& state, const std::vector<double>& nodes,
                             const double* sources, size_t sourceCount) const {
        return (state.sensePos >= 0 ? nodes[static_cast<size_t>(state.sensePos)] : 0.0) -
            (state.senseNeg >= 0 ? nodes[static_cast<size_t>(state.senseNeg)] : 0.0) +
            state.senseOffset.eval(sources, sourceCount);
    }

    static double latchedPhotoVolts(PhotoresistorState& state, const PhotoresistorControl& control,
                                    double volts) {
        if (control.strikeVolts <= 0.0)
            return volts;
        state.lit = volts >= control.strikeVolts || (state.lit && volts > control.extinguishVolts);
        return state.lit ? control.referenceVolts : 0.0;
    }

    double photoTargetConductance(PhotoresistorState& state,
                                  const std::vector<double>& nodes,
                                  const double* sources, size_t sourceCount) const {
        const auto& ctrl = circuit_.ctrlRes[state.index];
        return ctrl.photo->targetConductance(
            latchedPhotoVolts(state, *ctrl.photo, photoSenseVoltage(state, nodes, sources, sourceCount)),
            ctrl.initialOhms);
    }

    /// A sample may only commit reactive state after a verified solve.
    /// `lastConverged_` is the solver's certification; a finite residual alone
    /// is not proof that the original system was solved.
    bool stateAcceptable() const {
        return lastConverged_ && std::isfinite(lastResidual_) && lastResidual_ <= 1e12;
    }

    /// Forwards construction down the chain (see `EngineSolve`).
    using EngineCompile::EngineCompile;
};

}  // namespace wdf
