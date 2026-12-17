#pragma once

// Level 2 of the engine: the nonlinear root.
//
// Every nonlinear device in the network sits behind a root port -- three per
// triode, one per diode -- so solving the circuit is solving
// `v - v_oc + Z*i(v) = 0` for the K device currents. This file holds that solve
// and nothing else: the device laws, the residual and Jacobian, the reduced
// system the Newton step factors, and the dense solver it factors it with. It
// also holds the exact closed-form root that replaces the whole loop whenever it
// can: one scalar closed form per device, applied group by group in dependency
// order. The two paths differ only in how they produce `ii_`, so
// `EngineStep::step()` is written once against both.

#include <cstdio>
#include <cstdlib>
#include <iostream>

#include "circuit/SignalFlow.h"
#include "wdf/DenseSolve.h"
#include "wdf/EngineCore.h"
#include "wdf/solver/RootResidual.h"
#include "wdf/solver/RootJacobian.h"
#include "wdf/solver/RootClosedForms.h"
#include "wdf/solver/RootNewton.h"
#include "wdf/solver/Census.h"
#include "wdf/solver/RootBlockSolve.h"
#include "wdf/solver/RootGroups.h"
#include "wdf/solver/RootLinearPlan.h"

namespace wdf {

class EngineSolve : public EngineCore {
    friend class engine::DenseDc;
public:
    /// Root currents and their Jacobian at root-port voltages `v`. Allocates, so
    /// it is for setup only; `currentsInto` is the audio-loop version.
    ///
    /// **A `v` that is not the root-port voltages is refused, not read.** The
    /// device laws read `v[o]`, `v[o+1]` and `v[o+2]` for each device's ports,
    /// so a short `v` would be read past its end -- an access violation, not a
    /// wrong answer. A caller that has no root voltages (because the DC solve
    /// failed and left them empty) gets zeros back, which is the truth: no
    /// voltages, no currents.
    void currents(const std::vector<double>& v, std::vector<double>& i, std::vector<double>& J) const {
        i.assign(static_cast<size_t>(K_), 0.0);
        J.assign(static_cast<size_t>(K_) * K_, 0.0);
        if (static_cast<int>(v.size()) < K_)
            return;
        currentsInto(v, i, J);
    }

    /// Allocation-free root currents: `i` and `J` must already be sized.
    void currentsInto(const std::vector<double>& v, std::vector<double>& i,
                      std::vector<double>& J) const {
        const double* LIVEWDF_RESTRICT vData = v.data();
        double* LIVEWDF_RESTRICT iData = i.data();
        double* LIVEWDF_RESTRICT jData = J.data();
        for (const auto& dev : rootDevices_)
            currentsForDevice(dev, vData, iData, jData);
    }

    /// One device's currents and Jacobian into the full K-wide arrays.
    ///
    /// The root solve needs the joint arrays, but a block solve needs to evaluate
    /// only the devices in the block. This is the single definition of each device
    /// law; `currentsInto` is the loop over it. The local Jacobian block is cleared
    /// first, so a block call cannot inherit a stale derivative from the previous
    /// iterate or from another block.
    void currentsForDevice(const RootDevice& dev, const double* vData,
                           double* iData, double* jData) const {
        solver::RootResidual::currentsForDevice(
            dev, comp_, ctrlResValues_.data(), pentodes_.data(), solveBjts().data(),
            opAmps_.data(), opAmpVp_.data(), opAmpAlpha_.data(), opAmpMaxDv_.data(),
            staticMode_, triodeDomainPin_.data(), Z_.data(), K_, vData, iData, jData, deviceEvals_);
    }

    const std::vector<BjtModel>& solveBjts() const noexcept { return plainBjtsActive_ ? plainBjts_ : bjts_; }

    /// The joint residual of the last `step()`'s solution, evaluated now if the
    /// closed form left it unevaluated.
    double evaluateResidual() {
        if (std::isnan(lastResidual_)) {
            const long long stepEvals = deviceEvals_;
            for (const auto& dev : rootDevices_)
                currentsForDevice(dev, vv_.data(), iv_.data(), nullptr);
            deviceEvals_ = stepEvals;
            residualInto(vv_, vOc_, Z_, iv_, F_);
            lastResidual_ = solver::RootNewton::maxAbs(F_, K_);
        }
        return lastResidual_;
    }

    /// Whether the exact closed-form root can drive this circuit: the root
    /// partition exists and contains no device kind the closed forms cannot
    /// express. Every block is then either a scalar singleton (triode with its
    /// grid line, diode, controlled resistor, JFET, MOSFET) or an anti-parallel
    /// diode pair reduced to one scalar port equation. Blocks that couple
    /// several nonlinear devices are not exact; they stay on the block or joint
    /// Newton.
    bool allowsExplicitRoot() const {
        return groupCount_ > 0 && nPent_ == 0 && nBjt_ == 0 && nOpAmp_ == 0;
    }

    /// Whether the exact closed-form root is currently driving the solve:
    /// requested, the partition succeeded, and *every* block is exact
    /// (`allClosedFormBlocks_`, from `buildRootOrder`). When false,
    /// `blockRoots()` may still be driving a general block Newton; if neither,
    /// the circuit runs the joint Newton. A live transfer correction can
    /// bypass the compiled partition until the next full transfer build.
    bool explicitRoots() const { return explicitRootsActive_; }

    /// Whether the general block Newton is currently driving the solve.
    /// Any multi-stage circuit with at least 2 partitioned blocks uses
    /// block decomposition (solving sequential blocks with folded coupling),
    /// falling back to the joint Newton only if the residual check misses.
    /// A single block is still worth the block path when it contains affine
    /// devices that can be eliminated: the reduced nonlinear core can be a
    /// scalar closed form even though the full joint system is not.
    bool blockRoots() const {
        if (!plays(route::closed) || groupCount_ <= 0 || explicitRootsActive_)
            return false;
        // A block with half the ports, or beside a single scalar one, costs about what the joint solve does; stand
        // down, unless another block is an exact closed-form anti-parallel diode pair or has an affine-device reduction.
        if ((halfBlock_ || (blockCount_ == 2 && scalarBlockCount_ <= 1)) && nBjt_ == 0 &&
            !hasAntiParallelBlock_ && !hasLinearReduction_)
            return false;
        if (blockCount_ == 1) {
            // Controlled resistors alone pay only through the reduced solver; otherwise their block Newton
            // costs more than the joint one. Op-amp blocks keep the block route, it is faster for them in time.
            const NewtonBlock& block = newtonBlocks_.front();
            const bool reducible = block.linearReduction &&
                (block.reducedPorts.empty() || block.reducedAntiParallel || block.reducedScalarDiode ||
                 std::ranges::any_of(block.linearDevices, [&](int d) {
                     return rootDevices_[static_cast<size_t>(d)].kind != DeviceKind::ControlledRes; }));
            return reducible || hasAntiParallelBlock_ || hasMonotoneClassAB() ||
                   solver::RootBlockSolve::hasDirectSingleton(block, rootDevices_, comp_, opAmps_, Z_, K_);
        }
        return blockCount_ >= 2;
    }

protected:
    /// Each level only forwards construction down the chain; the work happens in
    /// `EngineCore` (topology) and `Engine` (transfer, buffers, seeding).
    using EngineCore::EngineCore;
    bool dearJointFallback_ = false;
    census::Handle census_;
    long long censusSkip_ = 0;
    long long censusRevision_ = -2;
    std::string censusPartition(const std::vector<NewtonBlock>& blocks, const std::vector<int>& order, int count) const {
        std::string out;
        for (int s = 0; s < count; ++s) {
            const NewtonBlock& b = blocks[static_cast<size_t>(order[static_cast<size_t>(s)])];
            out += "[" + std::to_string(b.ports.size()) + "p:";
            for (int d : b.devices) {
                const RootDevice& dev = rootDevices_[static_cast<size_t>(d)];
                out += " " + (dev.kind == DeviceKind::Triode ? "T@" + circuit_.tri[dev.compIndex].p
                              : dev.kind == DeviceKind::Pentode ? circuit_.pent[dev.compIndex].name
                                                                : "k" + std::to_string(static_cast<int>(dev.kind)));
            }
            out += b.lagged.empty() ? "] " : " lag" + std::to_string(b.lagged.size()) + "] ";
        }
        const FlowGraph fg = analyzeSignalFlow(circuit_);
        const int nG = static_cast<int>(rootDevices_.size());
        const auto zmax = [&](int g, int h) {
            double m = 0.0;
            const RootDevice& dg = rootDevices_[static_cast<size_t>(g)];
            const RootDevice& dh = rootDevices_[static_cast<size_t>(h)];
            for (int r = dg.portBase; r < dg.portBase + dg.numPorts; ++r)
                for (int c = 0; c < solver::RootGroups::partitionPortCount(dh); ++c)
                    m = std::max(m, std::abs(Z_[static_cast<size_t>(r) * K_ + activePort(dh, c)]));
            return m;
        };
        out += "\n  pairs (g<-h |Z| row-max, flow h->g):";
        for (int s = 0; s < count; ++s) {
            const NewtonBlock& b = blocks[static_cast<size_t>(order[static_cast<size_t>(s)])];
            for (int g : b.devices)
                for (int h : b.devices)
                    if (g != h)
                        out += "\n    blk" + std::to_string(s) + " " + std::to_string(g) + "<-" + std::to_string(h) + " Z=" +
                               std::to_string(zmax(g, h)) + (fg.numElements == nG && std::ranges::count(fg.flowAdj[static_cast<size_t>(h)], g) ? " flow" : "");
        }
        out += "\n  devices:";
        for (int d = 0; d < nG; ++d) {
            const RootDevice& dev = rootDevices_[static_cast<size_t>(d)];
            out += " " + std::to_string(d) + "=" + (dev.kind == DeviceKind::Triode ? "T@" + circuit_.tri[dev.compIndex].p
                                                   : dev.kind == DeviceKind::Pentode ? "P@" + circuit_.pent[dev.compIndex].p : "k");
        }
        return out;
    }
    bool halfBlock_ = false;  ///< one of several blocks holds at least half the root ports, with at most 16 beside it
    std::vector<NewtonBlock> lagBlocks_;  ///< Preview partition with slow couplings read one sample late
    std::vector<int> lagOrder_;
    std::vector<double> lagHeld_;
    /// The preamp's own share of the power amp's response, linearised at rest: Z plus it is what the lag partition
    /// solves in the sample, minus it read one sample late, so only the power amp's deviation from it is late.
    std::vector<double> lagNorton_, lagZ_;
    int lagCount_ = 0;
    long long lagRevision_ = -1;
    double modeTol_ = 0.0;
    /// Preview: a lamp side with no coupling to the rest, replayed from one recorded period of its port currents.
    /// Where the watched cell shunts a node to ground ahead of tube inputs, it is folded into Z at a held value
    /// and its swing enters as the extra current it draws, read from the other ports one sample late.
    struct LampReplay {
        std::vector<unsigned char> frozen, alone;  ///< alone: the ports skipped while the lamp side is recorded by itself
        std::vector<int> ports, order, redCol;  ///< redCol, devices, nRed: the joint Newton without the frozen ports
        std::vector<RootDevice> devices;
        std::vector<double> zLamp, ring;  ///< lamp Z when recorded; per sample the lamp currents, then log R watched
        std::vector<double> Z, Zred;      ///< Z and its reduced columns with the cell folded in at `held`
        std::vector<double> lengths, spans;  ///< settled cycles seen while recording alone
        long long n = 0, crossing = -1, rebuilds = -1, controls = -1, foldedControls = -1;
        int watch = -1, port = -1, nRed = 0, length = 0, period = 0, previous = 0, base = 0, phase = 0;
        double last = 0.0, lo = HUGE_VAL, hi = -HUGE_VAL, mid = NAN, deviation = 0.0, span = 0.0, held = 0.0, drive = 0.0;
        bool quick = false;
    } lamp_;
    bool lampFolded() const noexcept { return lamp_.held > 0.0 && !lamp_.Z.empty() && plays(route::lamp); }

    solver::NewtonContext makeNewtonContext() {
        return solver::NewtonContext{
            vv_, ii_, J_, F_, vOc_, lampFolded() ? lamp_.Z : Z_, lampFolded() ? lamp_.Zred : Zred_,
            vvPrev_, vvPrev2_, predUp_, predDown_, stepUp_, stepDown_, lampFolded() ? lamp_.redCol : redCol_,
            Mr_, rN_, dv_, vt_, ft_, Jt_, iv_,
            bestV_, bestI_, gridJunctionLimiters_, junctionLimiters_, rootLayout_,
            solveBjts(), lampFolded() ? lamp_.devices : rootDevices_, comp_, ctrlResValues_, pentodes_,
            opAmps_, opAmpVp_, opAmpAlpha_, opAmpMaxDv_, triodeDomainPin_,
            staticMode_, K_, lampFolded() ? lamp_.nRed : nRed_, keepBestOn_, &prof_, profileOn_,
            newtonIters_, lineTrials_, limitHits_, gridLimitHits_, deviceEvals_,
            bestFn_, keptBest_, lastConverged_, lastResidual_,
            policy_, landsPowerTubes(), modeTol_, policy_.firstStep && blockCount_ == 0,
            lampFolded() ? lamp_.frozen.data() : lamp_.alone.empty() ? nullptr : lamp_.alone.data(), deadline_,
            plays(route::zerorows), evalCap_, lampFolded() || Zpanels_.empty() ? nullptr : Zpanels_.data()
        };
    }

    solver::BlockSolveContext makeBlockSolveContext() { return makeBlockSolveContext(Z_); }

    solver::BlockSolveContext makeBlockSolveContext(const std::vector<double>& z) {
        return solver::BlockSolveContext{
            blockBase_, blockI_, blockJ_, blockF_, blockV_, blockVOld_,
            blockDv_, blockM_, blockRhs_,
            vv_, ii_, iv_, J_, F_, vOc_, z, Zred_, vvPrev_, vvPrev2_,
            stepUp_, stepDown_, redCol_,
            K_, nRed_,
            rootDevices_, comp_, solveBjts(), ctrlResValues_, pentodes_,
            opAmps_, opAmpVp_, opAmpAlpha_, opAmpMaxDv_, triodeDomainPin_,
            grpDiode_, junctionLimiters_, gridJunctionLimiters_,
            staticMode_, &prof_, profileOn_,
            newtonIters_, deviceEvals_, limitHits_, gridLimitHits_,
            lastBlockFallback_, lastBlockSolveFailed_, lastBlockResidual_, blockFallbacks_,
            lastConverged_,
            lastResidual_, keptBest_, fetSolveFailed_, gridLag_,
            plays(route::mixed) && (blockCount_ == 1 || policy_.mixedEveryBlock || mixedAffineHolds_),
            mixedAffineAttempts_, mixedAffineAccepted_, modeTol_,
            policy_, landsPowerTubes(), true, dearJointFallback_, false, deadline_, evalCap_
        };
    }

    solver::RootGroupsContext makeRootGroupsContext() {
        return makeRootGroupsContext(newtonBlocks_, groupOrder_, blockOf_, allClosedFormBlocks_,
                                     hasAntiParallelBlock_, blockCount_, scalarBlockCount_);
    }

    solver::RootGroupsContext makeRootGroupsContext(std::vector<NewtonBlock>& blocks, std::vector<int>& order,
                                                    std::vector<int>& owner, bool& closed, bool& antiParallel,
                                                    int& count, int& scalars) {
        return solver::RootGroupsContext{
            rootDevices_, circuit_, comp_, ctrlResValues_, Z_,
            K_, nTri_, nD_, nCtrl_, nPent_, nJfet_, nMosfet_, nBjt_, nOpAmp_,
            plays(route::closed),
            explicitRootsActive_, closed, antiParallel,
            count, scalars, groupCount_,
            order, grpIndeg_, grpQueue_, grpDiode_,
            blocks, owner, blockReach_, blockAdj_
        };
    }

    /// Run every exponential junction's port through its own limiter, in
    /// place: `v[e]` holds the proposed voltage, `vOld[e]` the iterate it moved
    /// from. Diodes and BJT base-emitter junctions use `DiodeModel::limit`;
    /// pentode control grids use pedalkernel's `Pentode::limitGrid` (the same
    /// `pnjlim` rule, with the pentode's own `grid_is` / `grid_vt`). Returns
    /// how many ports were clamped, for the caller's diagnostics.
    ///
    /// It lives here rather than in the device because it needs the whole port
    /// vector to be about iterates at all, and here rather than in one solver
    /// because both of them (`solveDc`'s dense Newton and the sample loop's
    /// multiport one) need exactly the same rule.
    int limitDiodePorts(double* v, const double* vOld) const {
        return solver::RootResidual::limitDiodePorts(
            v, vOld, junctionLimiters_.data(), junctionLimiters_.size(),
            gridJunctionLimiters_.data(), gridJunctionLimiters_.size(), gridLimitHits_);
    }

    int limitBjtJunctions(double* v, const double* vOld) const {
        return solver::RootResidual::limitBjtJunctions(v, vOld, rootLayout_, solveBjts().data());
    }

    /// F = v - vOc + Z*i, written into `F`.
    void residualInto(const std::vector<double>& v, const std::vector<double>& vOc,
                      const std::vector<double>& Z, const std::vector<double>& i,
                      std::vector<double>& F) const {
        solver::RootResidual::residualInto(
            v.data(), vOc.data(), Z.data(), i.data(), F.data(), redCol_.data(), nRed_, K_);
    }

    std::vector<double> residual(const std::vector<double>& v, const std::vector<double>& vOc,
                                 const std::vector<double>& Z, const std::vector<double>& i) const {
        std::vector<double> F(static_cast<size_t>(K_));
        residualInto(v, vOc, Z, i, F);
        return F;
    }

    /// A = I + Z*J, written into `A`.
    void jacobianInto(const std::vector<double>& Z, const std::vector<double>& J,
                      std::vector<double>& A) const {
        solver::RootResidual::jacobianInto(
            Z.data(), J.data(), A.data(), rootDevices_.data(), rootDevices_.size(), K_);
    }

    std::vector<double> jacobian(const std::vector<double>& Z, const std::vector<double>& J) const {
        std::vector<double> A(static_cast<size_t>(K_) * K_, 0.0);
        jacobianInto(Z, J, A);
        return A;
    }

    /// The exact closed form, applied to every group in dependency order. A group
    /// is one device, and each kind has a scalar closed form: a quadric
    /// triode's plate current is the relevant root of a scalar quadratic, a
    /// diode's is one `wrightOmega` call. Before a group's root is taken, the
    /// currents of the groups already solved are folded into its open-circuit
    /// voltages -- that fold is the residual's coupling term. Because the order is
    /// topological under `coupled`, those are the only unknowns a group's
    /// equations mention, except a later group's grid current, which is
    /// predicted from the last two samples and re-solved once where it missed;
    /// without grid current the sequence is exact.
    ///
    /// With one device the fold loop is empty and this reproduces the previous
    /// single-device closed form bit for bit.
    ///
    /// A group is a device, but the group order is not the root-port order.
    /// This maps a group index to the `RootDevice` it owns without repeating
    /// the offset arithmetic in every solve function.
    const RootDevice& groupRootDevice(int g) const noexcept {
        return rootDevices_[static_cast<size_t>(g)];
    }

    BlockView staticBlockView() const noexcept {
        return {&newtonBlocks_, &groupOrder_, blockCount_};
    }

    /// The block's final port voltages after a scalar closed form. A block
    /// Newton already has them, but a scalar solve only writes currents; the
    /// voltages are needed for the full-residual check and for `step()`'s
    /// state commit.
    void settleBlockVoltages(int b, int s, bool relaxed = false) {
        settleBlockVoltages(staticBlockView(), b, s, relaxed);
    }

    void settleBlockVoltages(const BlockView& view, int b, int s, bool relaxed = false) {
        solver::RootClosedForms::settleBlockVoltages(
            view, b, s, relaxed, Z_.data(), vOc_.data(), ii_.data(), vv_.data(),
            rootDevices_.data(), K_);
    }

    void solveRootGroups(int maxIter, double tol) {
        // The grid passes get their own context so the plain pass keeps its
        // context in registers.
        if (!gridLag_.empty()) {
            auto lagCtx = makeBlockSolveContext();
            solver::RootBlockSolve::predictLaterGrids(lagCtx);
        }
        auto ctx = makeBlockSolveContext();
        solver::RootBlockSolve::solveRootGroups(ctx, staticBlockView(), maxIter, tol);
        if (!gridLag_.empty()) {
            auto lagCtx = makeBlockSolveContext();
            bool failed = false;
            const bool resolved = solver::RootBlockSolve::resolveMissedGrids(
                lagCtx, staticBlockView(), maxIter, tol, failed);
            if (resolved) {
                // The grid-current prediction makes the closed-form pass
                // inexact. Verify the actual system before accepting it; if
                // the prediction/resolve was not self-consistent, seed the
                // joint Newton from the closed-form result and solve the
                // original equations.
                auto checkCtx = makeNewtonContext();
                const bool pinChanged = solver::RootClosedForms::pinTriodeDomains(
                    staticBlockView(), Z_.data(), vOc_.data(), ii_.data(),
                    triodeDomainPin_.data(), comp_, rootDevices_.data(), K_);
                solver::RootNewton::currentsOnlyInto(checkCtx, vv_, ii_);
                solver::RootNewton::residualInto(
                    checkCtx, vv_, vOc_, Z_, ii_, F_);
                const double r = solver::RootNewton::maxAbs(F_, K_);
                if (failed || pinChanged || !(r <= tol)) {
                    solveRootsNewtonSeeded(maxIter, tol);
                    return;
                }
                lastConverged_ = true;
                lastResidual_ = r;
                vvPrev_ = vv_;
            }
        }
    }

    bool hasMonotoneClassAB() const noexcept {
        // A lone op-amp has ports out, pos, neg and only output current.
        // Z[3] <= Z[6] gives negative feedback and Z[0] a passive load line.
        return K_ == 3 && nOpAmp_ == 1 && opAmps_.front().hasClassABOutput() &&
               !opAmps_.front().outputResistanceEmbedded && !opAmps_.front().softRails && Z_[0] >= 0.0 && Z_[3] <= Z_[6];
    }

    /// Solve the root in block order, using the scalar closed form for a
    /// singleton and the block Newton otherwise.
    ///
    /// This is the non-scalar completion of the partition. The block graph is
    /// acyclic after `buildRootOrder` merges strongly connected devices, so a
    /// block's equations only read currents from blocks already solved; the
    /// sequence is exact for that graph. The graph is built from the static
    /// port impedance, however, and a device can enter a regime the static
    /// model did not predict. The full residual is therefore evaluated after
    /// the pass and any failure is handed to the joint Newton. If every block
    /// solved but the full residual missed, `solveRootsNewtonSeeded` starts from
    /// the block result; if a block's own local solve failed, the ordinary
    /// `solveRootsNewton` is used instead, starting from its usual extrapolated
    /// prediction. Both joint paths retry from the previous sample's root if
    /// their first pass does not converge. The fast path is an optimization only
    /// when the check passes; it is never allowed to define a different circuit.
    void solveRootBlocks(int maxIter, double tol, bool slowLag = false, bool adjusted = false) {
        if (hasMonotoneClassAB()) {
            lastBlockFallback_ = false;
            const auto result = solver::RootClosedForms::solveClassABOutput(
                opAmps_.front(), vOc_[0], vOc_[1], vOc_[2], Z_[0], Z_[3], Z_[6],
                opAmpVp_[0], opAmpAlpha_[0], opAmpMaxDv_[0], staticMode_, maxIter,
                std::max(tol, 1e-9), deviceEvals_);
            if (result.ok) {
                vv_[0] = vOc_[0] - Z_[0] * result.loadCurrent;
                vv_[1] = vOc_[1] - Z_[3] * result.loadCurrent;
                vv_[2] = vOc_[2] - Z_[6] * result.loadCurrent;
                ii_[0] = result.modelCurrent;
                ii_[1] = ii_[2] = 0.0;
                lastConverged_ = true;
                lastResidual_ = result.residual;
                lastBlockResidual_ = result.residual;
                keptBest_ = false;
                vvPrev2_ = vvPrev_;
                vvPrev_ = vv_;
                return;
            }
            lastBlockFallback_ = true;
            ++blockFallbacks_;
            solveRootsNewton(maxIter, tol);
            return;
        }
        auto ctx = makeBlockSolveContext(slowLag && !lagZ_.empty() ? lagZ_ : Z_);
        // A live transfer update refreshes only the gathered Z, not the affine reductions built from it.
        ctx.mixedEnabled &= !adjusted;
        ctx.reductions = !adjusted;
        auto newtonCtx = makeNewtonContext();
        BlockView view = slowLag ? BlockView{&lagBlocks_, &lagOrder_, lagCount_, lagHeld_.data()} : staticBlockView();
        if ((lamp_.period && plays(route::lamp)) || !lamp_.alone.empty()) {
            const auto& skip = lamp_.alone.empty() ? lamp_.frozen : lamp_.alone;
            lamp_.order.clear();
            for (int s = 0; s < view.count; ++s)
                if (const int b = (*view.order)[static_cast<size_t>(s)]; !skip[(*view.blocks)[static_cast<size_t>(b)].ports.front()])
                    lamp_.order.push_back(b);
            view = {view.blocks, &lamp_.order, static_cast<int>(lamp_.order.size()), view.held, skip.data()};
        }
        solver::RootBlockSolve::solveRootBlocks(ctx, newtonCtx, view, maxIter, tol);
    }

    /// Port `r`'s open-circuit voltage with every live column of the `s` blocks
    /// already solved folded in. The solve's own fold (`NewtonBlock::predFold`)
    /// also reads a later block's internal-grid current, predicted.
    double foldPort(int r, int s) const {
        return foldPort(staticBlockView(), r, s);
    }

    double foldPort(const BlockView& view, int r, int s) const {
        return solver::RootClosedForms::foldPort(view, r, s, Z_.data(), vOc_.data(), ii_.data(), K_);
    }

    double foldPortAll(int r, int currentBlock) const {
        return foldPortAll(staticBlockView(), r, currentBlock);
    }

    double foldPortAll(const BlockView& view, int r, int currentBlock) const {
        return solver::RootClosedForms::foldPortAll(
            view, r, currentBlock, Z_.data(), vOc_.data(), ii_.data(), K_);
    }

    /// One quadric triode with its grid line in exact closed form.
    void solveTriodeGroup(int g, int s, bool relaxed = false, int b = 0) {
        solver::RootClosedForms::solveTriodeGroup(
            g, s, relaxed, b, staticBlockView(), Z_.data(), vOc_.data(), ii_.data(),
            triodeDomainPin_.data(), comp_, rootDevices_.data(), K_);
    }

    /// One diode in exact scalar closed form via Wright Omega.
    void solveDiodeGroup(int g, int s, bool relaxed = false, int b = 0) {
        solver::RootClosedForms::solveDiodeGroup(
            g, s, relaxed, b, staticBlockView(), Z_.data(), vOc_.data(), ii_.data(),
            grpDiode_.data(), rootDevices_.data(), K_);
    }

    /// Symmetrical anti-parallel diode pair in exact closed form via dual Wright Omega.
    void solveAntiParallelDiodeGroup(int b, int s, bool relaxed = false) {
        solveAntiParallelDiodeGroup(staticBlockView(), b, s, relaxed);
    }

    void solveAntiParallelDiodeGroup(const BlockView& view, int b, int s, bool relaxed = false) {
        solver::RootClosedForms::solveAntiParallelDiodeGroup(
            view, b, s, relaxed, Z_.data(), vOc_.data(), ii_.data(), vv_.data(),
            rootDevices_.data(), K_);
    }

    /// One controlled resistor in exact closed form.
    void solveCtrlResGroup(int g, int s, bool relaxed = false, int b = 0) {
        solver::RootClosedForms::solveCtrlResGroup(
            g, s, relaxed, b, staticBlockView(), Z_.data(), vOc_.data(), ii_.data(),
            ctrlResValues_.data(), rootDevices_.data(), K_);
    }

    /// One operational amplifier stage in Harold Black negative feedback closed form.
    void solveOpAmpGroup(int g, int s, bool relaxed = false, int b = 0) {
        solver::RootClosedForms::solveOpAmpGroup(
            g, s, relaxed, b, staticBlockView(), Z_.data(), vOc_.data(), ii_.data(),
            opAmps_.data(), opAmpVp_.data(), opAmpAlpha_.data(), opAmpMaxDv_.data(),
            staticMode_, rootDevices_.data(), K_);
    }

    /// Solve one block by Newton on its own live columns.
    ///
    /// The block is a small reduced system of the same form as the global one:
    /// `u` is the correction to the block's currents, `M = I + J Z` over the
    /// block's active rows and live columns, and `dv = -F - Z u`. The difference
    /// is that the open-circuit voltages are already folded through the blocks
    /// solved before this one, and the currents of blocks solved later are zero.
    /// That is exact whenever the block graph is acyclic for the currents that
    /// actually flow; `solveRootBlocks` checks the full residual afterwards.
    ///
    /// The device Jacobian is evaluated by `currentsForDevice`, the same code the
    /// joint Newton uses, so the block path cannot drift from the device laws.
    bool solveBlockNewton(int b, int s, int maxIter, double tol, bool relaxed = false) {
        return solveBlockNewton(staticBlockView(), b, s, maxIter, tol, relaxed);
    }

    bool solveBlockNewton(const BlockView& view, int b, int s, int maxIter,
                          double tol, bool relaxed = false) {
        auto ctx = makeBlockSolveContext();
        return solver::RootBlockSolve::solveBlockNewton(view, b, s, maxIter, tol, relaxed, ctx);
    }

    /// Re-derive the root partition and whether the closed form is active. Called
    /// from `EngineCompile::rebuildLinear` -- the single choke point where `Z_`
    /// (and so the coupling) can move -- and from `useRoutes` when route::closed flips, so a pot
    /// move cannot leave the solve against a stale partition.
    void refreshRootGroups() {
        auto ctx = makeRootGroupsContext();
        solver::RootGroups::refreshRootGroups(ctx);
        double blockWork = 0.0, biggest = 0.0;
        for (int block = 0; block < blockCount_; ++block) {
            const double ports = static_cast<double>(newtonBlocks_[static_cast<size_t>(block)].ports.size());
            blockWork += ports * ports * ports;
            biggest = std::max(biggest, ports);
        }
        // Past 16 ports outside it, the joint matrix costs more than the small blocks it saves.
        halfBlock_ = blockCount_ > 1 && 2.0 * biggest >= K_ && K_ - biggest <= 16.0;
        const double ports = static_cast<double>(K_);
        dearJointFallback_ = blockCount_ > 1 && ports * ports * ports > 8.0 * blockWork;
        prepareLinearReductions();
        compileZred();
    }

    /// Build the affine-device elimination for every block that admits one.
    /// This is a topology-time operation: `Z_`, the device models, and the
    /// block partition are fixed between pot moves.
    void prepareLinearReductions() {
        hasLinearReduction_ = false;
        for (auto& block : newtonBlocks_) {
            if (solver::RootLinearPlan::build(
                    block, rootDevices_.data(), Z_.data(), K_, comp_, opAmps_,
                    ctrlResValues_, fs_))
                hasLinearReduction_ = true;
        }
    }

    void refreshLagNorton() {
        for (size_t e = 0; e < lagZ_.size(); ++e)
            lagZ_[e] = Z_[e] + lagNorton_[e];
        solver::RootGroups::refreshBlockZValues(lagBlocks_, lagCount_, rootDevices_.data(), (lagZ_.empty() ? Z_ : lagZ_).data(), K_);
        // A device never lags itself, so a late entry within one device is the Norton share.
        const auto device = [&](int port) {
            return std::ranges::find_if(rootDevices_, [&](const RootDevice& d) { return port >= d.portBase && port < d.portBase + d.numPorts; });
        };
        for (int b = 0; b < lagCount_ && !lagZ_.empty(); ++b)
            for (auto& [r, d] : lagBlocks_[static_cast<size_t>(b)].lagged)
                if (device(r) == device(d.col))
                    d.z = -lagNorton_[static_cast<size_t>(r) * K_ + d.col];
    }

    void refreshBlockZValues() {
        solver::RootGroups::refreshBlockZValues(newtonBlocks_, blockCount_, rootDevices_.data(), Z_.data(), K_);
        refreshLagNorton();
        for (int q = 0; q < nD_ && static_cast<int>(grpDiode_.size()) == nD_; ++q) {
            const RootDevice& dev = rootDevices_[static_cast<size_t>(nTri_ + q)];
            const DiodeModel& m = comp_.of<DiodeDevice>()[dev.compIndex].model;
            grpDiode_[static_cast<size_t>(q)] = m.withSeriesResistance(Z_[static_cast<size_t>(dev.portBase) * K_ + dev.portBase] + m.rs);
        }
    }

    /// A group's root ports.
    int groupPorts(int g) const noexcept { return groupRootDevice(g).numPorts; }

    /// A group's first root port.
    int groupBase(int g) const noexcept { return groupRootDevice(g).portBase; }

    /// Build the Newton blocks and their dependency order.
    bool buildRootOrder(bool allowSignalFlowPruning = true) {
        auto ctx = makeRootGroupsContext();
        return solver::RootGroups::buildRootOrder(ctx, allowSignalFlowPruning);
    }

    /// Multiport Newton for the device currents.
    void solveRootsNewton(int maxIter, double tol) {
        auto ctx = makeNewtonContext();
        solver::RootNewton::solveRootsNewton(ctx, maxIter, tol, staticBlockView(), vvPrev_, vvPrev2_);
    }

    /// Multiport Newton seeded from the block solve's result.
    void solveRootsNewtonSeeded(int maxIter, double tol) {
        auto ctx = makeNewtonContext();
        solver::RootNewton::solveRootsNewtonSeeded(ctx, maxIter, tol, staticBlockView(), vvPrev_, vvPrev2_);
    }

    /// One pass of `solveRootsNewton`, with or without the extrapolated seed.
    void solveRootsNewtonPass(int maxIter, double tol, bool usePrediction,
                              bool useCurrentSeed = false) {
        auto ctx = makeNewtonContext();
        solver::RootNewton::solveRootsNewtonPass(ctx, maxIter, tol, usePrediction, useCurrentSeed);
    }

};

}  // namespace wdf
