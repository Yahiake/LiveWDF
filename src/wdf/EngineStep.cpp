#include "wdf/EngineStep.h"

#include <cstdint>
#include <cstdio>
#include <string_view>

namespace wdf {

bool EngineStep::tryTriodePreview() noexcept {
    if (nTri_ <= 2 || static_cast<size_t>(nTri_) != rootDevices_.size() || explicitRootsActive_)
        return false;
    if (triodePreviewCooldown_ > 0) {
        --triodePreviewCooldown_;
        return false;
    }
    // Fold the other stages into each triode's load line, using the current
    // transfer matrix even while a control is moving. Reuse the exact local
    // plate and grid laws and keep the trial separate from the accepted state.
    // Sweep on until no port would still move by more than the 3 mV the pentode Preview tolerates.
    constexpr int sweeps = 8, maxSweeps = 32;
    constexpr double maxCorrectionVolts = 3e-3;
    std::copy(ii_.begin(), ii_.end(), iv_.begin());
    const auto visit = [&](const RootDevice& device, double& plate, double& grid) {
        const int port = device.portBase;
        const double* zp = Z_.data() + static_cast<size_t>(port) * K_;
        const double* zg = zp + 2 * K_;
        double openPlate = vOc_[port], openGrid = vOc_[port + 2];
        for (int other = 0; other < K_; other += 3) {
            if (other == port) continue;
            openPlate -= zp[other] * iv_[other] + zp[other + 2] * iv_[other + 2];
            openGrid -= zg[other] * iv_[other] + zg[other + 2] * iv_[other + 2];
        }
        return solver::RootClosedForms::solveTriode(comp_.of<TriodeDevice>()[device.compIndex].model,
            openPlate, openGrid, Z_.data(), port, K_, plate, grid);
    };
    double maxCorrection = 0.;
    for (int sweep = 1;; ++sweep) {
        for (const auto& device : rootDevices_)
            visit(device, iv_[device.portBase], iv_[device.portBase + 2]);
        if (sweep < sweeps)
            continue;
        maxCorrection = 0.;
        bool settled = true;
        for (const auto& device : rootDevices_) {
            const int port = device.portBase;
            double plate = 0., grid = 0.;
            const auto domain = visit(device, plate, grid);
            const double dp = plate - iv_[port], dg = grid - iv_[port + 2];
            for (const int row : {port, port + 2}) {
                const double* z = Z_.data() + static_cast<size_t>(row) * K_;
                const double correction = std::abs(z[port] * dp + z[port + 2] * dg);
                settled &= correction <= maxCorrectionVolts;
                maxCorrection = std::max(maxCorrection, correction);
            }
            vt_[port] = static_cast<double>(domain);
        }
        if (settled)
            break;
        if (sweep == maxSweeps) {
            triodePreviewCooldown_ = 16;
            return false;
        }
    }

    for (int row = 0; row < K_; ++row) {
        double voltage = vOc_[row];
        const double* z = Z_.data() + static_cast<size_t>(row) * K_;
        for (int col = 0; col < K_; col += 3)
            voltage -= z[col] * iv_[col] + z[col + 2] * iv_[col + 2];
        vv_[row] = voltage;
    }
    for (const auto& device : rootDevices_)
        triodeDomainPin_[device.portBase] = static_cast<unsigned char>(vt_[device.portBase]);
    ii_.swap(iv_);
    vvPrev2_ = vvPrev_;
    vvPrev_ = vv_;
    lastConverged_ = true;
    lastResidual_ = maxCorrection;
    ++triodePreviewHits_;
    return true;
}

bool EngineStep::seedOtherRails() noexcept {
    const auto railOf = [](const OpAmpModel& oa, double source) {
        const double margin = 1e-3 * (oa.railHigh() - oa.railLow());
        return source >= oa.railHigh() - margin ? 1 : source <= oa.railLow() + margin ? -1 : 0;
    };
    std::copy(vv_.begin(), vv_.end(), vvStalled_.begin());
    bool seeded = false;
    for (const auto& dev : rootDevices_) {
        if (dev.kind != DeviceKind::OpAmp)
            continue;
        const size_t ci = dev.compIndex;
        const OpAmpModel& oa = opAmps_[ci];
        const auto source = [&](double vDiff) {
            return OpAmpEngineLaw::sourceVoltage(oa, vDiff, opAmpVp_[ci], opAmpAlpha_[ci], opAmpMaxDv_[ci], staticMode_, nullptr);
        };
        const size_t o = static_cast<size_t>(dev.portBase), k = static_cast<size_t>(K_);
        const int rail = railOf(oa, opAmpVp_[ci]);
        if (rail == 0 || railOf(oa, source(vvStalled_[o + 1] - vvStalled_[o + 2])) != rail)
            continue;
        seeded = true;
        // The output current that holds the other rail's source against the network seen from the output port.
        const double g = 1.0 / oa.outputImpedance, zo = Z_[o * k + o];
        const double gv = g * oa.outputVoltageWeight() - (oa.hasClassABOutput() && oa.outputResistanceEmbedded ? g : 0.0);
        const double current = (gv * (vv_[o] + zo * ii_[o]) - g * source(-rail * (oa.railHigh() - oa.railLow()))) / (1.0 + gv * zo);
        for (size_t r = 0; r < k; ++r)
            vv_[r] -= Z_[r * k + o] * (current - ii_[o]);
    }
    return seeded;
}

void EngineStep::detectSwitchLatches() {
    if (!circuit_.timesSwitchEvents || !comp_.ind.empty() || K_ == 0)
        return;
    const size_t k = static_cast<size_t>(K_);
    for (const auto& dev : rootDevices_) {
        const size_t o = static_cast<size_t>(dev.portBase);
        if (dev.kind != DeviceKind::OpAmp || Z_[o * k + o] == 0.0)
            continue;
        // Positive feedback: the output's own swing moves its input difference the same way, so it switches.
        if ((Z_[(o + 1) * k + o] - Z_[(o + 2) * k + o]) / Z_[o * k + o] > 0.0) {
            latches_.push_back({dev.compIndex, o, 1, 1, false, false, 0.0});
            opAmpAlpha_[dev.compIndex] = 0.0;
        }
    }
    if (latches_.empty())
        return;
    transferTau_ = T_;
    const size_t caps = comp_.cap.size(), amps = opAmps_.size();
    capPorts_.assign(caps, 0);
    for (int j = 0; j < P_; ++j)
        if (net_.capOf[static_cast<size_t>(j)] >= 0)
            capPorts_[static_cast<size_t>(net_.capOf[static_cast<size_t>(j)])] = j;
    for (auto* v : {&capVolts_, &capFrom_, &capPrior_, &spanVolts_, &spanAmps_})
        v->assign(caps, 0.0);
    spanVp_.assign(amps, 0.0);
    vpFrom_.assign(amps, 0.0);
    spanVv_.assign(k, 0.0);
    spanIi_.assign(k, 0.0);
    detectExactSection();
}

void EngineStep::resetSwitchLatches() noexcept {
    for (auto& l : latches_) {
        const OpAmpModel& oa = opAmps_[l.amp];
        l.dir = l.dirFrom = opAmpVp_[l.amp] >= 0.5 * (oa.railHigh() + oa.railLow()) ? 1 : -1;
        l.moving = l.movingFrom = !atRail(l, opAmpVp_[l.amp]);
    }
    if (!latches_.empty() || exact_)
        std::copy(capState_.begin(), capState_.end(), capVolts_.begin());
    resetExactSection();
}

bool EngineStep::atRail(const SwitchLatch& latch, double vp) const noexcept {
    const OpAmpModel& oa = opAmps_[latch.amp];
    return std::abs(vp - (latch.dir > 0 ? oa.railHigh() : oa.railLow())) <= 1e-9 * (oa.railHigh() - oa.railLow());
}

// Latched circuits always take the joint Newton, which needs only the transfer and its reduced impedance, so a
// sub-step skips the root-group refresh that dominates a full rebuild.
void EngineStep::setStepLength(double tau) {
    if (tau == transferTau_)
        return;
    transferTau_ = tau;
    const double rate = tau == T_ ? fs_ : 1.0 / tau;
    for (size_t k = 0; k < capPorts_.size(); ++k)
        net_.eG[static_cast<size_t>(capPorts_[k])] = 2.0 * comp_.cap[k].second / tau;
    for (size_t i = 0; i < opAmps_.size(); ++i) {
        opAmpAlpha_[i] = OpAmpEngineLaw::alpha(opAmps_[i], rate);
        opAmpMaxDv_[i] = OpAmpEngineLaw::maxDv(opAmps_[i], rate);
    }
    auto context = makeTransferContext();
    engine::DenseTransfer::rebuildLinear(context);
    refreshSparseTransfer();
    compileZred();
}

// One trapezoid sub-step of length tau from the span state: the capacitor waves are rebuilt at tau's port
// resistance from the voltage and current the last sub-step ended on, which is what makes it a split, not a blend.
bool EngineStep::solveSpan(double tau, bool adjustedTransfer, int maxIter, double tol) {
    spanTau_ = tau;
    setStepLength(tau);
    for (size_t k = 0; k < capPorts_.size(); ++k)
        capState_[k] = spanVolts_[k] + tau / (2.0 * comp_.cap[k].second) * spanAmps_[k];
    std::copy(spanVp_.begin(), spanVp_.end(), opAmpVp_.begin());
    // Held, a latch is its rail; on the move, its own pole and slew, which a sub-step this short solves without a fold.
    for (const auto& l : latches_)
        opAmpAlpha_[l.amp] = l.moving ? OpAmpEngineLaw::alpha(opAmps_[l.amp], 1.0 / tau) : 0.0;
    std::copy(spanVv_.begin(), spanVv_.end(), vv_.begin());
    std::copy(spanIi_.begin(), spanIi_.end(), ii_.begin());
    assembleDrive();
    openCircuitVoltages(adjustedTransfer);
    solveRootsNewtonPass(maxIter, tol, false, true);
    reconstructNodes(adjustedTransfer);
    return lastConverged_;
}

void EngineStep::commitSpan() {
    for (size_t k = 0; k < capPorts_.size(); ++k) {
        const size_t j = static_cast<size_t>(capPorts_[k]);
        const double v = acrossPort(j, node_) + eoff_[j];
        spanAmps_[k] = (v - capState_[k]) * 2.0 * comp_.cap[k].second / spanTau_;
        spanVolts_[k] = v;
    }
    for (const auto& dev : rootDevices_) {
        if (dev.kind != DeviceKind::OpAmp)
            continue;
        const size_t ci = dev.compIndex, o = static_cast<size_t>(dev.portBase);
        spanVp_[ci] = OpAmpEngineLaw::sourceVoltage(opAmps_[ci], vv_[o + 1] - vv_[o + 2], opAmpVp_[ci], opAmpAlpha_[ci],
                                                    opAmpMaxDv_[ci], false, nullptr);
    }
    std::copy(vv_.begin(), vv_.end(), spanVv_.begin());
    std::copy(ii_.begin(), ii_.end(), spanIi_.begin());
}

// Fixed-step event location as EMT power-electronics simulators and Simulink do it: a held latch whose drive changed
// sign is located by regula falsi on that drive, the step is solved to the crossing, and the step goes on from there.
// Once a sample splits it marches in short trapezoid sub-steps, and while a latch moves between its rails in steps short
// enough for its own pole and slew, so its regeneration and a diode switching inside a reset are integrated, not
// jumped. A reset shorter than a sample flips the same latch twice, so this runs to the sample end, at most `maxSpans`.
void EngineStep::splitAtSwitchEvents(bool adjustedTransfer, int maxIter, double tol) {
    constexpr int maxSpans = 128, perSample = 16, perSweep = 16;
    constexpr double settled = 1e-3;
    const auto drive = [](const SwitchLatch& l, const std::vector<double>& v) { return l.dir * (v[l.port + 1] - v[l.port + 2]); };
    const auto crossed = [](double from, double to) { return (from > 0.0 && to <= 0.0) || (from <= 0.0 && to < 0.0); };
    bool event = false;
    for (auto& l : latches_) {
        l.g = drive(l, vvSafe_);
        event = event || l.moving || crossed(l.g, latchDrive(l));
    }
    if (!event)
        return;
    split_ = true;
    std::copy(vpFrom_.begin(), vpFrom_.end(), spanVp_.begin());
    std::copy(capState_.begin(), capState_.end(), capFrom_.begin());
    std::copy(vvSafe_.begin(), vvSafe_.end(), spanVv_.begin());
    std::copy(iiSafe_.begin(), iiSafe_.end(), spanIi_.begin());
    for (size_t k = 0; k < capPorts_.size(); ++k) {
        spanVolts_[k] = capVolts_[k];
        spanAmps_[k] = (capState_[k] - capVolts_[k]) * 2.0 * comp_.cap[k].second / T_;
    }
    const long long revision = linearRebuilds_;
    double t = 0.0;
    bool ok = true;
    for (int spans = 0; ok && t < 1.0 - 1e-12; ++spans) {
        double length = spans + 1 >= maxSpans ? 1.0 - t : std::min(1.0 - t, 1.0 / perSample);
        for (const auto& l : latches_) {
            const OpAmpModel& oa = opAmps_[l.amp];
            if (l.moving && spans + 1 < maxSpans)
                length = std::min({length, (oa.railHigh() - oa.railLow()) / (oa.slewRate * 1e6 * T_) / perSweep,
                                   fs_ / (std::numbers::pi * oa.audioGainBandwidth())});
        }
        ok = solveSpan(length * T_, adjustedTransfer, maxIter, tol);
        SwitchLatch* flipped = nullptr;
        double at = t + length;
        for (auto& l : latches_) {
            const double end = latchDrive(l);
            if (l.moving || !crossed(l.g, end))
                continue;
            const double guess = l.g > 0.0 ? t + length * l.g / (l.g - end) : t;
            if (guess < at || !flipped) {
                at = guess;
                flipped = &l;
            }
        }
        if (ok && flipped && at > t) {
            // Illinois regula falsi inside the sub-step.
            double lo = t, gLo = flipped->g, hi = t + length, gHi = latchDrive(*flipped);
            for (int pass = 0, side = 0; ok; ++pass) {
                ok = solveSpan((at - t) * T_, adjustedTransfer, maxIter, tol);
                const double g = latchDrive(*flipped);
                if (g > 0.0) {
                    lo = at;
                    gLo = g;
                    gHi *= side > 0 ? 0.5 : 1.0;
                    side = 1;
                } else {
                    hi = at;
                    gHi = g;
                    gLo *= side < 0 ? 0.5 : 1.0;
                    side = -1;
                }
                if (hi - lo < settled * length || pass == 7)
                    break;
                at = std::clamp(lo + (hi - lo) * gLo / (gLo - gHi), lo + 0.05 * (hi - lo), hi - 0.05 * (hi - lo));
            }
        }
        if (!ok)
            break;
        if (at > t)
            commitSpan();
        t = at;
        for (auto& l : latches_) {
            if (&l == flipped) {
                l.dir = -l.dir;
                l.moving = true;
            } else if (l.moving) {
                const OpAmpModel& oa = opAmps_[l.amp];
                l.dir = spanVp_[l.amp] >= 0.5 * (oa.railHigh() + oa.railLow()) ? 1 : -1;
                l.moving = !atRail(l, spanVp_[l.amp]);
            }
            l.g = drive(l, spanVv_);
        }
    }
    if (ok) {
        // finishStep turns this wave into the full step's state for the voltage and current the split ended on.
        for (size_t k = 0; k < capPorts_.size(); ++k)
            capState_[k] = spanVolts_[k] - T_ / (2.0 * comp_.cap[k].second) * spanAmps_[k];
    }
    lastConverged_ = ok;
    setStepLength(T_);
    for (const auto& l : latches_)
        opAmpAlpha_[l.amp] = 0.0;
    // The full step's transfer is rebuilt bit for bit, so plans made on it stay valid.
    linearRebuilds_ = revision;
    vvPrev_ = vv_;
    vvPrev2_ = vv_;
}

const std::vector<double>& EngineStep::finishLatchedStep(const double* sourceValues, size_t sourceCount,
                                                         std::chrono::steady_clock::time_point phaseTime) {
    if (latches_.empty() && !exact_)
        return finishStep(sourceValues, sourceCount, phaseTime);
    std::copy(capState_.begin(), capState_.end(), capPrior_.begin());
    const auto& out = finishStep(sourceValues, sourceCount, phaseTime);
    if (lastStateRejected_) {
        if (split_)
            std::copy(capFrom_.begin(), capFrom_.end(), capState_.begin());
        std::copy(vpFrom_.begin(), vpFrom_.end(), opAmpVp_.begin());
        for (auto& l : latches_) {
            l.dir = l.dirFrom;
            l.moving = l.movingFrom;
        }
        return out;
    }
    for (size_t k = 0; k < capVolts_.size(); ++k)
        capVolts_[k] = 0.5 * (capState_[k] + capPrior_[k]);
    if (split_)
        std::copy(spanVp_.begin(), spanVp_.end(), opAmpVp_.begin());
    return out;
}

void EngineStep::assembleDrive() noexcept {
    // Direct assembly of live columns into w_, completely bypassing intermediate b_ vector.
    const double* LIVEWDF_RESTRICT eoffData = eoff_.data();
    double* LIVEWDF_RESTRICT uData = u_.data();
    const double* LIVEWDF_RESTRICT capData = capState_.data();
    const double* LIVEWDF_RESTRICT indData = indState_.data();
    double* LIVEWDF_RESTRICT wData = w_.data();
    for (int t = 0; t < nLive_; ++t) {
        const auto& lc = liveColInfo_[static_cast<size_t>(t)];
        double b = 0.0;
        if (lc.capIdx >= 0)
            b = capData[lc.capIdx];
        else if (lc.indIdx >= 0)
            b = -indData[lc.indIdx];
        wData[t] = b - eoffData[lc.portIdx];
    }

    // u = Xe * w via partitioned sparse rows. Degree 0 rows stay 0 from memset.
    // Degree 1 and 2 rows avoid inner-loop setup and branch checks.
    std::memset(uData, 0, (static_cast<size_t>(N_) + 1) * sizeof(double));
    if (networkFactors_.active) {
        networkFactors_.apply(wData, uData);
    } else {
        for (const auto& e : xeRows1_) {
            uData[e.node] = e.val * wData[e.col];
        }
        for (const auto& e : xeRows2_) {
            uData[e.node] = e.val0 * wData[e.col0] + e.val1 * wData[e.col1];
        }
        const bool packed = plays(route::packed) && hasPackedDrivePlan();
        if (packed)
            detail::assignDrivePanels(packedDrive_.panels.data(), packedDrive_.panels.size(),
                packedDrive_.nodes.data(), packedDrive_.values.data(), xeCols_.data(), wData, uData);
        const auto& remaining = packed ? packedDrive_.remaining : xeRowsN_;
        if (!remaining.empty()) {
            const int* LIVEWDF_RESTRICT xeCols = xeCols_.data();
            const double* LIVEWDF_RESTRICT xeVals = xeVals_.data();
            for (const auto& e : remaining) {
                double s = 0.0;
                for (int idx = e.start; idx < e.end; ++idx)
                    s += xeVals[idx] * wData[xeCols[idx]];
                uData[e.node] = s;
            }
        }
    }
}

void EngineStep::openCircuitVoltages(bool adjustedTransfer) noexcept {
    double* LIVEWDF_RESTRICT uData = u_.data();
    const double* LIVEWDF_RESTRICT roffData = roff_.data();
    for (const auto& e : isrcRows_)
        uData[e.node] -= e.val * isCur_[static_cast<size_t>(e.src)];

    // Live knob changes correct the same base Xe transfer after evaluating it.
    if (adjustedTransfer)
        adjustableTransfer_.correctOpenCircuit(eoff_.data(), uData);

    double* LIVEWDF_RESTRICT vOcData = vOc_.data();
    for (int r = 0; r < K_; ++r) {
        const auto& rp = rootPortInfo_[static_cast<size_t>(r)];
        vOcData[r] = (uData[rp.a] - uData[rp.b]) + roffData[r];
    }
}

void EngineStep::reconstructNodes(bool adjustedTransfer) noexcept {
    double* LIVEWDF_RESTRICT nodeData = node_.data();
    std::memcpy(nodeData, u_.data(), static_cast<size_t>(N_) * sizeof(double));
    if (K_ > 0) {
        const double* LIVEWDF_RESTRICT iiData = ii_.data();
        if (!rootPanels_.empty())
            detail::runtimeKernels().subtractTransferPanels(rootPanels_.data(), rootPanels_.size(),
                rootPanelValues_.data(), xrCols_.data(), iiData, nodeData);
        for (const auto& e : xrRows1_) {
            nodeData[e.node] -= e.val * iiData[e.col];
        }
        for (const auto& e : xrRows2_) {
            nodeData[e.node] -= e.val0 * iiData[e.col0];
            nodeData[e.node] -= e.val1 * iiData[e.col1];
        }
        if (!xrRowsN_.empty()) {
            const int* LIVEWDF_RESTRICT xrCols = xrCols_.data();
            const double* LIVEWDF_RESTRICT xrVals = xrVals_.data();
            for (const auto& e : xrRowsN_) {
                double s = 0.0;
                for (int idx = e.start; idx < e.end; ++idx)
                    s += xrVals[idx] * iiData[xrCols[idx]];
                nodeData[e.node] -= s;
            }
        }
    }
    if (adjustedTransfer && K_ > 0)
        adjustableTransfer_.correctLoadedNodes(ii_.data(), rootLayout_.nodeCol, nodeData);
}

// The routes over the generic root solve, in the order they are tried; the first that solves takes the sample.
bool EngineStep::solveRootByRoute(int maxIter, double tol) noexcept {
    if (plays(route::junction) && tryLoadedJunctionRoot()) return true;
    if (plays(route::motion) && tryAffineMotion(tol)) return true;
    if (plays(route::plan) && tryCompiledRoot(maxIter, tol)) return true;
    return plays(route::triode) && tryTriodePreview();
}

const std::vector<double>& EngineStep::step(const double* sourceValues, std::size_t sourceCount,
                                            int maxIter, double tol) {
    modeTol_ = tol;
    if (!heldRails_.empty()) {
        heldSources_.assign(sourceValues, sourceValues + sourceCount);
        for (const auto& h : heldRails_)
            if (h.source < sourceCount) heldSources_[h.source] = h.volts;
        sourceValues = heldSources_.data();
    }
    if (oneSolve_.armed)
        tallyOneSolve();
    // Limit the error in the port voltages while evaluating all tube currents.
    if (landsPowerTubes())
        tol = std::max(tol, policy_.powerTubeStop);

    newtonIters_ = 0;
    deviceEvals_ = 0;
    lineTrials_ = 0;
    limitHits_ = 0;
    gridLimitHits_ = 0;
    keptBest_ = false;
    lastBlockFallback_ = false;
    lastStateRejected_ = false;
    lastAborted_ = false;
    // A converged solve would otherwise keep starting samples past the deadline; a recovery waits for the next block.
    if (deadline_ != deadline_.max() && blockBound() && std::chrono::steady_clock::now() >= deadline_) {
        lastAborted_ = lastStateRejected_ = true;
        lastConverged_ = false;
        ++aborts_;
        return node_;
    }
    lastMaxNodeIndex_ = -1;
    lastMaxNodeVolts_ = 0.0;
    lastRejectNodeIndex_ = -1;
    lastRejectNodeVolts_ = 0.0;

    // If the same state keeps failing, restoring it has become the wrong
    // repair: every sample repeats the same doomed warm-start search. Re-
    // anchor to the DC operating point after a sustained stall and solve
    // the current sample from there. This recovery runs only after
    // consecutive rejected samples, not on normal switch changes.
    if (consecutiveStateRejects_ >= 8 && blockEvals_ < blockCap_) {
        consecutiveStateRejects_ = 0;
        recoverOperatingPoint();
        ++recoveries_;
        newtonIters_ = 0;
        deviceEvals_ = 0;
        lineTrials_ = 0;
        limitHits_ = 0;
        gridLimitHits_ = 0;
        lastStateRejected_ = false;
        lastMaxNodeIndex_ = -1;
        lastMaxNodeVolts_ = 0.0;
        lastRejectNodeIndex_ = -1;
        lastRejectNodeVolts_ = 0.0;
    }
    evalCap_ = blockCap_ - blockEvals_;

    split_ = false;
    if (!latches_.empty()) {
        std::copy(opAmpVp_.begin(), opAmpVp_.end(), vpFrom_.begin());
        for (auto& l : latches_) {
            l.dirFrom = l.dir;
            l.movingFrom = l.moving;
        }
    }

    // Remember the last accepted state. A switch or relay is a step change
    // in the linear network; Newton can return a far, non-physical iterate
    // on that sample. The solver reports the miss through `lastConverged_`,
    // but the state was committed anyway, so one bad sample poisoned every
    // later one (the output climbed, the CPU stayed at max iterations).
    // These snapshots make rejection a restore, not a re-solve.
    if (K_ > 0) {
        std::memcpy(vvSafe_.data(), vv_.data(), static_cast<size_t>(K_) * sizeof(double));
        std::memcpy(iiSafe_.data(), ii_.data(), static_cast<size_t>(K_) * sizeof(double));
    }
    std::memcpy(nodeSafe_.data(), node_.data(), static_cast<size_t>(N_) * sizeof(double));

    using clk = std::chrono::steady_clock;
    clk::time_point tPhase{};
    if (profileOn_) {
        tPhase = clk::now();
        ++prof_.samples;
    }
    const auto tock = [&](double& acc) {
        if (profileOn_) {
            const auto now = clk::now();
            acc += std::chrono::duration<double>(now - tPhase).count();
            tPhase = now;
        }
    };

    // Only a port a source reaches has an offset that moves. The rest keep
    // what `allocateBuffers` seeded (eoff/roff = their constant part),
    // which is the value these loops used to rewrite on every sample.
    const double* LIVEWDF_RESTRICT svData = sourceValues;
    const size_t svSize = sourceCount;
    double* LIVEWDF_RESTRICT eoffData = eoff_.data();
    for (const auto& u : coupledOffsets_) {
        double s = u.c0;
        if (u.nCoef == 1) {
            if (static_cast<size_t>(u.idx0) < svSize)
                s += u.c1 * svData[u.idx0];
        } else if (u.nCoef == 2) {
            if (static_cast<size_t>(u.idx0) < svSize)
                s += u.c1 * svData[u.idx0];
            if (static_cast<size_t>(u.idx1) < svSize)
                s += u.c2 * svData[u.idx1];
        } else if (u.nCoef > 2) {
            s = net_.eoffAff[static_cast<size_t>(u.targetIdx)].eval(svData, svSize);
        }
        eoffData[u.targetIdx] = s;
    }

    double* LIVEWDF_RESTRICT roffData = roff_.data();
    for (const auto& u : coupledRoots_) {
        double s = u.c0;
        if (u.nCoef == 1) {
            if (static_cast<size_t>(u.idx0) < svSize)
                s += u.c1 * svData[u.idx0];
        } else if (u.nCoef == 2) {
            if (static_cast<size_t>(u.idx0) < svSize)
                s += u.c1 * svData[u.idx0];
            if (static_cast<size_t>(u.idx1) < svSize)
                s += u.c2 * svData[u.idx1];
        } else if (u.nCoef > 2) {
            s = net_.roffAff[static_cast<size_t>(u.targetIdx)].eval(svData, svSize);
        }
        roffData[u.targetIdx] = s;
    }

    if (nIsrc_ > 0) {
        for (int k = 0; k < nIsrc_; ++k) {
            const size_t slot = static_cast<size_t>(nsrc_ + k);
            isCur_[static_cast<size_t>(k)] =
                slot < svSize ? svData[slot]
                              : comp_.isrc[static_cast<size_t>(k)].second.dc;
        }
        for (const auto& bbd : bucketBrigades_)
            isCur_[bbd.outputCurrentIndex] = bbd.delay.outputCurrent();
        for (const auto& rms : rmsDetectors_)
            isCur_[rms.outputCurrentIndex] = rms.detector.outputCurrent();
    }

    if (oneSolve_.armed && oneSolveDue(oneSolve_.clock++) && !exact_ && K_ > 0 && !lampFolded()) {
        const bool adjusted = hasAdjustedLiveTransfer();
        assembleDrive();
        openCircuitVoltages(adjusted);
        static const bool control = std::getenv("LIVEWDF_ONE_SOLVE_FORM") && std::string_view(std::getenv("LIVEWDF_ONE_SOLVE_FORM")) == "control";
        if (control)
            stepControlSecant();
        else
            stepOneSolve();
        reconstructNodes(adjusted);
        return finishLatchedStep(sourceValues, sourceCount, tPhase);
    }
    oneSolve_.lastCheap = false;
    if (exact_ && stepExactSection()) {
        tock(prof_.solve);
        return finishLatchedStep(sourceValues, sourceCount, tPhase);
    }
    if (plays(route::affine) && tryAffineNodes(sourceValues, sourceCount, tol)) {
        tock(prof_.solve);
        return finishLatchedStep(sourceValues, sourceCount, tPhase);
    }
    const bool adjustedTransfer = hasAdjustedLiveTransfer();
    assembleDrive();
    tock(prof_.offsets);
    openCircuitVoltages(adjustedTransfer);
    double* LIVEWDF_RESTRICT vOcData = vOc_.data();
    tock(prof_.network);
    const bool folded = lampFolded();
    if (folded) {
        auto& L = lamp_;
        if (L.foldedControls != liveControlRevision()) {
            foldLamp();
        }
        // Held part solved with the circuit; the swing on top reads the other ports' currents one sample late.
        const size_t r = size_t(L.port);
        const double held = 1.0 / (Z_[r * K_ + r] + L.held);
        double open = vOcData[r];
        for (int c = 0; c < K_; ++c)
            open -= c == int(r) ? 0.0 : Z_[r * K_ + c] * ii_[size_t(c)];
        L.drive = held * vOcData[r] + (1.0 / (Z_[r * K_ + r] + ctrlResValues_[size_t(L.watch)]) - held) * open;
        for (int p = 0; p < K_; ++p)
            vOcData[p] -= p == int(r) ? 0.0 : Z_[size_t(p) * K_ + r] * L.drive;
    }

    const long long fallbacksBefore = blockFallbacks_;
    plainBjtsActive_ = policy_.plainBjts && plainBjtsRevision_ == linearRebuilds();
    const bool routed = !folded && solveRootByRoute(maxIter, tol);
    if (K_ > 0 && !routed) {
        if (folded || !latches_.empty())
            solveRootsNewton(maxIter, tol);
        else if (explicitRootsActive_ && !adjustedTransfer)
            solveRootGroups(maxIter, tol);
        else if ((explicitRootsActive_ || blockRoots() || !lamp_.alone.empty()) && blockFallbackCooldown_ == 0)
            solveRootBlocks(maxIter, tol, slowLagActive(), adjustedTransfer);
        else
            solveRootsNewton(maxIter, tol);
    } else if (K_ == 0) {
        lastConverged_ = true;
        lastResidual_ = 0.0;
        keptBest_ = false;
        newtonIters_ = 0;
        deviceEvals_ = 0;
    }
    // A comparator past its fold: the root on the rail it held is gone, and Newton started there cannot leave the
    // clamp. As switched-circuit simulators iterate a switch's state, start once more with it on its other rail.
    if (K_ > 0 && !lastConverged_ && !folded && !latches_.empty() && seedOtherRails()) {
        solveRootsNewtonPass(maxIter, tol, false, true);
        if (lastConverged_)
            vvPrev_ = vv_;
    }
    // SPICE's source stepping within one sample: a solve that failed from its seed walks the drive
    // from the one the last accepted root solves to this sample's, each step seeding the next. It
    // runs where its cost is bounded, before a deadline or offline.
    const bool bounded = deadline_ != deadline_.max() && blockBound();
    if (K_ > 0 && !lastConverged_ && !folded && (bounded || unboundedRetry_) && deviceEvals_ < evalCap_) {
        constexpr int steps = 4;
        for (int r = 0; r < K_; ++r) {
            double start = vvSafe_[static_cast<size_t>(r)];
            for (int c = 0; c < K_; ++c)
                start += Z_[static_cast<size_t>(r) * K_ + c] * iiSafe_[static_cast<size_t>(c)];
            vOcStart_[static_cast<size_t>(r)] = start;
        }
        vOcTarget_ = vOc_;
        vv_ = vvSafe_;
        vvPrev_ = vvSafe_;
        int s = 1;
        for (; s <= steps; ++s) {
            if (bounded && std::chrono::steady_clock::now() >= deadline_)
                break;
            for (int r = 0; r < K_; ++r) {
                const double start = vOcStart_[static_cast<size_t>(r)], target = vOcTarget_[static_cast<size_t>(r)];
                vOc_[static_cast<size_t>(r)] = s == steps ? target : start + s * (target - start) / steps;
            }
            solveRootsNewtonPass(maxIter, tol, false, true);
            if (!lastConverged_)
                break;
        }
        vOc_ = vOcTarget_;
        lastConverged_ = lastConverged_ && s > steps;
        if (lastConverged_)
            vvPrev_ = vv_;
    }
    if (folded) {
        auto& L = lamp_;
        const size_t r = size_t(L.port);
        double i = L.drive;
        for (int c = 0; c < K_; ++c)
            i -= c == int(r) ? 0.0 : Z_[r * K_ + c] * ii_[size_t(c)] / (Z_[r * K_ + r] + L.held);
        ii_[r] = i;
        vv_[r] = i * ctrlResValues_[size_t(L.watch)];
    }
    if (lamp_.length)
        stepLampReplay();
    tock(prof_.solve);

    // A block that had to fall back is not paying for itself. Spend a few
    // samples on the joint Newton reference before trying the partition
    // again; this is bounded and cannot disable the block path forever.
    if (blockFallbacks_ > fallbacksBefore &&
        (lastBlockSolveFailed_ || !policy_.retryClosedTriodes || nTri_ == 0 || !allClosedFormBlocks_))
        blockFallbackCooldown_ = blockFallbackCooldownLimit_;
    else if (blockFallbackCooldown_ > 0)
        --blockFallbackCooldown_;

    // Reconstruct the nodes before committing any state. A solved state
    // that is not a voltage this circuit can hold is a failed solve, not
    // audio: the supply rails are under 500 V, and the reactive plate load
    // stays under 2 kV even on a switch transient. A megavolt iterate used
    // to be written straight into the capacitor/inductor state, so the next
    // sample started from it and never recovered. Reject it, restore the
    // last accepted state, and let the next sample solve again from there.
    reconstructNodes(adjustedTransfer);
    if (!latches_.empty() && lastConverged_ && !folded)
        splitAtSwitchEvents(adjustedTransfer, maxIter, tol);
    return finishLatchedStep(sourceValues, sourceCount, tPhase);
}

const std::vector<double>& EngineStep::finishStep(const double* sourceValues, size_t sourceCount,
                                                   std::chrono::steady_clock::time_point phaseTime) {
    const auto tock = [&](double& phase) {
        if (profileOn_)
            phase += std::chrono::duration<double>(std::chrono::steady_clock::now() - phaseTime).count();
    };
    const double* nodeData = node_.data();
    const double* eoffData = eoff_.data();
    lastAborted_ = deadline_ == deadline_.min() ||
        (!lastConverged_ && deadline_ != deadline_.max() && std::chrono::steady_clock::now() >= deadline_);
    // Past the work cap the last iterate is the sample's answer, as long as it passes the range checks below.
    const bool capped = deviceEvals_ >= evalCap_;
    capped_ += capped;
    blockEvals_ += deviceEvals_;
    evalCap_ = kNoCap;
    bool stateOk = !lastAborted_ && (capped || stateAcceptable());
    if (stateOk) {
        double maxVolts = 0.0;
        int maxIndex = -1;
        const double maxLimit = lim_.maxNodeVolts;
        for (int n = 0; n < N_; ++n) {
            const double v = nodeData[n];
            const double av = std::abs(v);
            if (av > maxVolts) {
                maxVolts = av;
                maxIndex = n;
            }
            if (!(av <= maxLimit)) {
                lastRejectNodeIndex_ = n;
                lastRejectNodeVolts_ = v;
                stateOk = false;
                break;
            }
        }
        lastMaxNodeVolts_ = maxVolts;
        lastMaxNodeIndex_ = maxIndex;
    }
    for (int k = 0; stateOk && k < K_; ++k) {
        if (!(std::abs(vv_[static_cast<size_t>(k)]) <= 1e12) ||
            !(std::abs(ii_[static_cast<size_t>(k)]) <= 1e12))
            stateOk = false;
    }
    if (!stateOk) {
        // Without a range violation, name the node the failed solve moved furthest.
        if (lastRejectNodeIndex_ < 0)
            for (int n = 0; n < N_; ++n)
                if (lastRejectNodeIndex_ < 0 || std::abs(node_[n] - nodeSafe_[n]) >
                                                    std::abs(node_[lastRejectNodeIndex_] - nodeSafe_[lastRejectNodeIndex_]))
                    lastRejectNodeIndex_ = n;
        if (K_ > 0) {
            std::memcpy(vv_.data(), vvSafe_.data(), static_cast<size_t>(K_) * sizeof(double));
            std::memcpy(ii_.data(), iiSafe_.data(), static_cast<size_t>(K_) * sizeof(double));
        }
        std::memcpy(node_.data(), nodeSafe_.data(), static_cast<size_t>(N_) * sizeof(double));
        // The failed pass also moved the warm-start history. Reset it to
        // the last accepted root; the next sample must not extrapolate from
        // a rejected iterate.
        vvPrev_ = vvSafe_;
        vvPrev2_ = vvSafe_;
        lastConverged_ = false;
        lastStateRejected_ = true;
        if (lastAborted_) {
            ++aborts_;
        } else {
            ++stateRejections_;
            ++consecutiveStateRejects_;
        }
        tock(prof_.post);
        return node_;
    }

    // Commit the op-amp dominant-pole state for the next sample. This is
    // the same backward-Euler expression the device law used during the
    // solve, evaluated at the accepted root voltages; recomputing it here
    // (rather than reading it out of the law) keeps one definition of the
    // pole in `OpAmpEngineLaw`.
    for (const auto& dev : rootDevices_) {
        if (dev.kind != DeviceKind::OpAmp)
            continue;
        const size_t ci = dev.compIndex;
        const int o = dev.portBase;
        const OpAmpModel& oa = opAmps_[ci];
        const double vDiff = vv_[static_cast<size_t>(o + 1)] -
                             vv_[static_cast<size_t>(o + 2)];
        double unused = 0.0;
        opAmpVp_[ci] = OpAmpEngineLaw::sourceVoltage(
            oa, vDiff, opAmpVp_[ci], opAmpAlpha_[ci], opAmpMaxDv_[ci],
            false, &unused);
    }

    if (powerSagEnabled_) {
        for (const auto& dev : rootDevices_) {
            if (dev.kind != DeviceKind::OpAmp)
                continue;
            const size_t ci = dev.compIndex;
            if (ci >= opAmpSagActive_.size() || !opAmpSagActive_[ci])
                continue;
            const int o = dev.portBase;
            const double iOut = opAmps_[ci].physicalOutputCurrent(
                vv_[static_cast<size_t>(o)], ii_[static_cast<size_t>(o)]);
            const double iPos = std::max(0.0, iOut);
            const double iNeg = std::max(0.0, -iOut);
            const double vPos = opAmpPsuPos_[ci].tick(iPos);
            const double vNeg = opAmpPsuNeg_[ci].tick(iNeg);
            opAmps_[ci].setVRails(vPos, vNeg);
        }
    }

    // Optical response is slower than one sample. Read the accepted
    // electrical state, then update the LDRs for the next root solve.
    for (auto& photo : photoresistors_) {
        double target;
        if (plays(route::optical) && sharedLamps_) {
            // Cells illuminated by the same lamp still have independent time constants.
            auto& lamp = photoresistors_[photo.lamp];
            if (&lamp == &photo) {
                const auto& control = *circuit_.ctrlRes[photo.index].photo;
                lamp.illumination = control.illumination(
                    latchedPhotoVolts(lamp, control, photoSenseVoltage(photo, node_, sourceValues, sourceCount)));
            }
            target = photo.dark + photo.span * lamp.illumination;
        } else {
            target = photoTargetConductance(photo, node_, sourceValues, sourceCount);
        }
        double& ohms = ctrlResValues_[photo.index];
        const double conductance = 1.0 / ohms;
        const double mix = target > conductance ? photo.attack : photo.release;
        ohms = 1.0 / (conductance + mix * (target - conductance));
    }
    updateVcas(node_, sourceValues, sourceCount);
    updateOtas(node_, sourceValues, sourceCount);
    // Commit the sampled charge only after the electrical solve has been
    // accepted. The BBD's held output then drives the next solve.
    for (auto& bbd : bucketBrigades_)
        bbd.delay.step(bbd.input.voltage(node_, sourceValues, sourceCount),
                       bbd.clock.voltage(node_, sourceValues, sourceCount), T_);

    for (auto& rms : rmsDetectors_)
        rms.detector.step(rms.input.voltage(node_, sourceValues, sourceCount));

    stepHeldRails();
    // Incident waves, then store the reactive states for the next sample.
    // Direct pre-compiled updates avoid acrossPort indirections and branch checks.
    double* LIVEWDF_RESTRICT capStateData = capState_.data();
    for (const auto& u : capBoth_) {
        const double vPort = (nodeData[u.epA] - nodeData[u.epB]) + eoffData[u.portIdx];
        capStateData[u.capIdx] = 2.0 * vPort - capStateData[u.capIdx];
    }
    for (const auto& u : capToGnd_) {
        const double vPort = nodeData[u.ep] + eoffData[u.portIdx];
        capStateData[u.capIdx] = 2.0 * vPort - capStateData[u.capIdx];
    }
    for (const auto& u : capFromGnd_) {
        const double vPort = eoffData[u.portIdx] - nodeData[u.ep];
        capStateData[u.capIdx] = 2.0 * vPort - capStateData[u.capIdx];
    }
    for (const auto& u : capZero_) {
        const double vPort = eoffData[u.portIdx];
        capStateData[u.capIdx] = 2.0 * vPort - capStateData[u.capIdx];
    }

    double* LIVEWDF_RESTRICT indStateData = indState_.data();
    for (const auto& u : indBoth_) {
        const double vPort = (nodeData[u.epA] - nodeData[u.epB]) + eoffData[u.portIdx];
        indStateData[u.indIdx] = 2.0 * vPort + indStateData[u.indIdx];
    }
    for (const auto& u : indToGnd_) {
        const double vPort = nodeData[u.ep] + eoffData[u.portIdx];
        indStateData[u.indIdx] = 2.0 * vPort + indStateData[u.indIdx];
    }
    for (const auto& u : indFromGnd_) {
        const double vPort = eoffData[u.portIdx] - nodeData[u.ep];
        indStateData[u.indIdx] = 2.0 * vPort + indStateData[u.indIdx];
    }
    for (const auto& u : indZero_) {
        const double vPort = eoffData[u.portIdx];
        indStateData[u.indIdx] = 2.0 * vPort + indStateData[u.indIdx];
    }
    tock(prof_.post);
    consecutiveStateRejects_ = 0;
    return node_;
}

namespace {
struct OneSolveSchedule {
    bool always = false;
    long long n = 0, m = 0;
};

const OneSolveSchedule& oneSolveSchedule() {
    static const OneSolveSchedule schedule = [] {
        OneSolveSchedule s;
        if (const char* e = std::getenv("LIVEWDF_ONE_SOLVE")) {
            s.always = std::string_view(e) == "always";
            if (!s.always && std::sscanf(e, "%lld/%lld", &s.n, &s.m) != 2)
                s.n = s.m = 0;
        }
        return s;
    }();
    return schedule;
}

uint64_t splitmix(uint64_t x) {
    x += 0x9E3779B97F4A7C15ull;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    return x ^ (x >> 31);
}
}  // namespace

void EngineStep::armOneSolve() noexcept {
    static const bool wanted = std::getenv("LIVEWDF_ONE_SOLVE") != nullptr;
    oneSolve_.armed = wanted;
}

bool EngineStep::oneSolveDue(long long clock) const noexcept {
    const auto& s = oneSolveSchedule();
    if (s.always)
        return true;
    if (s.n <= 0 || s.m <= s.n)
        return false;
    const long long start = static_cast<long long>(splitmix(static_cast<uint64_t>(clock / s.m)) % static_cast<uint64_t>(s.m - s.n));
    const long long at = clock % s.m;
    return at >= start && at < start + s.n;
}

// One linear solve per sample: every root port is the conductance its device law has at the last accepted port
// voltages (i/v, the slope within 1 mV of zero, never negative), the network is solved once with those, and exactly
// that current and voltage are committed. At rest i = G v is the device law, so the operating point does not move.
void EngineStep::stepOneSolve() noexcept {
    auto& o = oneSolve_;
    const size_t k = static_cast<size_t>(K_), n = static_cast<size_t>(nRed_);
    o.g.resize(n);
    o.i.assign(k, 0.0);
    o.j.assign(k * k, 0.0);
    const long long evalsBefore = deviceEvals_;
    for (const auto& dev : rootDevices_)
        currentsForDevice(dev, vv_.data(), o.i.data(), o.j.data());
    o.cheapEvals += deviceEvals_ - evalsBefore;
    if (!o.lastCheap) {
        ++o.entries;
        o.sinceEntry = 0;
        for (size_t b = 0; b < n; ++b) {
            const size_t p = static_cast<size_t>(redCol_[b]);
            o.entryMismatch = std::max(o.entryMismatch, std::abs(o.i[p] - ii_[p]));
        }
    }
    // LIVEWDF_ONE_SOLVE_DUMP=<file>: the first cheap sample's network and device law, for a stability analysis.
    if (static const char* dump = std::getenv("LIVEWDF_ONE_SOLVE_DUMP"); dump && o.cheap == 0) {
        if (std::FILE* f = std::fopen(dump, "w")) {
            std::fprintf(f, "%d %d\n", K_, nRed_);
            for (const auto& dev : rootDevices_) {
                const size_t ci = dev.compIndex;
                const std::string name = dev.kind == DeviceKind::Triode && ci < circuit_.tri.size() ? circuit_.tri[ci].name
                    : dev.kind == DeviceKind::Pentode && ci < circuit_.pent.size() ? circuit_.pent[ci].name : "dev" + std::to_string(ci);
                std::fprintf(f, "%d %d %d %s\n", static_cast<int>(dev.kind), dev.portBase, dev.numPorts, name.empty() ? "?" : name.c_str());
            }
            const auto row = [&](const double* x, size_t count) {
                for (size_t c = 0; c < count; ++c) std::fprintf(f, "%.17g ", x[c]);
                std::fprintf(f, "\n");
            };
            for (size_t b = 0; b < n; ++b) std::fprintf(f, "%d ", redCol_[b]);
            std::fprintf(f, "\n");
            row(Z_.data(), k * k);
            row(vOc_.data(), k);
            row(vv_.data(), k);
            row(o.i.data(), k);
            row(o.j.data(), k * k);
            row(ii_.data(), k);
            std::fclose(f);
        }
    }
    constexpr double nearZero = 1e-3;
    for (size_t b = 0; b < n; ++b) {
        const size_t p = static_cast<size_t>(redCol_[b]);
        const double v = vv_[p], g = std::abs(v) > nearZero ? o.i[p] / v : o.j[p * k + p];
        o.g[b] = g > 0.0 && std::isfinite(g) ? g : 0.0;
    }
    for (size_t a = 0; a < n; ++a) {
        const double* z = Z_.data() + static_cast<size_t>(redCol_[a]) * k;
        for (size_t b = 0; b < n; ++b)
            Mr_[a * n + b] = (a == b ? 1.0 : 0.0) + z[redCol_[b]] * o.g[b];
        rN_[a] = vOc_[static_cast<size_t>(redCol_[a])];
    }
    const bool solved = n == 1 ? detail::solve1(Mr_.data(), rN_.data()) : detail::solveData(Mr_.data(), rN_.data(), static_cast<int>(n));
    std::fill(ii_.begin(), ii_.end(), 0.0);
    for (size_t b = 0; b < n; ++b)
        ii_[static_cast<size_t>(redCol_[b])] = o.g[b] * rN_[b];
    for (size_t r = 0; r < k; ++r) {
        double v = vOc_[r];
        const double* z = Z_.data() + r * k;
        for (size_t b = 0; b < n; ++b)
            v -= z[redCol_[b]] * ii_[static_cast<size_t>(redCol_[b])];
        vv_[r] = v;
    }
    vvPrev2_ = vvPrev_;
    vvPrev_ = vv_;
    lastConverged_ = solved;
    lastResidual_ = 0.0;
    ++o.cheap;
    ++o.sinceEntry;
    o.lastCheap = true;
}

// The control-voltage form: each tube's emission is the product of its control voltage at the last accepted state and
// in this sample (triode kP2*q_old*q_new, q = vpk + cg*vgk + c0; pentode each emission hinge h_old*h_new, the knee
// and screen fade from the last state), so grid and plate voltages of this sample stay inside the one linear solve and
// only the conductance is late. Grids: the conducting line itself (triode), the secant (pentode). Fills, for the
// device's ports, the rows i = gc v + i0 over its own ports (gc[port*3 + column - portBase]).
void EngineStep::controlSecant(const RootDevice& dev) noexcept {
    auto& o = oneSolve_;
    const int b = dev.portBase, np = dev.numPorts;
    const double* v = vv_.data() + b;
    double* gc = o.gc.data() + static_cast<size_t>(b) * 3;
    double* i0 = o.i0.data() + b;
    std::fill(gc, gc + np * 3, 0.0);
    std::fill(i0, i0 + np, 0.0);
    for (int r = 0; r < np; ++r)
        o.base[static_cast<size_t>(b + r)] = b;
    if (dev.kind == DeviceKind::Triode) {
        const TriodeModel& m = comp_.of<TriodeDevice>()[dev.compIndex].model;
        const unsigned char pin = triodeDomainPin_[static_cast<size_t>(b)];
        ++deviceEvals_;
        if (pin == 1) {
            gc[0] = 1.0 / (TriodeModel::kShort * Z_[static_cast<size_t>(b) * K_ + b]);
        } else if (const double q = v[0] + m.cg * v[2] + m.c0; pin != 2 && q > 0.0) {
            const double g = m.p.kP2 * q;
            gc[0] = g;
            gc[2] = g * m.cg;
            i0[0] = g * m.c0;
        }
        double slope = 0.0;
        if (const double ig = m.gridCurrent(v[2], slope); ig > 0.0) {
            gc[2 * 3 + 2] = slope;
            i0[2] = ig - slope * v[2];
        }
        return;
    }
    if (dev.kind == DeviceKind::Pentode) {
        const Pentode& pen = pentodes_[dev.compIndex];
        if (pen.modelKind == PentodeModelKind::Reefman && pen.useReefman && pen.reefman.quadric) {
            const QuadricEmission& e = *pen.reefman.quadric;
            const double n = pen.reefman.count, vpk = v[0], vgk = v[1], vsk = v[2];
            const PentodeCurrents c = pen.eval(vgk, vsk, vpk);
            ++deviceEvals_;
            const double g = std::abs(vgk) > 1e-3 && c.ig / vgk >= 0.0 ? c.ig / vgk : c.dig_dvgk;
            gc[1 * 3 + 1] = g > 0.0 && std::isfinite(g) ? g : 0.0;
            if (vsk <= 0.0)
                return;
            const double fade = vsk * vsk / (vsk * vsk + QuadricEmission::screenFade * QuadricEmission::screenFade);
            double ag = 0.0, as = 0.0, a0 = 0.0;
            for (int j = 0; j < 5; ++j)
                if (const double h = vgk + e.av[j] * vsk - e.knot[j]; h > 0.0) {
                    const double w = n * fade * e.coef[j] * h;
                    ag += w;
                    as += w * e.av[j];
                    a0 -= w * e.knot[j];
                }
            const double k = vpk >= 0.0 ? 1.0 / (1.0 + e.beta * vpk) : 1.0;
            const double toPlate = vpk >= 0.0 ? e.plate * (1.0 - k) + e.lambda * vpk : 0.0, toScreen = e.rho + e.sigma * k;
            for (const auto& [row, share] : {std::pair{0, toPlate}, std::pair{2, toScreen}}) {
                gc[row * 3 + 1] = share * ag;
                gc[row * 3 + 2] = share * as;
                i0[row] = share * a0;
            }
            return;
        }
    }
    currentsForDevice(dev, vv_.data(), o.i.data(), o.j.data());
    for (int r = 0; r < np; ++r) {
        const size_t p = static_cast<size_t>(b + r);
        const double g = std::abs(vv_[p]) > 1e-3 ? o.i[p] / vv_[p] : o.j[p * K_ + p];
        gc[r * 3 + r] = g > 0.0 && std::isfinite(g) ? g : 0.0;
    }
}

// Solved for the reduced currents: i = gc (vOc - Z i) + i0, so gc may reach ports the root solve does not carry.
void EngineStep::stepControlSecant() noexcept {
    auto& o = oneSolve_;
    const size_t k = static_cast<size_t>(K_), n = static_cast<size_t>(nRed_);
    o.gc.resize(k * 3);
    o.i0.resize(k);
    o.base.resize(k);
    o.i.resize(k);
    o.j.resize(k * k);
    const long long evalsBefore = deviceEvals_;
    for (const auto& dev : rootDevices_)
        controlSecant(dev);
    o.cheapEvals += deviceEvals_ - evalsBefore;
    if (!o.lastCheap) {
        ++o.entries;
        o.sinceEntry = 0;
    }
    for (size_t a = 0; a < n; ++a) {
        const size_t p = static_cast<size_t>(redCol_[a]), base = static_cast<size_t>(o.base[p]);
        const double* g = o.gc.data() + p * 3;
        double rhs = o.i0[p];
        for (size_t c = 0; c < 3 && base + c < k; ++c)
            rhs += g[c] * vOc_[base + c];
        rN_[a] = rhs;
        for (size_t bcol = 0; bcol < n; ++bcol) {
            double m = a == bcol ? 1.0 : 0.0;
            for (size_t c = 0; c < 3 && base + c < k; ++c)
                m += g[c] * Z_[(base + c) * k + static_cast<size_t>(redCol_[bcol])];
            Mr_[a * n + bcol] = m;
        }
    }
    const bool solved = n == 1 ? detail::solve1(Mr_.data(), rN_.data()) : detail::solveData(Mr_.data(), rN_.data(), static_cast<int>(n));
    std::fill(ii_.begin(), ii_.end(), 0.0);
    for (size_t a = 0; a < n; ++a)
        ii_[static_cast<size_t>(redCol_[a])] = rN_[a];
    for (size_t r = 0; r < k; ++r) {
        double v = vOc_[r];
        const double* z = Z_.data() + r * k;
        for (size_t a = 0; a < n; ++a)
            v -= z[redCol_[a]] * rN_[a];
        vv_[r] = v;
    }
    vvPrev2_ = vvPrev_;
    vvPrev_ = vv_;
    lastConverged_ = solved;
    lastResidual_ = 0.0;
    ++o.cheap;
    ++o.sinceEntry;
    o.lastCheap = true;
}

// LIVEWDF_ONE_SOLVE_POINTS=<file>:<every>: every so many accepted samples, the port voltages with each device's
// control-form rows and Jacobian rows over its own ports (binary doubles); the network goes to <file>.net once.
void EngineStep::dumpOneSolvePoint() noexcept {
    static const char* spec = std::getenv("LIVEWDF_ONE_SOLVE_POINTS");
    auto& o = oneSolve_;
    if (!spec || o.lastCheap || K_ == 0)
        return;
    const std::string_view text(spec);
    const auto colon = text.rfind(':');
    const long long every = std::atoll(spec + colon + 1);
    if (every <= 0 || o.clock % every != 0)
        return;
    const size_t k = static_cast<size_t>(K_);
    if (!o.points) {
        const std::string path(text.substr(0, colon));
        if (std::FILE* f = std::fopen((path + ".net").c_str(), "w")) {
            std::fprintf(f, "%d %d\n", K_, nRed_);
            for (const auto& dev : rootDevices_)
                std::fprintf(f, "%d %d %d dev%zu\n", static_cast<int>(dev.kind), dev.portBase, dev.numPorts, dev.compIndex);
            for (int r : redCol_) std::fprintf(f, "%d ", r);
            std::fprintf(f, "\n");
            for (double z : Z_) std::fprintf(f, "%.17g ", z);
            std::fprintf(f, "\n");
            std::fclose(f);
        }
        o.points = std::fopen(path.c_str(), "wb");
        if (!o.points)
            return;
    }
    o.gc.resize(k * 3);
    o.i0.resize(k);
    o.base.resize(k);
    o.i.resize(k);
    o.j.assign(k * k, 0.0);
    for (const auto& dev : rootDevices_) {
        controlSecant(dev);
        currentsForDevice(dev, vv_.data(), o.i.data(), o.j.data());
    }
    std::vector<double> jb(k * 3, 0.0);
    for (size_t p = 0; p < k; ++p)
        for (size_t c = 0; c < 3 && o.base[p] + c < k; ++c)
            jb[p * 3 + c] = o.j[p * k + o.base[p] + c];
    const double clock = static_cast<double>(o.clock);
    std::fwrite(&clock, sizeof clock, 1, o.points);
    std::fwrite(vv_.data(), sizeof(double), k, o.points);
    std::fwrite(o.i.data(), sizeof(double), k, o.points);
    std::fwrite(o.gc.data(), sizeof(double), k * 3, o.points);
    std::fwrite(jb.data(), sizeof(double), k * 3, o.points);
    std::fflush(o.points);
}

// Counted at the start of the next step, when the last step's counters and nodes are final.
void EngineStep::tallyOneSolve() noexcept {
    auto& o = oneSolve_;
    if (o.start.empty()) {
        o.start = node_;
        return;
    }
    if (!o.lastCheap && o.clock > 0) {
        ++o.full;
        ++o.evals[static_cast<size_t>(std::min<long long>(deviceEvals_, 511))];
        ++o.iters[static_cast<size_t>(std::min<long long>(newtonIters_, 511))];
    }
    dumpOneSolvePoint();
    for (int n = 0; n < N_; ++n)
        if (const double d = std::abs(node_[n] - o.start[n]); d > o.drift) {
            o.drift = d;
            o.driftNode = n;
        }
}

void EngineStep::printOneSolveStats() const {
    const auto& o = oneSolve_;
    const auto quantile = [](const std::vector<long long>& h, long long total, double q) {
        long long seen = 0;
        for (size_t v = 0; v < h.size(); ++v)
            if ((seen += h[v]) > q * static_cast<double>(total))
                return static_cast<int>(v);
        return static_cast<int>(h.size()) - 1;
    };
    int maxEvals = 0, maxIters = 0;
    for (size_t v = 0; v < o.evals.size(); ++v) {
        if (o.evals[v]) maxEvals = static_cast<int>(v);
        if (o.iters[v]) maxIters = static_cast<int>(v);
    }
    std::fprintf(stderr,
                 "one-solve: K %d nRed %d devices %zu nodes %d | armed %lld cheap %lld entries %lld evals/cheap %.2f lu/cheap 1 | "
                 "full %lld evals p50 %d p99 %d max %d iters p50 %d p99 %d max %d | entry |i_law-i| %.3g A | "
                 "max node drift %.3g V at node %d\n",
                 K_, nRed_, rootDevices_.size(), N_, o.clock, o.cheap, o.entries,
                 o.cheap ? static_cast<double>(o.cheapEvals) / static_cast<double>(o.cheap) : 0.0, o.full,
                 quantile(o.evals, o.full, .5), quantile(o.evals, o.full, .99), maxEvals, quantile(o.iters, o.full, .5),
                 quantile(o.iters, o.full, .99), maxIters, o.entryMismatch, o.drift, o.driftNode);
}

}  // namespace wdf
