#include "wdf/EngineStep.h"
#include "wdf/DenseSolve.h"
#include <cstdio>
#include <cstdlib>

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
    subSteps_ = latches_.empty();
    transferTau_ = T_;
    const size_t caps = comp_.cap.size(), amps = opAmps_.size();
    capPorts_.assign(caps, 0);
    for (int j = 0; j < P_; ++j)
        if (net_.capOf[static_cast<size_t>(j)] >= 0)
            capPorts_[static_cast<size_t>(net_.capOf[static_cast<size_t>(j)])] = j;
    for (auto* v : {&capVolts_, &capFrom_, &capPrior_, &spanVolts_, &spanAmps_, &capAmpsPrev_})
        v->assign(caps, 0.0);
    for (size_t c = 0; c < caps; ++c)
        if (circuit_.cap[c].junction)
            junctionCaps_.push_back(c);
    spanVp_.assign(amps, 0.0);
    vpFrom_.assign(amps, 0.0);
    spanVv_.assign(k, 0.0);
    spanIi_.assign(k, 0.0);
    if (!latches_.empty())
        detectExactSection();
}

void EngineStep::resetSwitchLatches() noexcept {
    for (auto& l : latches_) {
        const OpAmpModel& oa = opAmps_[l.amp];
        l.dir = l.dirFrom = opAmpVp_[l.amp] >= 0.5 * (oa.railHigh() + oa.railLow()) ? 1 : -1;
        l.moving = l.movingFrom = !atRail(l, opAmpVp_[l.amp]);
    }
    if (!latches_.empty() || exact_ || subSteps_)
        std::copy(capState_.begin(), capState_.end(), capVolts_.begin());
    std::fill(capAmpsPrev_.begin(), capAmpsPrev_.end(), 0.0);
    carryLevel_ = 0;
    resetExactSection();
}

bool EngineStep::atRail(const SwitchLatch& latch, double vp) const noexcept {
    const OpAmpModel& oa = opAmps_[latch.amp];
    return std::abs(vp - (latch.dir > 0 ? oa.railHigh() : oa.railLow())) <= 1e-9 * (oa.railHigh() - oa.railLow());
}

void EngineStep::rebuildAt(double tau) {
    for (size_t k = 0; k < capPorts_.size(); ++k)
        net_.eG[static_cast<size_t>(capPorts_[k])] = 2.0 * comp_.cap[k].second / tau;
    auto context = makeTransferContext();
    engine::DenseTransfer::rebuildLinear(context);
    refreshSparseTransfer();
    compileZred();
}

void EngineStep::swapTransfer(TransferLevel& level) noexcept {
    std::swap(nLive_, level.nLive);
    for (auto [a, b] : {std::pair{&Xe_, &level.Xe}, {&Xr_, &level.Xr}, {&Xis_, &level.Xis}, {&Z_, &level.Z},
                        {&xeVals_, &level.xeVals}, {&xrVals_, &level.xrVals}, {&rootPanelValues_, &level.rootPanelValues},
                        {&Zred_, &level.Zred}, {&Zpanels_, &level.Zpanels}})
        a->swap(*b);
    for (auto [a, b] : {std::pair{&xeRowOffsets_, &level.xeRowOffsets}, {&xeCols_, &level.xeCols},
                        {&xrRowOffsets_, &level.xrRowOffsets}, {&xrCols_, &level.xrCols}})
        a->swap(*b);
    xeRows1_.swap(level.xeRows1);
    xrRows1_.swap(level.xrRows1);
    xeRows2_.swap(level.xeRows2);
    xrRows2_.swap(level.xrRows2);
    xeRowsN_.swap(level.xeRowsN);
    xrRowsN_.swap(level.xrRowsN);
    rootPanels_.swap(level.rootPanels);
    isrcRows_.swap(level.isrcRows);
    std::swap(networkFactors_, level.factors);
}

// Built from the network's present conductances, so a knob moved since needs no live correction on it.
EngineStep::TransferLevel& EngineStep::transferLevel(double tau) {
    auto& level = levels_[tau];
    if (level.controls == liveControlRevision())
        return level;
    for (size_t k = 0; k < capPorts_.size(); ++k)
        net_.eG[static_cast<size_t>(capPorts_[k])] = 2.0 * comp_.cap[k].second / tau;
    long long rebuilds = 0;
    decltype(linY_) linY, linRhs, linXe, linXr;
    engine::TransferContext context{net_, N_, P_, K_, nIsrc_, level.nLive, level.Xe, level.Xr, level.Xis, level.Z, rebuilds,
                                    linY, linRhs, linXe, linXr, level.xeRowOffsets, level.xeCols, level.xeVals,
                                    level.xrRowOffsets, level.xrCols, level.xrVals, rootLayout_.nodeCol, level.factors};
    engine::DenseTransfer::rebuildLinear(context);
    for (size_t k = 0; k < capPorts_.size(); ++k) {
        const size_t j = static_cast<size_t>(capPorts_[k]);
        net_.eG[j] = 2.0 * comp_.cap[k].second / T_;
        net_.elems[j].g = net_.eG[j];
    }
    swapTransfer(level);
    refreshSparseTransfer();
    compileZred();
    swapTransfer(level);
    level.controls = liveControlRevision();
    return level;
}

// Latched circuits always take the joint Newton, which needs only the transfer and its reduced impedance, so a
// sub-step skips the root-group refresh that dominates a full rebuild. A sub-step's power-of-two length is kept.
void EngineStep::setStepLength(double tau) {
    if (tau == transferTau_)
        return;
    if (levelSwapped_)
        swapTransfer(levels_[transferTau_]);
    else if (transferTau_ != T_)
        rebuildAt(T_);
    levelSwapped_ = false;
    transferTau_ = tau;
    int exponent = 0;
    if (tau != T_ && subSteps_ && std::frexp(T_ / tau, &exponent) == 0.5) {
        swapTransfer(transferLevel(tau));
        levelSwapped_ = true;
        ++linearRebuilds_;
    } else if (tau != T_) {
        rebuildAt(tau);
    }
    const double rate = tau == T_ ? fs_ : 1.0 / tau;
    for (size_t i = 0; i < opAmps_.size(); ++i) {
        opAmpAlpha_[i] = OpAmpEngineLaw::alpha(opAmps_[i], rate);
        opAmpMaxDv_[i] = OpAmpEngineLaw::maxDv(opAmps_[i], rate);
    }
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

// SPICE's step control inside one sample: a sample whose full step misses (or whose local error says an edge started
// in it) is re-solved from its start in power-of-two sub-steps, halved on a miss and doubled back once aligned, so only
// that sample pays and its edge lands at its own time. Backward Euler over tau is the trapezoid transfer at 2 tau with
// no history current: L-stable, so a junction capacitance stiff at that length does not ring on after the edge. A
// sub-step's local error, tau/2C times the change of a capacitor's current, bounds the length as SPICE's LTE does; a
// transient still running at the sample's end goes on in sub-steps of that length next sample.
void EngineStep::subStepSample(bool adjustedTransfer, int maxIter, double tol) {
    constexpr int deepest = 16, carryFrom = 2;
    static const double maxError = std::getenv("LIVEWDF_SUB_LTE") ? std::atof(std::getenv("LIVEWDF_SUB_LTE")) : 1e-3;
    split_ = true;
    std::copy(vpFrom_.begin(), vpFrom_.end(), spanVp_.begin());
    std::copy(capState_.begin(), capState_.end(), capFrom_.begin());
    std::copy(vvSafe_.begin(), vvSafe_.end(), spanVv_.begin());
    std::copy(iiSafe_.begin(), iiSafe_.end(), spanIi_.begin());
    for (size_t k = 0; k < capPorts_.size(); ++k) {
        spanVolts_[k] = capVolts_[k];
        spanAmps_[k] = (capState_[k] - capVolts_[k]) * 2.0 * comp_.cap[k].second / T_;
    }
    const long long revision = linearRebuilds_, end = 1LL << deepest;
    const bool carried = carryLevel_ > 0;
    static const bool multirate = std::getenv("LIVEWDF_MULTIRATE") != nullptr;
    if (multirate && !carried)
        chooseActiveDevices();
    else if (!multirate)
        activeDevs_.clear();
    heldFrom_ = iiSafe_;
    heldTo_ = carried || !lastConverged_ ? iiSafe_ : ii_;
    long long at = 0;
    int level = std::max(1, carryLevel_), spans = 0;
    bool ok = true;
    while (at < end) {
        const long long length = end >> level;
        const double tau = double(length) / double(end) * T_;
        spanTau_ = 2.0 * tau;
        setStepLength(spanTau_);
        for (size_t i = 0; i < opAmps_.size(); ++i) {
            opAmpAlpha_[i] = OpAmpEngineLaw::alpha(opAmps_[i], 1.0 / tau);
            opAmpMaxDv_[i] = OpAmpEngineLaw::maxDv(opAmps_[i], 1.0 / tau);
        }
        std::copy(spanVolts_.begin(), spanVolts_.end(), capState_.begin());
        std::copy(spanVp_.begin(), spanVp_.end(), opAmpVp_.begin());
        std::copy(spanVv_.begin(), spanVv_.end(), vv_.begin());
        std::copy(spanIi_.begin(), spanIi_.end(), ii_.begin());
        for (const auto& c : chargedBjts_)
            bjts_[c.bjt].chargeRate = 1.0 / tau;
        const bool adjusted = adjustedTransfer && !levelSwapped_;
        assembleDrive();
        openCircuitVoltages(adjusted);
        if (!activeDevs_.empty()) {
            solveActive(std::min(maxIter, 16), tol, double(at + length) / double(end));
        } else {
            solveRootsChord(3, tol);
            if (!lastConverged_)
                solveRootsNewtonPass(std::min(maxIter, 12), tol, false, true);
        }
        static const bool jumps = std::getenv("LIVEWDF_EVENT_JUMP") != nullptr;
        if (jumps && !lastConverged_ && level == deepest)
            jumpAcrossFold(maxIter, tol);
        reconstructNodes(adjusted);
        double error = 0.0;
        // The first sub-step after a full one has only the trapezoid's current to compare with.
        for (size_t k : junctionCaps_) {
            if (!lastConverged_ || (spans == 0 && !carried))
                break;
            if (!activeDevs_.empty() && std::find(activeDevs_.begin(), activeDevs_.end(), capDevice_[k]) == activeDevs_.end())
                continue;
            const size_t j = static_cast<size_t>(capPorts_[k]);
            const double c = comp_.cap[k].second;
            const double amps = (acrossPort(j, node_) + eoff_[j] - capState_[k]) * c / tau;
            error = std::max(error, std::abs(amps - spanAmps_[k]) * tau / (2.0 * c));
        }
        if (lastConverged_ && (error <= maxError || level == deepest)) {
            commitSpan();
            commitCharges();
            at += length;
            ++spans;
            carryLevel_ = level >= carryFrom ? level : 0;
            if (level > 1 && at % (2 * length) == 0 && error <= 0.25 * maxError)
                --level;
        } else if (level < deepest) {
            ++level;
        } else {
            ok = false;
            carryLevel_ = 0;
            break;
        }
    }
    if (ok)
        for (size_t k = 0; k < capPorts_.size(); ++k)
            capState_[k] = spanVolts_[k] - T_ / (2.0 * comp_.cap[k].second) * spanAmps_[k];
    lastConverged_ = ok;
    setStepLength(T_);
    for (const auto& c : chargedBjts_)
        bjts_[c.bjt].chargeRate = fs_;
    for (size_t i = 0; i < opAmps_.size(); ++i) {
        opAmpAlpha_[i] = OpAmpEngineLaw::alpha(opAmps_[i], fs_);
        opAmpMaxDv_[i] = OpAmpEngineLaw::maxDv(opAmps_[i], fs_);
    }
    linearRebuilds_ = revision;
    vvPrev_ = vv_;
    vvPrev2_ = vv_;
}

// A fold of a regenerative loop ends the branch the sample was on. As the fast subsystem of a relaxation oscillator
// jumps (singular perturbation), the capacitors hold while the loop moves to its other stable branch: Newton is seeded
// along the fold's null direction (inverse iteration on I + ZJ from the trajectory's direction), on the side it heads.
bool EngineStep::jumpAcrossFold(int maxIter, double tol) {
    static long long jumpsTried = 0, jumpsOk = 0;
    static const bool diag = std::getenv("LIVEWDF_MOOG_DIAG") != nullptr;
    const size_t K = static_cast<size_t>(K_);
    std::copy(spanVv_.begin(), spanVv_.end(), vv_.begin());
    auto ctx = makeNewtonContext();
    solver::RootNewton::currentsInto(ctx, vv_, ii_, J_);
    jumpM_.assign(K * K, 0.0);
    jumpPivots_.resize(K);
    for (size_t r = 0; r < K; ++r) {
        jumpM_[r * K + r] = 1.0;
        for (const auto& d : rootDevices_)
            for (int c = d.portBase; c < d.portBase + d.numPorts; ++c)
                for (int k = d.portBase; k < d.portBase + d.numPorts; ++k)
                    jumpM_[r * K + size_t(c)] += Z_[r * K + size_t(k)] * J_[size_t(k) * K + size_t(c)];
    }
    if (!detail::factorLUData(jumpM_.data(), jumpPivots_.data(), K_))
        return false;
    std::vector<double> heading(K);
    for (size_t r = 0; r < K; ++r)
        heading[r] = spanVv_[r] - vvSafe_[r];
    jumpX_ = heading;
    const auto peak = [&] { double m = 0.0; for (double x : jumpX_) m = std::max(m, std::abs(x)); return m; };
    for (int pass = 0; pass < 3; ++pass) {
        detail::solveLUData(jumpM_.data(), jumpPivots_.data(), jumpX_.data(), K_);
        const double m = peak();
        if (!(m > 0.0) || !std::isfinite(m))
            return false;
        for (double& x : jumpX_) x /= m;
    }
    double dot = 0.0;
    for (size_t r = 0; r < K; ++r) dot += jumpX_[r] * heading[r];
    if (dot < 0.0)
        for (double& x : jumpX_) x = -x;
    ++jumpsTried;
    for (double push : {0.01, 0.03, 0.1, 0.3, 1.0, 3.0}) {
        for (size_t r = 0; r < K; ++r)
            vv_[r] = spanVv_[r] + push * jumpX_[r];
        solveRootsNewtonPass(maxIter, tol, false, true);
        if (lastConverged_) {
            ++jumpsOk;
            if (diag && jumpsTried % 50 == 1) {
                int fast = 0;
                for (double x : jumpX_) fast += std::abs(x) > 0.05;
                std::fprintf(stderr, "DIAG jump %lld/%lld push %.2f fast ports %d\n", jumpsOk, jumpsTried, push, fast);
            }
            return true;
        }
    }
    return false;
}

// The devices a sub-stepped sample solves: those whose junction capacitance's local error over the full step passes a
// tenth of the trigger, closed over the devices that move a solved port, or are moved by one, by more than 5 % per volt.
void EngineStep::chooseActiveDevices() {
    static const bool diag = std::getenv("LIVEWDF_MOOG_DIAG") != nullptr;
    static long long chosen = 0, sizeSum = 0;
    const size_t K = static_cast<size_t>(K_), D = rootDevices_.size();
    if (capDevice_.empty()) {
        capDevice_.assign(capPorts_.size(), -1);
        for (size_t k : junctionCaps_) {
            const size_t j = static_cast<size_t>(capPorts_[k]);
            for (size_t d = 0; d < D && capDevice_[k] < 0; ++d) {
                const auto& dev = rootDevices_[d];
                bool a = false, b = false;
                for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r)
                    for (int n : {rootPortInfo_[size_t(r)].a, rootPortInfo_[size_t(r)].b}) {
                        a = a || n == net_.epA[j];
                        b = b || n == net_.epB[j];
                    }
                if (a && b)
                    capDevice_[k] = static_cast<int>(d);
            }
        }
    }
    std::vector<uint8_t> in(D, 0);
    for (size_t k : junctionCaps_) {
        const size_t j = static_cast<size_t>(capPorts_[k]);
        const double c = comp_.cap[k].second;
        const double now = (capState_[k] - capVolts_[k]) * 2.0 * c / T_;
        const double next = (acrossPort(j, node_) + eoff_[j] - capState_[k]) * 2.0 * c / T_;
        if (capDevice_[k] >= 0 && (!lastConverged_ || std::abs(next - 2.0 * now + capAmpsPrev_[k]) * T_ / (12.0 * c) > 1e-4))
            in[size_t(capDevice_[k])] = 1;
    }
    std::vector<double> gain(K, 0.0), v(vvSafe_), i(K);
    auto ctx = makeNewtonContext();
    solver::RootNewton::currentsInto(ctx, v, i, J_);
    for (const auto& dev : rootDevices_)
        for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r)
            for (int c = dev.portBase; c < dev.portBase + dev.numPorts; ++c)
                gain[size_t(r)] = std::max(gain[size_t(r)], std::abs(J_[size_t(r) * K + size_t(c)]));
    for (bool grew = true; grew;) {
        grew = false;
        for (size_t h = 0; h < D; ++h) {
            if (in[h])
                continue;
            const auto& dh = rootDevices_[h];
            bool strong = false;
            for (size_t g = 0; g < D && !strong; ++g) {
                if (!in[g])
                    continue;
                const auto& dg = rootDevices_[g];
                for (int r = dg.portBase; r < dg.portBase + dg.numPorts && !strong; ++r)
                    for (int c = dh.portBase; c < dh.portBase + dh.numPorts && !strong; ++c)
                        strong = std::abs(Z_[size_t(r) * K + size_t(c)]) * gain[size_t(c)] > 0.05 ||
                                 std::abs(Z_[size_t(c) * K + size_t(r)]) * gain[size_t(r)] > 0.05;
            }
            if (strong) {
                in[h] = 1;
                grew = true;
            }
        }
    }
    activeDevs_.clear();
    activePorts_.clear();
    for (size_t d = 0; d < D; ++d)
        if (in[d]) {
            activeDevs_.push_back(static_cast<int>(d));
            for (int r = rootDevices_[d].portBase; r < rootDevices_[d].portBase + rootDevices_[d].numPorts; ++r)
                activePorts_.push_back(r);
        }
    if (activeDevs_.size() == D) {
        activeDevs_.clear();
        activePorts_.clear();
    }
    ++chosen;
    sizeSum += static_cast<long long>(activePorts_.size());
    if (diag && chosen % 200 == 1)
        std::fprintf(stderr, "DIAG active %lld: ports %zu of %d (mean %.1f)\n", chosen, activePorts_.size(), K_, double(sizeSum) / double(chosen));
}

// Newton over the active ports only; the other devices' currents run linearly from the sample's start to its full step.
void EngineStep::solveActive(int maxIter, double tol, double frac) {
    const size_t K = static_cast<size_t>(K_), n = activePorts_.size();
    for (size_t c = 0; c < K; ++c)
        ii_[c] = heldFrom_[c] + frac * (heldTo_[c] - heldFrom_[c]);
    activeBase_.assign(n, 0.0);
    std::vector<uint8_t> active(K, 0);
    for (int r : activePorts_) active[size_t(r)] = 1;
    for (size_t a = 0; a < n; ++a) {
        const size_t r = size_t(activePorts_[a]);
        double s = vOc_[r];
        for (size_t c = 0; c < K; ++c)
            if (!active[c]) s -= Z_[r * K + c] * ii_[c];
        activeBase_[a] = s;
    }
    auto ctx = makeNewtonContext();
    activeI_.assign(K, 0.0);
    activeJ_.assign(K * K, 0.0);
    activeF_.resize(n);
    activeM_.resize(n * n);
    activePivots_.resize(n);
    std::vector<double> vt(vv_);
    lastConverged_ = false;
    for (int it = 0; it < maxIter; ++it) {
        ++newtonIters_;
        for (int d : activeDevs_)
            solver::RootResidual::currentsForDevice(rootDevices_[size_t(d)], ctx.comp, ctx.ctrlResValues.data(), ctx.pentodes.data(),
                ctx.bjts.data(), ctx.opAmps.data(), ctx.opAmpVp.data(), ctx.opAmpAlpha.data(), ctx.opAmpMaxDv.data(), ctx.staticMode,
                ctx.triodeDomainPin.data(), ctx.Z.data(), K_, vv_.data(), activeI_.data(), activeJ_.data(), deviceEvals_);
        double worst = 0.0;
        for (size_t a = 0; a < n; ++a) {
            const size_t r = size_t(activePorts_[a]);
            double f = vv_[r] - activeBase_[a];
            for (int c : activePorts_) f += Z_[r * K + size_t(c)] * activeI_[size_t(c)];
            activeF_[a] = f;
            worst = std::max(worst, std::abs(f));
        }
        if (worst < tol) {
            lastConverged_ = true;
            break;
        }
        for (size_t a = 0; a < n; ++a) {
            const size_t r = size_t(activePorts_[a]);
            for (size_t b = 0; b < n; ++b) {
                double m = a == b ? 1.0 : 0.0;
                const size_t c = size_t(activePorts_[b]);
                for (size_t e = 0; e < n; ++e)
                    m += Z_[r * K + size_t(activePorts_[e])] * activeJ_[size_t(activePorts_[e]) * K + c];
                activeM_[a * n + b] = m;
            }
        }
        if (!detail::factorLUData(activeM_.data(), activePivots_.data(), static_cast<int>(n)))
            break;
        detail::solveLUData(activeM_.data(), activePivots_.data(), activeF_.data(), static_cast<int>(n));
        vt = vv_;
        for (size_t a = 0; a < n; ++a)
            vt[size_t(activePorts_[a])] -= activeF_[a];
        solver::RootResidual::limitBjtJunctions(vt.data(), vv_.data(), ctx.rootLayout, ctx.bjts.data());
        vv_.swap(vt);
    }
    for (int r : activePorts_) ii_[size_t(r)] = activeI_[size_t(r)];
    for (const auto& dev : rootDevices_) {
        if (dev.kind != DeviceKind::OpAmp || active[size_t(dev.portBase)])
            continue;
        for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r) {
            double v = vOc_[size_t(r)];
            for (size_t c = 0; c < K; ++c) v -= Z_[size_t(r) * K + c] * ii_[c];
            vv_[size_t(r)] = v;
        }
    }
}

const std::vector<double>& EngineStep::finishLatchedStep(const double* sourceValues, size_t sourceCount,
                                                         std::chrono::steady_clock::time_point phaseTime) {
    if (latches_.empty() && !exact_ && !subSteps_)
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
    for (size_t k = 0; k < capAmpsPrev_.size(); ++k)
        capAmpsPrev_[k] = (capPrior_[k] - capVolts_[k]) * 2.0 * comp_.cap[k].second / T_;
    for (size_t k = 0; k < capVolts_.size(); ++k)
        capVolts_[k] = 0.5 * (capState_[k] + capPrior_[k]);
    if (split_) {
        std::copy(spanVp_.begin(), spanVp_.end(), opAmpVp_.begin());
        for (size_t k = 0; k < capAmpsPrev_.size(); ++k)
            capAmpsPrev_[k] = (capState_[k] - capVolts_[k]) * 2.0 * comp_.cap[k].second / T_;
    }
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
    // Limit the error in the port voltages while evaluating all tube currents.
    if (landsPowerTubes())
        tol = std::max(tol, policy_.powerTubeStop);

    // Stored base charge: integrated over the sample (or its sub-steps), committed with the sample, undone with a reject.
    if (chargedBjts_.empty())
        for (const auto& dev : rootDevices_)
            if (dev.kind == DeviceKind::Bjt && bjts_[dev.compIndex].tf > 0.0)
                chargedBjts_.push_back({dev.compIndex, dev.portBase, 0.0});
    for (auto& c : chargedBjts_) {
        if (lastStateRejected_)
            bjts_[c.bjt].charge = c.safe;
        c.safe = bjts_[c.bjt].charge;
        bjts_[c.bjt].chargeRate = fs_;
    }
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
    if (!latches_.empty() || subSteps_) {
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

    static const bool diag = std::getenv("LIVEWDF_MOOG_DIAG") != nullptr;
    static long long dN = 0, dPath[4] = {0, 0, 0, 0}, dIt = 0, dSub = 0;
    static double dSolve = 0, dSubT = 0, dAll = 0;
    const auto dT0 = std::chrono::steady_clock::now();
    if (diag && dN == 0) {
        std::fprintf(stderr, "DIAG N %d K %d nRed %d tri %d d %d ctrl %d jfet %d bjt %d opamp %d groups %d blocks %d lag %d plays lag %d closed %d subSteps %d jcaps %zu caps %zu\n",
            N_, K_, nRed_, nTri_, nD_, nCtrl_, nJfet_, nBjt_, nOpAmp_, groupCount_, blockCount_, lagCount_, int(plays(route::lag)),
            int(plays(route::closed)), int(subSteps_), junctionCaps_.size(), comp_.cap.size());
        for (int b = 0; b < blockCount_; ++b)
            std::fprintf(stderr, "DIAG block %d ports %zu devices %zu\n", b, newtonBlocks_[size_t(b)].ports.size(), newtonBlocks_[size_t(b)].devices.size());
        for (int b = 0; b < lagCount_; ++b)
            std::fprintf(stderr, "DIAG lagblock %d ports %zu devices %zu\n", b, lagBlocks_[size_t(b)].ports.size(), lagBlocks_[size_t(b)].devices.size());
    }
    const long long fallbacksBefore = blockFallbacks_;
    plainBjtsActive_ = policy_.plainBjts && plainBjtsRevision_ == linearRebuilds();
    const bool routed = !folded && solveRootByRoute(maxIter, tol);
    if (diag)
        ++dPath[routed ? 0 : (explicitRootsActive_ && !adjustedTransfer) ? 1 : ((explicitRootsActive_ || blockRoots() || !lamp_.alone.empty()) && blockFallbackCooldown_ == 0) ? 2 : 3];
    static const bool keptLu = std::getenv("LIVEWDF_KEPT_LU") != nullptr;
    if (K_ > 0 && !routed && keptLu && subSteps_ && !folded && !settling_) {
        auto ctx = makeNewtonContext();
        const bool reuse = keptRevision_ == linearRebuilds() && keptControls_ == liveControlRevision();
        solver::RootNewton::solveRootsChord(ctx, 3, tol, keptPivots_, keptJ_, chordM_, &keptLU_, reuse);
        keptRevision_ = linearRebuilds();
        keptControls_ = liveControlRevision();
    }
    if (K_ > 0 && !routed && !(keptLu && subSteps_ && !folded && !settling_ && lastConverged_)) {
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
    // runs where its cost is bounded, before a deadline or offline. As in ACME and guitarix, a step
    // that fails is halved and tried again from the last drive that solved.
    bool subStepped = subSteps_ && K_ > 0 && !folded && (!lastConverged_ || carryLevel_ > 0);
    const bool bounded = deadline_ != deadline_.max() && blockBound();
    if (K_ > 0 && !subStepped && !lastConverged_ && !folded && (bounded || deadline_ == deadline_.max() || unboundedRetry_) &&
        deviceEvals_ < evalCap_) {
        for (int r = 0; r < K_; ++r) {
            double start = vvSafe_[static_cast<size_t>(r)];
            for (int c = 0; c < K_; ++c)
                start += Z_[static_cast<size_t>(r) * K_ + c] * iiSafe_[static_cast<size_t>(c)];
            vOcStart_[static_cast<size_t>(r)] = start;
        }
        vOcTarget_ = vOc_;
        vv_ = vvSafe_;
        vvPrev_ = vvSafe_;
        const auto spent = [&] {
            return deviceEvals_ >= evalCap_ || (bounded && std::chrono::steady_clock::now() >= deadline_);
        };
        double solved = 0.0, step = 0.25;
        for (int tries = 0; solved < 1.0 && tries < 16; ++tries) {
            if (spent())
                break;
            const double at = std::min(1.0, solved + step);
            for (int r = 0; r < K_; ++r) {
                const double start = vOcStart_[static_cast<size_t>(r)], target = vOcTarget_[static_cast<size_t>(r)];
                vOc_[static_cast<size_t>(r)] = at == 1.0 ? target : start + at * (target - start);
            }
            vvStep_ = vv_;
            solveRootsNewtonPass(maxIter, tol, false, true);
            if (lastConverged_) {
                solved = at;
            } else {
                vv_ = vvStep_;
                step *= 0.5;
            }
        }
        vOc_ = vOcTarget_;
        const bool walked = solved >= 1.0 || !spent();
        if (solved < 1.0 && walked)
            solveRootsNewtonPass(maxIter, tol, false, true);  // from the last drive that solved
        lastConverged_ = lastConverged_ && walked;
        if (!walked)
            lastResidual_ = std::numeric_limits<double>::infinity();  // its iterate solves a part of the drive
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
    // The full step's local error on the junction capacitances, T/12C times the second difference of the current (the
    // trapezoid's LTE): a transistor that starts switching inside the sample bends a current the full step cannot follow.
    for (size_t k : junctionCaps_) {
        if (!subSteps_ || subStepped || folded || settling_)
            break;
        const size_t j = static_cast<size_t>(capPorts_[k]);
        const double c = comp_.cap[k].second;
        const double now = (capState_[k] - capVolts_[k]) * 2.0 * c / T_;
        const double next = (acrossPort(j, node_) + eoff_[j] - capState_[k]) * 2.0 * c / T_;
        subStepped = std::abs(next - 2.0 * now + capAmpsPrev_[k]) * T_ / (12.0 * c) > 1e-3;
    }
    const auto dT1 = std::chrono::steady_clock::now();
    if (subStepped)
        subStepSample(adjustedTransfer, maxIter, tol);
    if (diag) {
        const auto dT2 = std::chrono::steady_clock::now();
        dSolve += std::chrono::duration<double>(dT1 - dT0).count();
        dSubT += std::chrono::duration<double>(dT2 - dT1).count();
        dAll += std::chrono::duration<double>(dT2 - dT0).count();
        dIt += newtonIters_;
        dSub += subStepped;
        if (++dN % 4800 == 0)
            std::fprintf(stderr, "DIAG n %lld routed %lld groups %lld blocks %lld joint %lld newton %lld substepped %lld solve %.3f s sub %.3f s all %.3f s lagActive %d\n",
                dN, dPath[0], dPath[1], dPath[2], dPath[3], dIt, dSub, dSolve, dSubT, dAll, int(slowLagActive()));
    }
    if (subStepped)
        ;
    else if (!latches_.empty() && lastConverged_ && !folded)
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
    // Past the work cap a solved iterate is the sample's answer; an unsolved one is rolled back like an abort.
    const bool capped = deviceEvals_ >= evalCap_;
    const bool cappedMiss = capped && !lastAborted_ && !stateAcceptable();
    capped_ += capped;
    blockEvals_ += deviceEvals_;
    evalCap_ = kNoCap;
    // A solve that missed its stop still plays its best iterate, as LiveSPICE's does, inside the range checks below;
    // holding the last state instead drops the sample and leaves the circuit running a sample late.
    const bool unsolved = !lastAborted_ && !capped && !stateAcceptable();
    // The silent settle of a circuit without a DC point still holds a miss, so one that never solves fails to load.
    bool stateOk = !lastAborted_ && !cappedMiss && (!unsolved || (std::isfinite(lastResidual_) && !settling_));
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
    if (stateOk && unsolved) {
        // As in ACME, the warm start does not extrapolate from a missed sample.
        vvPrev_ = vv_;
        vvPrev2_ = vv_;
        ++stateRejections_;
        ++consecutiveStateRejects_;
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
        } else if (!cappedMiss) {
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
    if (!unsolved)
        consecutiveStateRejects_ = 0;
    commitCharges();
    return node_;
}

void EngineStep::commitCharges() noexcept {
    for (const auto& c : chargedBjts_)
        bjts_[c.bjt].charge = bjts_[c.bjt].storedCharge(vv_[size_t(c.port) + 1]);
}

}  // namespace wdf
