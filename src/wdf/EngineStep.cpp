#include "wdf/EngineStep.h"
#include "wdf/ThreadWork.h"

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
        ++cap8.swept;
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

// The triodes folded into each other's load lines, one after the other in signal order (nonlinear block Gauss-Seidel), until
// what the measured contraction leaves is under `stop`. A loop through several stages shrinks by the same ratio each sweep, so
// two sweeps give its end (Aitken's extrapolation for vectors, Irons and Tuck 1969). The second half of the sweeps stops at
// the 3 mV of `tryTriodePreview`. False, with the last root untouched, where
// the coupling is too strong.
bool EngineStep::sweepTriodes(double stop) noexcept {
    if (static_cast<size_t>(nTri_) != rootDevices_.size())
        return false;
    // From the trend of the last two samples.
    for (int k = 0; k < K_; ++k)
        iv_[k] = 2. * ii_[k] - std::exchange(iiBefore_[k], ii_[k]);
    double first = 0., last = std::numeric_limits<double>::infinity();
    int plain = 0;  // sweeps since the last extrapolation
    for (int sweep = 1; sweep <= kSweeps; ++sweep) {
        std::copy(iv_.begin(), iv_.end(), vt_.begin());
        double moved = 0.;
        for (const auto& device : rootDevices_) {
            const int port = device.portBase;
            double openPlate = vOc_[port], openGrid = vOc_[port + 2];
            const double *zp = Z_.data() + static_cast<size_t>(port) * K_, *zg = zp + 2 * K_;
            for (int other = 0; other < K_; other += 3)
                if (other != port) {
                    openPlate -= zp[other] * iv_[other] + zp[other + 2] * iv_[other + 2];
                    openGrid -= zg[other] * iv_[other] + zg[other + 2] * iv_[other + 2];
                }
            const double plate = iv_[port], grid = iv_[port + 2];
            ++cap8.swept;
            triodeDomainPin_[port] = solver::RootClosedForms::solveTriode(comp_.of<TriodeDevice>()[device.compIndex].model,
                openPlate, openGrid, Z_.data(), port, K_, iv_[port], iv_[port + 2]);
            const double dp = iv_[port] - plate, dg = iv_[port + 2] - grid;
            moved = std::max({moved, std::abs(zp[port] * dp + zp[port + 2] * dg), std::abs(zg[port] * dp + zg[port + 2] * dg)});
        }
        ++plain;
        if (moved <= (sweep < kSweeps / 2 ? stop : std::max(stop, 3e-3)) || (plain > 1 && moved < last && moved * moved <= stop * (last - moved))) {
            for (int row = 0; row < K_; ++row) {
                const double* z = Z_.data() + static_cast<size_t>(row) * K_;
                vv_[row] = vOc_[row];
                for (int col = 0; col < K_; col += 3)
                    vv_[row] -= z[col] * iv_[col] + z[col + 2] * iv_[col + 2];
            }
            ii_.swap(iv_);
            lastConverged_ = true;
            lastResidual_ = moved;
            return true;
        }
        if (sweep == 1)
            first = moved;
        else if (sweep == kSweeps / 2 && !(moved < .1 * first))
            return false;
        last = moved;
        double along = 0., before = 0.;
        for (int k = 0; k < K_; ++k) {
            const double weight = Z_[static_cast<size_t>(k) * (K_ + 1)], now = weight * (iv_[k] - vt_[k]);
            along += now * dv_[k], before += dv_[k] * dv_[k];
            dv_[k] = now;
        }
        const double ratio = plain > 1 && before > 0. ? along / before : 0.;
        if (sweep > 2 && std::abs(ratio) > .02 && std::abs(ratio) < .95) {
            for (int k = 0; k < K_; ++k)
                iv_[k] += (iv_[k] - vt_[k]) * ratio / (1. - ratio);
            plain = 0;
        }
    }
    return false;
}

bool EngineStep::seedOtherRails() noexcept {
    const size_t k = static_cast<size_t>(K_);
    // This sample's drive against the last accepted currents: what a port sees before anything moves.
    for (size_t r = 0; r < k; ++r) {
        vvHeld_[r] = vOc_[r];
        for (size_t c = 0; c < k; ++c)
            vvHeld_[r] -= Z_[r * k + c] * iiSafe_[c];
    }
    bool seeded = false;
    for (const auto& dev : rootDevices_) {
        if (dev.kind != DeviceKind::OpAmp)
            continue;
        const size_t ci = dev.compIndex, o = static_cast<size_t>(dev.portBase);
        const OpAmpModel& oa = opAmps_[ci];
        const double margin = 1e-3 * (oa.railHigh() - oa.railLow()), vp = opAmpVp_[ci];
        const int rail = vp >= oa.railHigh() - margin ? 1 : vp <= oa.railLow() + margin ? -1 : 0;
        // Past its fold a regenerative amp's input demands the far rail: on a rail once this sample's drive crosses
        // its threshold, between rails already at the last accepted sample (its input there is history, not a guess).
        const double demand = oa.openLoopGain * (rail != 0 ? vvHeld_[o + 1] - vvHeld_[o + 2] : vvSafe_[o + 1] - vvSafe_[o + 2]);
        const int toward = demand > oa.railHigh() ? 1 : demand < oa.railLow() ? -1 : 0;
        if (toward == 0 || toward == rail || (Z_[(o + 1) * k + o] - Z_[(o + 2) * k + o]) * Z_[o * k + o] <= 0.0)
            continue;
        seeded = true;
        // From where the failed solve stopped, the output current that holds the far source against the network at the output.
        const double g = 1.0 / oa.outputImpedance, zo = Z_[o * k + o];
        const double gv = g * oa.outputVoltageWeight() - (oa.hasClassABOutput() && oa.outputResistanceEmbedded ? g : 0.0);
        const double far = OpAmpEngineLaw::sourceVoltage(oa, toward * (oa.railHigh() - oa.railLow()), vp, opAmpAlpha_[ci],
                                                         opAmpMaxDv_[ci], staticMode_, nullptr);
        const double current = (gv * (vv_[o] + zo * ii_[o]) - g * far) / (1.0 + gv * zo);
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
    const long long before = newtonIters_;
    const int steps = cap8.splitLeft > kSplitEnd ? cap8.splitLeft - 3 : cap8.splitLeft;
    if (capSolves_)
        cap8.remaining = steps;
    solveRootsNewtonPass(capSolves_ ? steps + 1 : maxIter, tol, false, true);
    cap8.linearMiss |= capSolves_ && !lastConverged_;
    const int used = capSolves_ ? std::min(steps, steps - cap8.remaining) : static_cast<int>(newtonIters_ - before);
    ++cap8.spans, cap8.spanSteps += used, cap8.splitLeft -= used;
    reconstructNodes(adjustedTransfer);
    return lastConverged_ || capSolves_;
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
    bool event = !lastConverged_;
    for (auto& l : latches_) {
        l.g = drive(l, vvSafe_);
        event = event || l.moving || crossed(l.g, latchDrive(l));
    }
    if (!event)
        return;
    split_ = true;
    cap8.spans = 0;
    cap8.linearMiss = false;
    cap8.splitLeft = kMostSteps - cap8.used();
    const int solved = cap8.budget - cap8.used() + cap8.passes;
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
    // Under the cap a span reaches for the end of the sample and is solved once more up to the first flip in it. Short of
    // steps, the last span takes the rest and a flip in it counts from its end.
    const auto spent = [&] { return capSolves_ && (cap8.splitLeft <= kSplitEnd || cap8.spans >= 8); };
    for (int spans = 0; ok && t < 1.0 - 1e-12; ++spans) {
        const bool last = spans + 1 >= maxSpans || spent();
        double length = last || capSolves_ ? 1.0 - t : std::min(1.0 - t, 1.0 / perSample);
        for (const auto& l : latches_) {
            const OpAmpModel& oa = opAmps_[l.amp];
            if (l.moving && !last && !capSolves_)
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
        if (spent())
            at = t + length;
        if (ok && flipped && at > t && !spent()) {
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
                if (hi - lo < settled * length || pass == 7 || capSolves_)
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
    if (capSolves_)
        cap8.remaining = solved;
    cap8.mostSpans = std::max(cap8.mostSpans, cap8.spans), cap8.mostSpanSteps = std::max(cap8.mostSpanSteps, cap8.spanSteps);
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
        if (gLeanStep & DriveRows) {
            driveRows_.subtract(wData, uData);
            return;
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
        if (gLeanStep & RootRows) {
            rootRows_.subtract(iiData, nodeData);
        } else if (!xrRowsN_.empty()) {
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

void EngineStep::loadSources(const double* sources, size_t count) noexcept {
    // Only a port a source reaches has an offset that moves. The rest keep
    // what `allocateBuffers` seeded (eoff/roff = their constant part),
    // which is the value these loops used to rewrite on every sample.
    const double* LIVEWDF_RESTRICT svData = sources;
    const size_t svSize = count;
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
}

// The routes over the generic root solve, in the order they are tried; the first that solves takes the sample.
bool EngineStep::solveRootByRoute(int maxIter, double tol) noexcept {
    if (plays(route::junction) && tryLoadedJunctionRoot()) return true;
    if (plays(route::motion) && tryAffineMotion(tol)) return true;
    if (plays(route::plan) && tryCompiledRoot(maxIter, tol)) return true;
    return plays(route::triode) && tryTriodePreview();
}

/// The lab's clock: a loaded machine's other work does not count. A system call, so once a block.
static double threadNs() noexcept {
#ifdef __linux__
    timespec t{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return 1e9 * double(t.tv_sec) + double(t.tv_nsec);
#else
    return 0.;
#endif
}

void EngineStep::countWork(const ThreadWork& from) noexcept {
    auto& c = cap8;
    const ThreadWork now = threadWork();
    const long long instructions = now.instructions - from.instructions;
    c.work[c.Cycles] += now.cycles - from.cycles;
    c.work[c.Instructions] += instructions;
    c.work[c.WorstSample] = std::max(c.work[c.WorstSample], instructions);
    if (++c.calls % 64)
        return;
    const auto done = std::exchange(c.workBefore, {c.work[c.Instructions], c.work[c.Cycles], 0, c.evals, c.stepSum, c.factors.factored, c.factors.kept, c.factors.solves,
                                                   c.sweptSum, c.eliminated, c.hits, linearRebuilds_});
    auto block = c.workBefore;
    for (size_t k = 0; k < block.size(); ++k)
        block[k] -= done[k];
    block[c.WorstSample] = std::exchange(c.work[c.WorstSample], 0);
    if (c.workBlocks.size() < c.workBlocks.capacity())
        c.workBlocks.push_back(block);
}

const std::vector<double>& EngineStep::step(const double* sourceValues, std::size_t sourceCount,
                                            int maxIter, double tol) {
    const struct Count {  // a step ends on many paths
        EngineStep& e;
        const ThreadWork from = e.cap8.counts ? threadWork() : ThreadWork{};
        ~Count() {
            if (e.cap8.counts)
                e.countWork(from);
        }
    } count{*this};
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
    const bool single = cap8.single();
    cap8.remaining = std::numeric_limits<int>::max();
    cap8.spanSteps = cap8.passes = 0;
    cap8.missedBefore = std::exchange(cap8.linearMiss, false) ? cap8.missedBefore + 1 : 0;
    cap8.swept = 0;
    solver::PentodePairSolve::stats = cap8.counts ? &cap8.pair : nullptr;
    // A cut sample is no stall: under the cap the reset waits for a tenth of a second of rejects in a row.
    if (consecutiveStateRejects_ >= (capSolves_ || cap8.raw & solver::NewtonContext::KeepBest ? static_cast<int>(.1 / T_) : 8) && blockEvals_ < blockCap_) {
        consecutiveStateRejects_ = 0;
        const int steps = std::exchange(cap8.tangentSteps, 0), raw = std::exchange(cap8.raw, 0);
        capSolves_ ? returnToRest() : recoverOperatingPoint();  // the DC solve has no bound
        cap8.goesOn = false;
        cap8.tangentSteps = steps;
        cap8.raw = raw;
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
    const solver::PentodePairSolve::Rounds rounds(capSolves_ ? kPairRounds : 0, cap8.inner, cap8.innerKeep);
    if (cap8.tangentSteps && K_)
        cap8.remaining = cap8.budget = cap8.tangentSteps + (loadedJunction_.laws.empty() ? 0 : kRouteSteps);
    using clk = std::chrono::steady_clock;
    clk::time_point tPhase = profileOn_ ? clk::now() : clk::time_point{};
    if ((playsStateStep() && tryStateStep(sourceValues, sourceCount)) || tryJunctionStep(sourceValues, sourceCount)) {
        if (profileOn_) {
            ++prof_.samples;
            prof_.solve += std::chrono::duration<double>(clk::now() - tPhase).count();
        }
        return node_;
    }
    settleNodes();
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

    prof_.samples += profileOn_;
    const auto tock = [&](double& acc) {
        if (profileOn_) {
            const auto now = clk::now();
            acc += std::chrono::duration<double>(now - tPhase).count();
            tPhase = now;
        }
    };

    loadSources(sourceValues, sourceCount);

    if (exact_ && stepExactSection()) {
        tock(prof_.solve);
        return finishLatchedStep(sourceValues, sourceCount, tPhase);
    }
    if (capSolves_ && !latches_.empty()) {  // left to the split, whose first span is this solve
        cap8.passes = cap8.used();
        cap8.remaining = cap8.budget = 0;
    }
    if (plays(route::affine) && !playsStateStep() && tryAffineNodes(sourceValues, sourceCount, tol)) {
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

    if (cap8.counts) {
        if (cap8.samples % 64 == 0)
            cap8.block.ns = -threadNs();
        cap8.began = std::chrono::steady_clock::now();
    }
    const long long fallbacksBefore = blockFallbacks_;
    plainBjtsActive_ = policy_.plainBjts && plainBjtsRevision_ == linearRebuilds();
    const bool routed = !folded && (single ? (plays(route::junction) && tryLoadedJunctionRoot()) || (capSolves_ && solveLoneOpAmp(kSolveCap, tol))
                                           : solveRootByRoute(maxIter, tol));
    cap8.goesOn &= !routed;
    if (K_ > 0 && !routed) {
        if (single && cap8.goesOn)
            vv_ = vvPrev_ = cap8.goV, ii_ = cap8.goI;
        const bool swept = single && cap8.raw & solver::NewtonContext::Eliminate && !lamp_.length && sweepTriodes(tol);
        cap8.eliminated += swept;
        // Today's cheap solve first, stage by stage or one plain Newton pass; what it misses goes to the held pieces from the last root.
        const bool stages = blockFallbackCooldown_ == 0 && blockRoots();
        cap8.rest -= cap8.rest > 0;
        bool cheap = capSolves_ && cap8.raw & solver::NewtonContext::Rails && !swept && !folded && lamp_.alone.empty() && (stages || !cap8.rest);
        if (cheap) {
            const int left = cap8.remaining;
            if (stages) {
                cap8.remaining = std::numeric_limits<int>::max();  // each stage has its own steps, their evaluations are capped
                solveRootBlocks(kCheapSteps, tol, slowLagActive(), adjustedTransfer, false);
            } else {
                auto ctx = makeNewtonContext();
                ctx.raw = solver::NewtonContext::LoadLine;
                ctx.tangentEnd = false;
                ctx.evalCap = (kCheapSteps + 1) * static_cast<long long>(rootDevices_.size());
                cap8.remaining = kCheapSteps;
                solver::RootNewton::pinDomains(ctx, staticBlockView());
                solver::RootNewton::solveRootsNewtonPass(ctx, kCheapSteps + 1, tol, false, true);
            }
            cheap = lastConverged_;
            cap8.eliminated += cheap;
            cap8.remaining = left;
            cap8.passes += cheap ? std::min<int>(newtonIters_, kCheapSteps) : kCheapSteps;
            if (!cheap) {
                const int over = std::max(0, left - (kMostSteps - cap8.used()));
                cap8.remaining -= over, cap8.budget -= over;
                vv_ = vvSafe_, ii_ = iiSafe_, (stages ? blockFallbackCooldown_ : cap8.rest) = blockFallbackCooldownLimit_;
            }
        }
        if (swept || cheap) {
            vvPrev_ = keptV_ = vv_;
            cap8.goesOn = false;
            keptV_[0] = NAN;  // its slopes were never taken
        } else if (single) {
            auto ctx = makeNewtonContext();
            ctx.keepBestOn = cap8.raw & solver::NewtonContext::KeepBest;
            ctx.evalCap = kNoCap;
            ctx.rescue = cap8.rescue.v.empty() ? nullptr : &cap8.rescue;
            ctx.keptStart = cap8.raw & solver::NewtonContext::KeptStart && keptV_ == vv_;
            if (auto& f = cap8.factors; f.keep > 0. || f.plain || f.packed) {
                f.network(ctx.Z, ctx.redCol, K_, gLeanStep & ImpedanceStamp && latches_.empty() && !lamp_.length ? std::array{linearRebuilds_, liveControlRevision_} : std::array{-1LL, -1LL});
                ctx.factors = &f;
            }
            if (!ctx.keptStart && ctx.keepBestOn)
                solver::RootNewton::heldDomains(ctx);
            else if (!ctx.keptStart)
                solver::RootNewton::pinDomains(ctx, staticBlockView());
            const bool start = cap8.keepTangent && !consecutiveStateRejects_ && solver::RootNewton::linearisedStart(ctx);
            cap8.helpers += start;
            const int steps = cap8.tangentSteps ? cap8.remaining : maxIter;
            if (ctx.keepBestOn)
                ctx.goOn[0] = &cap8.goV, ctx.goOn[1] = &cap8.goI, ctx.runaway = cap8.runaway;
            if (cap8.roundFirst)
                solver::gRoundLaws = 47;
            const bool drive = cap8.raw & solver::NewtonContext::DriveSteps && !ctx.rescue && solver::DriveNewton::solve(ctx, steps, tol);
            const auto* pair = cap8.raw & solver::NewtonContext::Eliminate && ctx.keptStart ? solver::RootNewton::eliminablePair(ctx, solver::RootNewton::kPairOuterRows) : nullptr;
            const bool folds = pair && solver::RootNewton::solvePairPass(ctx, pair, std::min(steps, 16) + ctx.keepBestOn, std::min(tol, modeTol_), vv_.data());
            cap8.eliminated += folds;
            if (!drive && !folds)
                solver::RootNewton::solveRootsNewtonPass(ctx, steps + ctx.keepBestOn, tol, cap8.predict && !ctx.keptStart, start);
            cap8.driven += drive;
            cap8.goesOn = ctx.keepBestOn && !drive && !lastConverged_ && std::isfinite(cap8.goV.empty() ? NAN : std::accumulate(cap8.goI.begin(), cap8.goI.end(), 0.));
            cap8.softened += ctx.softened > 0;
            // Continuation on the corner width, as smoothing Newton methods do (Chen and Mangasarian 1996, Qi and Sun 1993).
            solver::gRoundLaws = 0;
            if (cap8.roundFirst && lastConverged_) {
                const auto round = std::pair(vv_, ii_);
                solver::RootNewton::pinDomains(ctx, staticBlockView());
                solver::RootNewton::solveRootsNewtonPass(ctx, steps, tol, false, true);
                if (!lastConverged_) {
                    std::tie(vv_, ii_) = round;
                    ++cap8.helpers;
                }
            }
            for (int p = 0; cap8.repin && p < blockCount_ && cap8.remaining > 0 && solver::RootNewton::pinDomains(ctx, staticBlockView()); ++p)
                solver::RootNewton::solveRootsNewtonPass(ctx, cap8.remaining, tol, false, true);
            if (cap8.rescue.log.cost) {
                solver::RootNewton::tubeDrives(ctx, vv_.data(), ii_.data(), iv_.data());
                cap8.rescue.record(cap8.samples, cap8.used(), deviceEvals_, lastConverged_, vv_.data(), iv_.data(), ctx.Z.data(), K_);
            }
            if (cap8.predict)
                vvPrev2_ = vvPrev_;
            vvPrev_ = keptV_ = vv_;
            keptV_[0] = lastConverged_ ? keptV_[0] : NAN;
        } else if (folded || !latches_.empty())
            solveRootsNewton(maxIter, tol);
        else if (explicitRootsActive_ && !adjustedTransfer)
            solveRootGroups(maxIter, tol);
        else if ((explicitRootsActive_ || blockRoots() || !lamp_.alone.empty()) &&
                 (blockFallbackCooldown_ == 0 || (slowLagActive() && partCount_ > 1)))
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
    if (cap8.tangentSteps && K_ && !lastConverged_) {
        cap8.linearMiss = true;
        auto ctx = makeNewtonContext();
        if (cap8.raw & solver::NewtonContext::ExactPair)
            solver::RootNewton::exactPair(ctx, vvSafe_.data(), iiSafe_.data());
        if (cap8.raw & solver::NewtonContext::Rails && cap8.missedBefore < 8) {
            // Keep the last sample's currents where every iterate missed by more than those do; a longer run of that would
            // freeze the circuit. Without an op-amp rail to clamp the committed iterate, a transistor section can spike, so
            // hold there whenever the solve was cut.
            solver::RootNewton::residualInto(ctx, vvSafe_, vOc_, Z_, iiSafe_, F_);
            if (ctx.opAmps.empty() || !(lastResidual_ <= solver::RootNewton::maxAbs(F_, K_)))
                ii_ = iiSafe_, solver::RootNewton::projectCurrents(ctx);
            solver::OpAmpPieces::intoRails(ctx, vv_.data(), ii_.data());
        }
        if (!(cap8.raw & solver::NewtonContext::KeepBest))
            solver::RootNewton::projectCurrents(ctx);
        else if (keptBest_) {  // every iterate ran away: the last sample's currents may fit this drive better
            solver::RootNewton::residualInto(ctx, vvSafe_, vOc_, Z_, iiSafe_, F_);
            if (solver::RootNewton::maxAbs(F_, K_) < lastResidual_)
                vv_ = vvSafe_, ii_ = iiSafe_;
        }
        vvPrev2_ = vvPrev_ = vv_;
        cap8.remaining = -1;
    }
    // A comparator past its fold: the root on the rail it held is gone, and Newton started there cannot leave the
    // clamp. As switched-circuit simulators iterate a switch's state, start once more with it on its other rail.
    const bool restarts = !single && !(cap8.raw & solver::NewtonContext::NoRestart);
    if (restarts && cap8.remaining >= 0 && K_ > 0 && !lastConverged_ && !folded && deviceEvals_ < evalCap_ && seedOtherRails()) {
        solveRootsNewtonPass(maxIter, tol, false, true);
        if (lastConverged_)
            vvPrev_ = vv_;
    }
    // SPICE's source stepping within one sample: a solve that failed from its seed walks the drive
    // from the one the last accepted root solves to this sample's, each step seeding the next. It
    // runs where its cost is bounded, before a deadline or offline. As in ACME and guitarix, a step
    // that fails is halved and tried again from the last drive that solved.
    const bool bounded = deadline_ != deadline_.max() && blockBound();
    if (restarts && cap8.remaining >= 0 && K_ > 0 && !lastConverged_ && !folded && (bounded || deadline_ == deadline_.max() || unboundedRetry_) &&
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
            return cap8.remaining < 0 || deviceEvals_ >= evalCap_ || (bounded && std::chrono::steady_clock::now() >= deadline_);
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
    if (cap8.counts)
        ++cap8.nsCount[size_t(std::min<long long>((std::chrono::steady_clock::now() - cap8.began) / std::chrono::nanoseconds(50), 4095))];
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
    if (!latches_.empty() && (lastConverged_ || capSolves_) && !folded)
        splitAtSwitchEvents(adjustedTransfer, maxIter, tol);
    return finishLatchedStep(sourceValues, sourceCount, tPhase);
}

void EngineStep::writeProblem() {
    std::vector<double> out{double(cap8.samples), double(cap8.used()), double(cap8.linearMiss), double(K_), double(nRed_),
                            double(rootDevices_.size()), modeTol_, double(landsPowerTubes())};
    for (const auto& dev : rootDevices_) {
        double card[8]{};
        if (dev.kind == DeviceKind::Triode) {
            const auto& m = comp_.of<TriodeDevice>()[dev.compIndex].model;
            card[0] = m.p.kP2, card[1] = m.p.kPg, card[2] = m.p.kP, card[3] = m.gridConducts;
        } else if (dev.kind == DeviceKind::Pentode) {
            const auto& m = pentodes_[dev.compIndex].reefman;
            const QuadricEmission* const laws[] = {&kQuadricEL34, &kQuadric6L6GC, &kQuadric6V6S, &kQuadricEL84};
            card[0] = double(std::find(laws, laws + 4, m.quadric) - laws), card[1] = m.count, card[2] = m.grid_is, card[3] = m.grid_vt, card[4] = m.beta;
        }
        out.insert(out.end(), {double(dev.kind), double(dev.portBase), double(dev.numPorts), double(dev.activeRowBase), double(dev.numActiveRows)});
        out.insert(out.end(), card, card + 8);
    }
    out.insert(out.end(), redCol_.begin(), redCol_.begin() + nRed_);
    out.insert(out.end(), Z_.begin(), Z_.begin() + K_ * K_);
    for (const auto* v : {&vOc_, &vvSafe_, &iiSafe_, &vv_, &ii_})
        out.insert(out.end(), v->begin(), v->begin() + K_);
    const double size = double(out.size());
    std::fwrite(&size, sizeof(double), 1, cap8.problems);
    std::fwrite(out.data(), sizeof(double), out.size(), cap8.problems);
}

/// Every |v| at most `limit`, a NaN not. No early exit, so it compiles to packed compares.
static bool allWithin(const double* v, int count, double limit) noexcept {
    int outside = 0;
    for (int n = 0; n < count; ++n)
        outside += !(std::abs(v[n]) <= limit);
    return !outside;
}

const std::vector<double>& EngineStep::finishStep(const double* sourceValues, size_t sourceCount,
                                                   std::chrono::steady_clock::time_point phaseTime) {
    const auto tock = [&](double& phase) {
        if (profileOn_)
            phase += std::chrono::duration<double>(std::chrono::steady_clock::now() - phaseTime).count();
    };
    const double* nodeData = node_.data();
    const double* eoffData = eoff_.data();
    cap8.hits += cap8.linearMiss;
    lastAborted_ = deadline_ == deadline_.min() ||
        (!lastConverged_ && deadline_ != deadline_.max() && std::chrono::steady_clock::now() >= deadline_);
    // Past the work cap a solved iterate is the sample's answer; an unsolved one is rolled back like an abort.
    if (cap8.counts) {
        cap8.hitMask = (cap8.hitMask << 1) | cap8.linearMiss;
        const int steps = cap8.used();
        cap8.peak = std::max<long long>(cap8.peak, steps);
        size_t i = 0;
        for (int threshold : {8, 12, 16, 24, 32, 48})
            cap8.tail[i++] += steps > threshold;
        cap8.innerPeak = std::max(cap8.innerPeak, solver::PentodePairSolve::innerSteps);
        ++cap8.samples;
        cap8.block.evals += double(deviceEvals_ + cap8.swept), cap8.block.steps += steps;
        if (cap8.samples % 64 == 0) {
            cap8.block.ns += threadNs();
            if (cap8.blocks.size() < cap8.blocks.capacity())
                cap8.blocks.push_back(cap8.block);
            cap8.block = {};
        }
        cap8.stepSum += steps, cap8.sweptSum += cap8.swept;
        const long long evals = deviceEvals_ + std::exchange(cap8.swept, 0);
        cap8.evals += evals;
        ++cap8.stepCount[size_t(std::clamp(steps, 0, 63))];
        ++cap8.evalCount[size_t(std::min<long long>(evals, 4095))];
        cap8.over += steps > 8;
        cap8.misses += !lastConverged_;
        cap8.run = lastConverged_ ? 0 : cap8.run + 1;
        cap8.longest = std::max(cap8.longest, cap8.run);
    }
    if (cap8.dump && cap8.samples > cap8.dumpFrom && cap8.samples <= cap8.dumpEnd &&
        (cap8.used() > cap8.dumpOver || cap8.samples % 100 == 0 || !cap8.dumpOver)) {
        auto ctx = makeNewtonContext();
        const auto evals = deviceEvals_;
        solver::RootNewton::currentsOnlyInto(ctx, vv_, iv_);
        deviceEvals_ = evals;
        const double head[] = {double(cap8.samples), double(cap8.linearMiss), double(newtonIters_), lastResidual_,
                               double(cap8.used()), double(gridLimitHits_), double(limitHits_), double(lineTrials_),
                               double(K_), double(capState_.size()), double(indState_.size()), double(node_.size() + ctrlResValues_.size())};
        std::fwrite(head, sizeof(double), std::size(head), cap8.dump);
        std::fwrite(cap8.trace.data(), sizeof(double), cap8.trace.size(), cap8.dump);
        for (const auto* v : {&vv_, &ii_, &iv_, &vOc_, &vvSafe_})
            std::fwrite(v->data(), sizeof(double), size_t(K_), cap8.dump);
        for (const auto* v : {&capState_, &indState_, &node_, &ctrlResValues_})
            std::fwrite(v->data(), sizeof(double), v->size(), cap8.dump);
        const double n = double(cap8.events.size());
        std::fwrite(&n, sizeof(double), 1, cap8.dump);
        std::fwrite(cap8.events.data(), sizeof(double), cap8.events.size(), cap8.dump);
        cap8.trace.fill(0.);
    }
    if (cap8.problems && cap8.samples > 4800 && K_ && (cap8.used() > cap8.problemsOver || cap8.samples % 200 == 0))
        writeProblem();
    cap8.events.clear();
    const bool capped = !cap8.single() && deviceEvals_ >= evalCap_;
    const bool cappedMiss = capped && !lastAborted_ && !stateAcceptable();
    capped_ += capped;
    blockEvals_ += deviceEvals_;
    evalCap_ = kNoCap;
    // A solve that missed its stop still plays its best iterate, as LiveSPICE's does, inside the range checks below;
    // holding the last state instead drops the sample and leaves the circuit running a sample late.
    const bool unsolved = !cap8.linearMiss && !cap8.single() && !lastAborted_ && !capped && !stateAcceptable();
    // The silent settle of a circuit without a DC point still holds a miss, so one that never solves fails to load.
    constexpr double portLimit = 1e12;
    bool stateOk = !lastAborted_ && !cappedMiss && (!unsolved || (std::isfinite(lastResidual_) && !settling_));
    const bool packedChecks = gLeanStep & RangeCheck;
    if (packedChecks)
        stateOk = stateOk && allWithin(nodeData, N_, lim_.maxNodeVolts) && allWithin(vv_.data(), K_, portLimit) && allWithin(ii_.data(), K_, portLimit);
    else if (stateOk) {
        double maxVolts = 0.0;
        int maxIndex = -1;
        for (int n = 0; n < N_; ++n) {
            const double v = nodeData[n];
            const double av = std::abs(v);
            if (av > maxVolts) {
                maxVolts = av;
                maxIndex = n;
            }
            if (!(av <= lim_.maxNodeVolts)) {
                lastRejectNodeIndex_ = n;
                lastRejectNodeVolts_ = v;
                stateOk = false;
                break;
            }
        }
        lastMaxNodeVolts_ = maxVolts;
        lastMaxNodeIndex_ = maxIndex;
    }
    for (int k = 0; !packedChecks && stateOk && k < K_; ++k) {
        if (!(std::abs(vv_[static_cast<size_t>(k)]) <= portLimit) ||
            !(std::abs(ii_[static_cast<size_t>(k)]) <= portLimit))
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
        } else if (!cappedMiss || blockEvals_ == deviceEvals_) {
            // One that missed with its block's whole budget meets the same state next block, so it counts as a stall.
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
    if (cap8.damp) {
        // Trapezoidal keeps an error in a capacitor's current (an inductor's voltage) alternating undamped. A missed
        // sample stores the step's mean instead, backward Euler's value; charge and flux stay as solved.
        cap8.portV.resize(net_.capOf.size());
        for (size_t j = 0; j < net_.capOf.size(); ++j) {
            const double v = acrossPort(j, node_) + eoffData[j], swing = 0.5 * (v - std::exchange(cap8.portV[j], v));
            if (cap8.linearMiss && net_.capOf[j] >= 0)
                capState_[static_cast<size_t>(net_.capOf[j])] = v + swing;
            if (cap8.linearMiss && net_.indOf[j] >= 0)
                indState_[static_cast<size_t>(net_.indOf[j])] -= swing;
        }
    }
    tock(prof_.post);
    if (!unsolved)
        consecutiveStateRejects_ = 0;
    return node_;
}

}  // namespace wdf
