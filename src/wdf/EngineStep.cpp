#include "wdf/EngineStep.h"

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

// Each feedback group by Newton on its own ports, in signal order, from the trend of the last two samples, and again while
// another group's currents still move its drive: block Gauss-Seidel, which ends where the joint solve does. False leaves
// the sample to that solve.
bool EngineStep::solveFeedbackGroups() noexcept {
    constexpr double stop = 2e-5, land = 3e-3;  // a step this small leaves about its square
    for (int k = 0; k < K_; ++k)
        iv_[k] = 2. * ii_[k] - std::exchange(iiBefore_[k], ii_[k]);
    double spent = 0.;  // in steps of the joint solve, by the groups' shares of its unknowns
    for (bool first = true, moved = true; std::exchange(moved, false); first = false)
        for (auto& g : feedback_) {
            const int n = static_cast<int>(g.ports.size()), m = static_cast<int>(g.active.size()), others = static_cast<int>(g.others.size());
            double by = 0.;
            for (int r = 0; r < n; ++r) {
                double open = vOc_[g.ports[r]];
                for (int c = 0; c < others; ++c)
                    open -= g.in[r * others + c] * iv_[g.others[c]];
                g.by[r] = open - g.open[r];
                g.open[r] = open;
                by = std::max(by, std::abs(g.by[r]));
                if (first)
                    g.v[r] = vv_[g.ports[r]];
            }
            if (!first && by <= stop)
                continue;
            if (spent >= kGroupSteps)
                return false;
            moved = true;
            // The port voltages at the currents `c`, and how far they went. Its sum shows a NaN, which a maximum passes over.
            const auto advance = [&](double& step) {
                const int u = static_cast<int>(g.used.size());
                double sum = step = 0.;
                for (int r = 0; r < n; ++r) {
                    double v = g.open[r];
                    for (int k = 0; k < u; ++k)
                        v -= g.Zused[r * u + k] * g.c[k];
                    step = std::max(step, std::abs(v - g.v[r])), sum += v;
                    g.next[r] = v;
                }
                return std::abs(sum) < 1e7;
            };
            double step = HUGE_VAL;
            if (!first && by <= land) {  // on the tangents of its last step
                const int u = static_cast<int>(g.used.size());
                spent += .25 * m / nRed_;
                for (int k = 0; k < u; ++k) {
                    const double* s = g.J.data() + g.activeRow[g.used[k]] * n;
                    g.b[k] = std::inner_product(s, s + n, g.by.data(), 0.);
                }
                detail::solveLUData(g.A.data(), g.pivots.data(), g.b.data(), u);
                for (int k = 0; k < u; ++k)
                    g.c[k] += g.b[k];
                if (!advance(step))
                    return false;
                g.v.swap(g.next);
                step = 0.;
            }
            while (step > land) {
                if (spent >= kGroupSteps)
                    return false;
                spent += static_cast<double>(m) / nRed_;
                ++newtonIters_;
                for (const RootDevice& dev : g.devices) {
                    if (dev.kind == DeviceKind::Triode)
                        g.pins[dev.portBase] = g.v[dev.portBase] < 0. ? 2 : 0;  // cold; one that belongs on its short flips until the steps run out
                    solver::RootResidual::currentsForDevice(dev, comp_, ctrlResValues_.data(), pentodes_.data(), bjts_.data(), opAmps_.data(), opAmpVp_.data(),
                        opAmpAlpha_.data(), opAmpMaxDv_.data(), staticMode_, g.pins.data(), Z_.data(), n, g.v.data(), g.i.data(), g.J.data(), deviceEvals_);
                }
                g.use();
                const int u = static_cast<int>(g.used.size());
                int row = 0;
                for (const RootDevice& dev : g.devices)
                    for (; row < u && g.activeRow[g.used[row]] < dev.portBase + dev.numPorts; ++row) {
                        const int a = g.activeRow[g.used[row]];
                        double* to = g.A.data() + row * u;
                        g.c[row] = g.i[a];
                        std::fill_n(to, u, 0.);
                        to[row] = 1.;
                        for (int p = dev.portBase; p < dev.portBase + dev.numPorts; ++p) {
                            const double s = g.J[a * n + p];
                            const double* z = g.Zused.data() + p * u;
                            g.c[row] += s * (g.open[p] - g.v[p]);
                            for (int c = 0; c < u; ++c)
                                to[c] += s * z[c];
                        }
                    }
                if (!detail::factorLUData(g.A.data(), g.pivots.data(), u))
                    return false;
                detail::solveLUData(g.A.data(), g.pivots.data(), g.c.data(), u);
                if (!advance(step))
                    return false;
                bool limited = false;
                for (const RootDevice& dev : g.devices) {
                    const int p = dev.portBase;
                    if (dev.kind == DeviceKind::Diode) {
                        g.next[p] = comp_.of<DiodeDevice>()[dev.compIndex].model.limit(g.v[p], g.next[p], limited);
                    } else if (dev.kind == DeviceKind::Pentode) {
                        g.next[p + 1] = pentodes_[dev.compIndex].limitGrid(g.v[p + 1], g.next[p + 1], limited);
                        if (g.v[p] > 0. && g.next[p] < 0.)  // the plate law bends at the cathode's voltage: on from the bend
                            g.next[p] = 0., limited = true;
                    }
                }
                if (limited)
                    step = HUGE_VAL;
                g.v.swap(g.next);
            }
            for (const int p : g.active)
                iv_[p] = 0.;
            for (size_t k = 0; k < g.used.size(); ++k)
                iv_[g.active[g.used[k]]] = g.c[k];
        }
    for (const auto& g : feedback_) {
        for (size_t r = 0; r < g.ports.size(); ++r)
            vv_[g.ports[r]] = g.v[r];
        for (const RootDevice& dev : g.devices)
            triodeDomainPin_[g.ports[dev.portBase]] = g.pins[dev.portBase];
    }
    ii_ = iv_;
    cap_.passes += static_cast<int>(std::ceil(spent));
    lastConverged_ = true;
    lastResidual_ = stop;
    return true;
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
    const int steps = cap_.splitLeft - (cap_.splitLeft > kSplitEnd ? 3 : 1);  // a cut ends on one solve more
    if (capSolves_)
        cap_.remaining = steps;
    solveRootsNewtonPass(capSolves_ ? steps + 1 : maxIter, tol, false, true);
    const int used = capSolves_ ? steps - cap_.remaining : static_cast<int>(newtonIters_ - before);
    ++cap_.spans, cap_.spanSteps += used, cap_.splitLeft -= used;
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
    cap_.spans = 0;
    cap_.splitLeft = kMostSteps - usedSteps();
    const int solved = cap_.budget - usedSteps() + cap_.passes;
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
    const auto spent = [&] { return capSolves_ && (cap_.splitLeft <= kSplitEnd || cap_.spans >= 8); };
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
        cap_.remaining = solved;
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
        if (restarted())
            return out;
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

/// Every |v| at most `limit`, a NaN not. No early exit, so it compiles to packed compares.
static bool allWithin(const double* v, int count, double limit) noexcept {
    int outside = 0;
    for (int n = 0; n < count; ++n)
        outside += !(std::abs(v[n]) <= limit);
    return !outside;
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

    newtonIters_ = 0;
    deviceEvals_ = 0;
    lineTrials_ = 0;
    limitHits_ = 0;
    gridLimitHits_ = 0;
    keptBest_ = false;
    lastBlockFallback_ = false;
    lastStateRejected_ = false;
    lastMaxNodeIndex_ = -1;
    lastMaxNodeVolts_ = 0.0;
    lastRejectNodeIndex_ = -1;
    lastRejectNodeVolts_ = 0.0;

    // If the same state keeps failing, restoring it has become the wrong
    // repair: every sample repeats the same doomed warm-start search. Re-
    // anchor to the DC operating point after a sustained stall and solve
    // the current sample from there. This recovery runs only after
    // consecutive rejected samples, not on normal switch changes.
    cap_.remaining = std::numeric_limits<int>::max();
    cap_.spanSteps = cap_.passes = 0;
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
    const solver::PentodePairSolve::Rounds rounds(capSolves_ ? kPairRounds : 0, capSolves_ ? kPairCall : 0);
    const int closing = (cap_.raw & solver::NewtonContext::KeepBest) != 0;  // a cut there ends on one solve more
    if (capSolves_ && K_)
        cap_.remaining = cap_.budget = std::min(kSolveCap + (loadedJunction_.built() ? kRouteSteps : 0), kMostSolves - closing);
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
    if (railsReleased()) swapRailedJunctions(true);  // the plan before checks its rails on this very sample
    work_ += xeVals_.size() + xrVals_.size() + nodeWork * (N_ + nCaps_ + K_);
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
        cap_.passes = usedSteps() + 1;
        cap_.remaining = cap_.budget = 0;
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

    const long long fallbacksBefore = blockFallbacks_;
    choosePlainBjts();
    const bool routed = !folded && (capSolves_ ? (plays(route::junction) && tryLoadedJunctionRoot()) || solveLoneOpAmp(kSolveCap, tol)
                                               : solveRootByRoute(maxIter, tol));
    cap_.goesOn &= !routed;
    if (cap_.remaining < 0)  // the route's steps come out of the split, the closing solve stays
        cap_.passes -= cap_.remaining, cap_.remaining = 0;
    if (capSolves_ && !folded && !routed && hasMonotoneClassAB()) {  // its bracket missed after `kSolveCap` rounds
        cap_.passes += kSolveCap;
        cap_.remaining = cap_.budget = latches_.empty() ? kMostSolves - kSolveCap - closing : 0;
    }
    if (K_ > 0 && !routed) {
        if (capSolves_ && cap_.goesOn)
            vv_ = vvPrev_ = cap_.goV, ii_ = cap_.goI;
        const bool tubes = capSolves_ && cap_.raw & solver::NewtonContext::Eliminate && !lamp_.length;
        sweepRest_ -= sweepRest_ > 0, feedbackRest_ -= feedbackRest_ > 0;
        bool swept = tubes && !sweepRest_ && sweepTriodes(tol);
        if (!swept && !sweepRest_)
            sweepRest_ = blockFallbackCooldownLimit_;
        if (tubes && !swept && !feedback_.empty() && !feedbackRest_ && !folded && lamp_.alone.empty() && latches_.empty()) {
            swept = solveFeedbackGroups();
            if (swept) {
                feedbackWait_ = blockFallbackCooldownLimit_;
            } else {
                cap_.passes += kGroupSteps;
                const int over = std::max(0, cap_.remaining - (kMostSteps - usedSteps()));
                cap_.remaining -= over, cap_.budget -= over;
                feedbackRest_ = feedbackWait_, feedbackWait_ = std::min(2 * feedbackWait_, 4096);  // a circuit they never settle keeps the joint solve
            }
        }
        // The cheap solve first, stage by stage or one plain Newton pass; what it misses goes to the held pieces from the last root.
        const bool stages = blockFallbackCooldown_ == 0 && blockRoots();
        cap_.rest -= cap_.rest > 0;
        bool cheap = capSolves_ && cap_.raw & solver::NewtonContext::Rails && !swept && !folded && lamp_.alone.empty() && (stages || !cap_.rest) &&
                     cap_.remaining >= 2 * kCheapSteps;
        if (cheap) {
            const int left = cap_.remaining;
            if (stages) {
                cap_.remaining = std::numeric_limits<int>::max();  // each stage has its own steps, their evaluations are capped
                solveRootBlocks(kCheapSteps, tol, slowLagActive(), adjustedTransfer, false);
            } else {
                auto ctx = makeNewtonContext();
                ctx.raw = solver::NewtonContext::LoadLine;
                ctx.tangentEnd = false;
                ctx.tries = true;
                ctx.evalCap = (kCheapSteps + 1) * static_cast<long long>(rootDevices_.size());
                cap_.remaining = kCheapSteps;
                solver::RootNewton::pinDomains(ctx, staticBlockView());
                solver::RootNewton::solveRootsNewtonPass(ctx, kCheapSteps + 1, tol, false, true);
            }
            cheap = lastConverged_;
            cap_.remaining = left;
            cap_.passes += cheap || !stages ? std::min<int>(newtonIters_, kCheapSteps) : kCheapSteps;
            if (!cheap) {
                const int over = std::max(0, left - (kMostSteps - usedSteps()));
                cap_.remaining -= over, cap_.budget -= over;
                vv_ = vvSafe_, ii_ = iiSafe_, (stages ? blockFallbackCooldown_ : cap_.rest) = blockFallbackCooldownLimit_;
            }
        }
        if (swept || cheap) {
            vvPrev_ = keptV_ = vv_;
            cap_.goesOn = false;
            keptV_[0] = NAN;  // its slopes were never taken
        } else if (capSolves_) {
            auto ctx = makeNewtonContext();
            ctx.keepBestOn = cap_.raw & solver::NewtonContext::KeepBest;
            ctx.evalCap = kNoCap;
            const int free = std::clamp(kMostSolves - ctx.keepBestOn - usedSteps() - cap_.remaining, 0, kFreeChanges);  // `best` ends a cut on one step more
            ctx.freeChanges = free;
            cap_.picks.begin();
            ctx.picks = &cap_.picks;
            ctx.keptStart = cap_.raw & solver::NewtonContext::KeptStart && keptV_ == vv_;
            if (cap_.raw & solver::NewtonContext::LoadLine) {
                cap_.factors.network(ctx.Z, ctx.redCol, K_);
                ctx.factors = &cap_.factors;
            }
            if (!ctx.keptStart && ctx.keepBestOn)
                solver::RootNewton::heldDomains(ctx);
            else if (!ctx.keptStart)
                solver::RootNewton::pinDomains(ctx, staticBlockView());
            const int steps = cap_.remaining;
            if (ctx.keepBestOn)
                ctx.goOn[0] = &cap_.goV, ctx.goOn[1] = &cap_.goI;
            const auto* pair = cap_.raw & solver::NewtonContext::Eliminate && ctx.keptStart ? solver::RootNewton::eliminablePair(ctx) : nullptr;
            const bool folds = pair && solver::RootNewton::solvePairPass(ctx, pair, std::min(steps, 16) + ctx.keepBestOn, std::min(tol, modeTol_), vv_.data());
            if (!folds)
                solver::RootNewton::solveRootsNewtonPass(ctx, steps + ctx.keepBestOn, tol, false);
            cap_.budget += free - ctx.freeChanges;
            cap_.goesOn = ctx.keepBestOn && !lastConverged_ && std::isfinite(cap_.goV.empty() ? NAN : std::accumulate(cap_.goI.begin(), cap_.goI.end(), 0.));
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
    if (capSolves_ && K_ && !lastConverged_) {
        auto ctx = makeNewtonContext();
        if (cap_.raw & solver::NewtonContext::Rails)
            solver::OpAmpPieces::intoRails(ctx, vv_.data(), ii_.data());
        if (!(cap_.raw & solver::NewtonContext::KeepBest))
            solver::RootNewton::projectCurrents(ctx);
        vvPrev2_ = vvPrev_ = vv_;
        cap_.remaining = -1;
    }
    // A comparator past its fold: the root on the rail it held is gone, and Newton started there cannot leave the
    // clamp. As switched-circuit simulators iterate a switch's state, start once more with it on its other rail.
    if (!capSolves_ && K_ > 0 && !lastConverged_ && !folded && deviceEvals_ < evalCap_ && seedOtherRails()) {
        solveRootsNewtonPass(maxIter, tol, false, true);
        if (lastConverged_)
            vvPrev_ = vv_;
    }
    // SPICE's source stepping within one sample: a solve that failed from its seed walks the drive
    // from the one the last accepted root solves to this sample's, each step seeding the next.
    // As in ACME and guitarix, a step that fails is halved and tried again from the last drive that solved.
    if (!capSolves_ && K_ > 0 && !lastConverged_ && !folded && deviceEvals_ < evalCap_) {
        for (int r = 0; r < K_; ++r) {
            double start = vvSafe_[static_cast<size_t>(r)];
            for (int c = 0; c < K_; ++c)
                start += Z_[static_cast<size_t>(r) * K_ + c] * iiSafe_[static_cast<size_t>(c)];
            vOcStart_[static_cast<size_t>(r)] = start;
        }
        vOcTarget_ = vOc_;
        vvOwn_ = vv_, iiOwn_ = ii_;
        const double own = lastResidual_;
        vv_ = vvSafe_;
        vvPrev_ = vvSafe_;
        const auto spent = [&] { return deviceEvals_ >= evalCap_; };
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
            vv_ = vvOwn_, ii_ = iiOwn_, lastResidual_ = own;  // the walk's iterate solves a part of the drive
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
    work_ += lawWork * deviceEvals_;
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
    // Tangents, or an op-amp held on a drawn piece, can leave the range. The rails bound the op-amps, the device laws the rest.
    if (capSolves_ && !allWithin(node_.data(), N_, lim_.maxNodeVolts)) {
        if (cap_.goesOn)
            vv_ = cap_.goV, ii_ = cap_.goI;
        else if (cap_.raw & solver::NewtonContext::Rails)
            solver::OpAmpPieces::intoRails(makeNewtonContext(), vv_.data(), ii_.data());
        reconstructNodes(adjustedTransfer);
    }
    if (!latches_.empty() && (lastConverged_ || capSolves_) && !folded)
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
    const bool capped = !capSolves_ && deviceEvals_ >= evalCap_;
    capped_ += capped;
    blockEvals_ += deviceEvals_;
    evalCap_ = kNoCap;
    // A solve that missed its stop still plays its best iterate, as LiveSPICE's does, inside the range checks below;
    // holding the last state instead drops the sample and leaves the circuit running a sample late.
    const bool unsolved = !capSolves_ && !stateAcceptable();
    // The silent settle of a circuit without a DC point still holds a miss, so one that never solves fails to load.
    bool stateOk = !unsolved || (std::isfinite(lastResidual_) && !settling_);
    if (stateOk) {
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
        consecutiveStateRejects_ += !capped;  // a spent block is no stall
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
        ++stateRejections_;
        ++consecutiveStateRejects_;
        cap_.goesOn = false;
        // Not the last sample again: the circuit starts over from rest, whose DC solve is a copy here.
        if (restarted()) {
            returnToRest();
            if (capSolves_)
                consecutiveStateRejects_ = 0;  // uncapped, a run of them re-anchors at the controls as they are now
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
    stepHeldDevices(sourceValues, sourceCount);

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
    return node_;
}

}  // namespace wdf
