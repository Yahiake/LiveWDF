#include "wdf/EngineStep.h"
#include "wdf/DenseSolve.h"

namespace wdf {

// An op-amp inside its rails and slew limit is linear, so a circuit with no other nonlinear part plays one sample as one
// affine map of its states and sources. `tryAffineNodes` evaluates every node of that map and lets the generic commit
// follow. `tryStateStep` goes from states to next states and the one node the caller reads: the state-space form of the
// DK method (Yeh; Holters & Zölzer, ACME.jl) with no nonlinear current. A railed or slewing op-amp hands the sample to
// the generic solve, whose seeds `settleNodes` first rebuilds from the last sample the state step played.
// `tryJunctionStep` is the same step with the loaded junctions' currents as further inputs (the DK method's C i(v)): one
// small map gives their drives, the junction route's own Newton solves them, and a second gives the next states.

// Inputs of every map: 1, capacitor and inductor waves, sources, op-amp poles, current sources, junction currents.
double EngineStep::affineColumn(const AffineOffset& offset, int column) const noexcept {
    if (!column) return offset.c0;
    double sum = 0;
    for (const auto& [src, gain] : offset.coef)
        if (src + 1 + nCaps_ + nInds_ == column) sum += gain;
    return sum;
}

/// Node voltages one unit of an input makes with every root port open.
void EngineStep::openNodes(int column, std::vector<double>& nodes) const {
    std::fill(nodes.begin(), nodes.end(), 0.0);
    for (int j = 0; j < nLive_; ++j) {
        const int p = net_.liveCols[j];
        double wave = -affineColumn(net_.eoffAff[p], column);
        if (net_.capOf[p] >= 0 && column == 1 + net_.capOf[p]) wave += 1.0;
        if (net_.indOf[p] >= 0 && column == 1 + nCaps_ + net_.indOf[p]) wave -= 1.0;
        for (int n = 0; n < N_; ++n)
            nodes[n] += Xe_[size_t(n) * nLive_ + j] * wave;
    }
}

/// The capacitor and inductor waves the loaded node voltages of one unit leave behind, a row of `width` each.
void EngineStep::nextStates(int column, const double* nodes, double* next, int width) const {
    for (int p = 0; p < P_; ++p) {
        const int a = net_.epA[p], b = net_.epB[p], c = net_.capOf[p], l = net_.indOf[p];
        const double wave = 2.0 * ((a >= 0 ? nodes[a] : 0.0) - (b >= 0 ? nodes[b] : 0.0) + affineColumn(net_.eoffAff[p], column));
        if (c >= 0) next[size_t(c) * width + column] = wave - (column == 1 + c);
        if (l >= 0) next[size_t(nCaps_ + l) * width + column] = wave + (column == 1 + nCaps_ + l);
    }
}

std::vector<double> EngineStep::linearised(size_t input, int outputNode, std::span<const int> resistors, const std::vector<double>& sources,
                                           std::vector<double>& standing) const {
    const int passive = nCaps_ + nInds_, states = passive + nOpAmp_, size = states + 1 + int(resistors.size());
    const int poleBase = 1 + passive + nsrc_, portBase = poleBase + nOpAmp_, width = portBase + int(resistors.size());
    const auto formal = [&](int col) {
        return col < passive ? 1 + col : col < states ? poleBase + col - passive : col == states ? 1 + passive + int(input) : portBase + col - states - 1;
    };
    std::vector<double> amps, slopes;
    currents(vv_, amps, slopes);
    struct Pole { int port, device; double gain, held; };
    std::vector<Pole> poles;
    for (const auto& dev : rootDevices_)
        if (dev.kind == DeviceKind::OpAmp) {
            const auto& amp = opAmps_[dev.compIndex];
            const int o = dev.portBase;
            auto& pole = poles.emplace_back(o, int(dev.compIndex), 0.0, 1.0 / (std::clamp(opAmpAlpha_[dev.compIndex], 0.0, 1.0) * amp.openLoopGain));
            OpAmpEngineLaw::sourceVoltage(amp, vv_[o + 1] - vv_[o + 2], opAmpVp_[dev.compIndex], opAmpAlpha_[dev.compIndex], opAmpMaxDv_[dev.compIndex], false, &pole.gain);
        }
    const auto slope = [&](int row, int col) { return slopes[size_t(row) * K_ + col]; };
    Dense loaded(K_, std::vector<double>(K_)), volts(K_, std::vector<double>(size)), open(size, std::vector<double>(N_ + 1));
    for (int r = 0; r < K_; ++r)
        for (int c = 0; c < K_; ++c) {
            loaded[r][c] = r == c;
            for (const int m : redCol_) loaded[r][c] += Z_[size_t(r) * K_ + m] * slope(m, c);
        }
    for (int col = 0; col < size; ++col) {
        openNodes(formal(col), open[col]);
        if (col > states)
            for (int n = 0; n < N_; ++n) open[col][n] += linXe_[n][resistors[col - states - 1]] / net_.eG[resistors[col - states - 1]];
        for (int r = 0; r < K_; ++r) {
            volts[r][col] = open[col][rootPortInfo_[r].a] - open[col][rootPortInfo_[r].b] + affineColumn(net_.roffAff[r], formal(col));
            for (const auto& pole : poles)
                if (col == passive + pole.device) volts[r][col] -= Z_[size_t(r) * K_ + pole.port] * slope(pole.port, pole.port + 1) * pole.held;
        }
    }
    if (K_ && !solveInPlace(loaded, volts))
        return {};
    std::vector<double> next(size_t(passive) * width), out(size_t(size) * size);
    const auto across = [&](const std::vector<double>& nodes, int port) {
        return (net_.epA[port] >= 0 ? nodes[net_.epA[port]] : 0.0) - (net_.epB[port] >= 0 ? nodes[net_.epB[port]] : 0.0);
    };
    for (int col = 0; col < size; ++col) {
        auto& nodes = open[col];
        for (const int c : rootLayout_.nodeCol) {
            double current = 0.0;
            for (int m = 0; m < K_; ++m) current += slope(c, m) * volts[m][col];
            for (const auto& pole : poles)
                if (c == pole.port && col == passive + pole.device) current += slope(c, c + 1) * pole.held;
            for (int n = 0; n < N_; ++n) nodes[n] -= Xr_[size_t(n) * K_ + c] * current;
        }
        nextStates(formal(col), nodes.data(), next.data(), width);
        for (int s = 0; s < passive; ++s) out[size_t(s) * size + col] = next[size_t(s) * width + formal(col)];
        for (const auto& pole : poles)
            out[size_t(passive + pole.device) * size + col] =
                pole.gain * (volts[pole.port + 1][col] - volts[pole.port + 2][col] + (col == passive + pole.device ? pole.held : 0.0));
        out[size_t(states) * size + col] = nodes[outputNode];
        for (size_t p = 0; p < resistors.size(); ++p)
            out[(states + 1 + p) * size + col] = across(nodes, resistors[p]) + affineColumn(net_.eoffAff[resistors[p]], formal(col));
    }
    standing.clear();
    for (const int port : resistors) standing.push_back(across(node_, port) + net_.eoffAff[port].eval(sources));
    return out;
}

bool EngineStep::buildAffineNodePreview(int outputNode) {
    affineNodes_ = {};
    if (K_ != 3 * nOpAmp_ || nIsrc_ || nOpAmp_ > 32 ||
        powerSagEnabled_ || hasAdjustedLiveTransfer() || staticMode_)
        return decline("more than op-amps");
    if (!nOpAmp_ && outputNode < 0) return decline("no nonlinear part");  // the state step alone plays those
    // The clipped-root certificate excludes positive-feedback latches even if
    // their locally linear equations have a perfectly small residual.
    AffineRootPlan root;
    if (nOpAmp_ && !buildAffineRoot(root))
        return decline("op-amp rails soft, output class AB or clipped root not unique");
    const int m = nOpAmp_;
    if (int(root.rows.size()) != m)
        return false;

    const int passive = nCaps_ + nInds_;
    const int sourceBase = 1 + passive;
    const int poleBase = sourceBase + nsrc_;
    const int width = poleBase + m;
    const int out = N_ + m;
    if (size_t(width) * out > 1'000'000 ||
        size_t(width) * out * (nLive_ + m) > 30'000'000)
        return decline("map too large");
    AffineNodePlan plan;
    plan.inputs.resize(width);
    plan.outputs.resize(out);
    plan.coefficients.assign(size_t(width) * out, 0.0);
    plan.residualBound.resize(width);
    for (const auto& amp : root.rows) {
        double bound = 0.0;
        for (int r = 0; r < K_; ++r)
            bound = std::max(bound, std::abs(Z_[size_t(r) * K_ + amp.port]));
        plan.amps.push_back({amp.port, amp.pole, bound});
    }
    std::vector<double> nodes(N_ + 1), open(K_), drives(m);

    // Compose the existing Xe, Xr and certified op-amp inverse on each
    // formal input column. No calibration signal enters these coefficients.
    for (int col = 0; col < width; ++col) {
        openNodes(col, nodes);
        for (int r = 0; r < K_; ++r) {
            const auto& port = rootPortInfo_[r];
            open[r] = (nodes[port.a] - nodes[port.b]) + affineColumn(net_.roffAff[r], col);
        }
        for (int i = 0; i < m; ++i) {
            const auto& amp = root.rows[i];
            drives[i] = amp.conductance * open[amp.port] +
                        amp.differential * (open[amp.port + 1] - open[amp.port + 2]);
            if (col == poleBase + amp.pole) drives[i] += amp.poleGain;
        }
        double* output = plan.coefficients.data() + size_t(col) * out;
        for (int i = 0; i < m; ++i) {
            double current = 0;
            for (int k = 0; k < m; ++k)
                current += root.inverse[size_t(i) * m + k] * drives[k];
            output[N_ + i] = current;
        }
        for (int n = 0; n < N_; ++n) {
            double voltage = nodes[n];
            for (int i = 0; i < m; ++i)
                voltage -= Xr_[size_t(n) * K_ + root.rows[i].port] * output[N_ + i];
            output[n] = voltage;
        }
        // Bound the loaded-port residual of this column, including rounding
        // in both formulations of the node transfer.
        for (int r = 0; r < K_; ++r) {
            const auto& port = rootPortInfo_[r];
            const double pos = port.a < N_ ? output[port.a] : 0.0;
            const double neg = port.b < N_ ? output[port.b] : 0.0;
            double residual = ((pos - neg) + affineColumn(net_.roffAff[r], col)) - open[r];
            double magnitude = std::abs(pos) + std::abs(neg) + std::abs(open[r]);
            for (int j = 0; j < m; ++j) {
                const double drop = Z_[size_t(r) * K_ + root.rows[j].port] * output[N_ + j];
                residual += drop;
                magnitude += std::abs(drop);
            }
            const double bound = std::abs(residual) +
                2.0 * (width + m + 4) * std::numeric_limits<double>::epsilon() * magnitude;
            plan.residualBound[col] = std::max(plan.residualBound[col], bound);
        }
    }
    if (!std::all_of(plan.coefficients.begin(), plan.coefficients.end(),
                     [](double a) { return std::isfinite(a); }))
        return false;
    if (outputNode >= 0 && latches_.empty() && !exact_ && heldRails_.empty()) {
        const int rows = passive + m + 1;
        plan.played.resize(width);
        std::vector<double> next(size_t(rows) * width, 0.0);
        for (int col = 0; col < width; ++col) {
            const double* node = plan.coefficients.data() + size_t(col) * out;
            nextStates(col, node, next.data(), width);
            for (const auto& amp : plan.amps) {
                const auto pin = [&](int r) {
                    const auto [a, b] = net_.rp[r];
                    return (a >= 0 ? node[a] : 0.0) - (b >= 0 ? node[b] : 0.0) + affineColumn(net_.roffAff[r], col);
                };
                const double alpha = std::clamp(opAmpAlpha_[amp.model], 0.0, 1.0);
                next[size_t(passive + amp.model) * width + col] =
                    ((col == poleBase + amp.model) + alpha * opAmps_[amp.model].openLoopGain *
                     (pin(amp.port + 1) - pin(amp.port + 2))) / (1.0 + alpha);
            }
            next[size_t(passive + m) * width + col] = node[outputNode];
        }
        plan.states = {next, width};
        plan.output = outputNode;
        std::vector<int> columns(passive + m);
        for (int s = 0; s < passive + m; ++s) columns[s] = s < passive ? 1 + s : poleBase + s - passive;
        plan.modes.build(next, width, columns, passive);
    }
    plan.revision = linearRebuilds();
    affineNodes_ = std::move(plan);
    return true;
}

bool EngineStep::affineNodesReady(size_t sourceCount) const noexcept {
    return affineNodes_.revision == linearRebuilds() && !staticMode_ && plays(route::closed) && !powerSagEnabled_ &&
           !hasAdjustedLiveTransfer() && sourceCount >= size_t(nsrc_);
}

void EngineStep::loadAffineInputs(std::vector<double>& inputs, const double* sources) const noexcept {
    auto next = inputs.begin();
    *next++ = 1.0;
    next = std::copy(capState_.begin(), capState_.end(), next);
    next = std::copy(indState_.begin(), indState_.end(), next);
    next = std::copy_n(sources, nsrc_, next);
    std::copy(opAmpVp_.begin(), opAmpVp_.end(), next);
}

bool EngineStep::tryStateStep(const double* sources, size_t count) noexcept {
    if (!affineNodesReady(count))
        return false;
    auto& plan = affineNodes_;
    if (plan.cooldown > 0) {
        --plan.cooldown;
        return false;
    }
    auto& modes = plan.modes;
    const double *next = plan.states.out.data(), *poles = next + nCaps_ + nInds_;
    if (modes.built()) {
        if (plan.ahead) {
            plan.inputs[0] = 1.0;
            std::copy_n(sources, nsrc_, plan.inputs.begin() + 1 + nCaps_ + nInds_);
        } else {
            loadAffineInputs(plan.inputs, sources);
            modes.enter(plan.inputs);
        }
        modes.step(plan.inputs);
        poles = modes.read.out.data();
    } else {
        loadAffineInputs(plan.inputs, sources);
        plan.states.apply(plan.inputs);
    }
    for (int i = 0; i < nOpAmp_; ++i) {
        const auto& amp = opAmps_[i];
        if (amp.softRails || !(poles[i] >= amp.railLow() && poles[i] <= amp.railHigh()) ||
            !(std::abs(poles[i] - opAmpVp_[i]) <= opAmpMaxDv_[i])) {
            plan.cooldown = plan.retry - 1;
            plan.retry = std::min(16, 2 * plan.retry);
            return false;
        }
    }
    plan.retry = 1;
    if (modes.built()) {
        modes.commit();
    } else {
        std::copy_n(next, nCaps_, capState_.begin());
        std::copy_n(next + nCaps_, nInds_, indState_.begin());
    }
    std::copy_n(poles, nOpAmp_, opAmpVp_.begin());
    node_[plan.output] = poles[nOpAmp_];
    plan.inputs.swap(plan.played);
    plan.ahead = true;
    lastConverged_ = true;
    lastResidual_ = 0.0;
    consecutiveStateRejects_ = 0;
    ++affineNodeHits_;
    return true;
}

int EngineStep::stepStates(const double* sources, size_t count, size_t input, double* volts) noexcept {
    auto& plan = affineNodes_;
    auto& modes = plan.modes;
    if (!affineNodesReady(count)) return 0;
    const size_t first = 1 + nCaps_ + nInds_;
    plan.inputs[0] = 1.0;
    std::copy_n(sources, nsrc_, plan.inputs.begin() + first);
    modes.run(plan.inputs, int(first + input), volts);
    int played = detail::modeSpan;
    for (int i = 0; i < nOpAmp_; ++i) {
        const auto& amp = opAmps_[i];
        const double *pole = &modes.heard[size_t(i) * detail::modeSpan], low = amp.railLow(), high = amp.railHigh(), slew = opAmpMaxDv_[i];
        const auto holds = [&](int t) {
            return (pole[t] >= low) & (pole[t] <= high) & (std::abs(pole[t] - (t ? pole[t - 1] : opAmpVp_[i])) <= slew);
        };
        int held = !amp.softRails;
        for (int t = 0; t < detail::modeSpan; ++t) held &= holds(t);
        for (int t = 0; !held && t < played; ++t)
            if (amp.softRails || !holds(t)) played = t;
    }
    if (!played) return 0;
    modes.commit(played);
    for (int i = 0; i < nOpAmp_; ++i) opAmpVp_[i] = modes.heard[size_t(i) * detail::modeSpan + played - 1];
    plan.inputs[first + input] = volts[played - 1];
    plan.inputs.swap(plan.played);
    std::copy_n(&modes.heard[size_t(nOpAmp_) * detail::modeSpan], played, volts);
    node_[plan.output] = volts[played - 1];
    plan.retry = 1;
    affineNodeHits_ += played;
    return played;
}

/// Fold the linear network, and every op-amp and transistor the plan keeps linear, around its junction currents.
bool EngineStep::foldJunctionStates(LoadedJunctionPlan& plan, int outputNode, std::span<const int> readNodes) {
    if (outputNode < 0 || !plan.built() || plan.fullJunctions || !photoresistors_.empty() || !latches_.empty() || exact_ ||
        !heldRails_.empty())
        return decline("no output, photoresistor, latch or held rail");
    auto& map = plan.states;
    map.nodes = {outputNode};
    const auto read = [&](int node) { if (node >= 0) map.nodes.push_back(node); };
    std::ranges::for_each(readNodes, read);
    for (const auto& vca : vcas_) read(vca.control), read(vca.reference);
    for (const auto& bias : dbx200Biases_) read(bias.bases.pos), read(bias.bases.neg);
    for (const auto& ota : otas_) read(ota.bias.pos), read(ota.bias.neg);
    for (const auto& bbd : bucketBrigades_) read(bbd.input.pos), read(bbd.input.neg), read(bbd.clock.pos), read(bbd.clock.neg);
    for (const auto& rms : rmsDetectors_) read(rms.input.pos), read(rms.input.neg);
    for (const auto& g : plan.reverseCutoffs) map.ports.insert(map.ports.end(), {g.port, g.port + 1});
    for (const auto& pair : plan.pairs) map.ports.insert(map.ports.end(), {pair.firstPort, pair.secondPort});
    for (const auto& b : plan.buffers) map.ports.insert(map.ports.end(), {b.port, b.port + 1});

    const int k = K_, m = int(plan.laws.size()), passive = nCaps_ + nInds_, affineRows = int(plan.affineRows.size());
    const int poleBase = 1 + passive + nsrc_, currentBase = poleBase + nOpAmp_, linear = currentBase + nIsrc_, width = linear + m;
    std::vector<double> drives((m + plan.fets.size()) * linear), nodes(N_ + 1), open(k), volts(k), amps(k);
    std::vector<double> rest((passive + plan.linearPoles.size() + map.nodes.size() + map.ports.size()) * width);
    for (int col = 0; col < width; ++col) {
        openNodes(col, nodes);
        for (const auto& e : isrcRows_)
            if (col == currentBase + e.src) nodes[e.node] -= e.val;
        for (int r = 0; r < k; ++r)
            open[r] = nodes[rootPortInfo_[r].a] - nodes[rootPortInfo_[r].b] + affineColumn(net_.roffAff[r], col);
        for (int r = 0; r < k; ++r)
            volts[r] = detail::dot(&plan.openMap[size_t(r) * k], open.data(), k) + (col ? 0.0 : plan.offset[r]) +
                       (col >= linear ? plan.voltageMap[size_t(r) * m + col - linear] : 0.0);
        std::fill(amps.begin(), amps.end(), 0.0);
        if (!col) amps = plan.constant;
        for (const auto& pole : plan.linearPoles)
            if (col == poleBase + pole.device) {
                const double held = pole.currentGain * pole.historyGain;
                amps[pole.port] += held;
                for (int r = 0; r < k; ++r) volts[r] -= plan.affineMap[size_t(r) * affineRows + pole.affineRow] * held;
            }
        for (const auto& e : plan.injection)
            if (col == linear + e.col) amps[e.row] += e.value;
        for (const auto& e : plan.linear) amps[e.row] += e.value * volts[e.col];
        for (int n = 0; n < N_; ++n)
            for (const int r : rootLayout_.nodeCol) nodes[n] -= Xr_[size_t(n) * k + r] * amps[r];

        if (col < linear) {
            double* row = drives.data() + col;
            for (const auto& law : plan.laws) {
                *row = law.sense.gain * (volts[law.sense.port] - (law.sense.negativePort < 0 ? 0.0 : volts[law.sense.negativePort]));
                row += linear;
            }
            for (const auto& fet : plan.fets) *row = volts[fet.port + 1], row += linear;
        }
        nextStates(col, nodes.data(), rest.data(), width);
        double* row = rest.data() + size_t(passive) * width + col;
        for (const auto& pole : plan.linearPoles) {
            *row = pole.sourceGain * (volts[pole.port + 1] - volts[pole.port + 2]) + (col == poleBase + pole.device) * pole.historyGain;
            row += width;
        }
        for (const int n : map.nodes) *row = nodes[n], row += width;
        for (const int r : map.ports) *row = volts[r], row += width;
    }
    if (!std::ranges::all_of(drives, [](double a) { return std::isfinite(a); }) ||
        !std::ranges::all_of(rest, [](double a) { return std::isfinite(a); }))
        return decline("map not finite");
    map.drives = {drives, linear};
    map.rest = {rest, width};
    if (drives.empty()) {
        std::vector<int> columns(passive);
        std::iota(columns.begin(), columns.end(), 1);
        for (const auto& pole : plan.linearPoles) columns.push_back(poleBase + pole.device);
        map.modes.build(rest, width, columns, passive);
    }
    map.inputs.resize(width);
    map.played.resize(width);
    map.controls = ctrlResValues_;
    map.crossovers = comp_.dbx200Crossover;
    return true;
}

bool EngineStep::tryJunctionStep(const double* sources, size_t count) noexcept {
    auto& p = loadedJunction_;
    auto& map = p.states;
    // A plan starting cold or still on an earlier knob position, and a knob in motion, play the route over every node.
    if (!plays(route::states) || !plays(route::junction) || map.inputs.empty() || p.seed || railsReleased() || !hasLoadedJunctionPreview() ||
        p.controlRevision != liveControlRevision() || hasAdjustedLiveTransfer() || lamp_.length || count < size_t(nsrc_))
        return false;
    const int m = int(p.laws.size());
    loadSources(sources, count);
    loadAffineInputs(map.inputs, sources);
    if (map.modes.built() && !map.ahead) map.modes.enter(map.inputs);
    std::ranges::copy(isCur_, map.inputs.end() - m - nIsrc_);
    map.drives.apply(map.inputs);
    std::copy_n(map.drives.out.begin(), m, p.drive.begin());
    for (size_t f = 0; f < p.fets.size(); ++f) p.open[p.fets[f].port + 1] = map.drives.out[m + f];
    bool railed = false;
    const auto play = [&] {
        if (!solveLoadedJunctions()) return false;
        std::ranges::copy(p.q, map.inputs.end() - m);
        map.modes.built() ? map.modes.step(map.inputs) : map.rest.apply(map.inputs);
        const double* row = map.modes.built() ? map.modes.read.out.data() : map.rest.out.data() + nCaps_ + nInds_;
        for (const auto& pole : p.linearPoles) {
            const auto& amp = opAmps_[pole.device];
            const double slew = opAmpMaxDv_[pole.device];
            if (amp.softRails) return false;
            railed = !(*row >= amp.railLow() && *row <= amp.railHigh()) ||
                     (slew > 0.0 && std::abs(*row - opAmpVp_[pole.device]) > slew);
            if (railed) return false;
            ++row;
        }
        for (size_t n = 0; n < map.nodes.size(); ++n)
            if (!(std::abs(row[n]) <= lim_.maxNodeVolts)) return false;
        for (size_t r = 0; r < map.ports.size(); ++r) vt_[map.ports[r]] = row[map.nodes.size() + r];
        return loadedJunctionsHold();
    };
    if (!play()) {
        // The route over every node would repeat this solve: hand the sample to the railed plan or the generic solve.
        p.q = p.accepted;
        settleNodes();
        if (!railed || !swapRailedJunctions()) {
            p.seed = true;
            p.misses = std::min(6, p.misses + 1);
            p.cooldown = 1 << (p.misses - 1);
        }
        return false;
    }
    const double* row = map.rest.out.data();
    if (map.modes.built()) {
        map.modes.commit();
        row = map.modes.read.out.data();
    } else {
        std::copy_n(row, nCaps_, capState_.begin());
        std::copy_n(row += nCaps_, nInds_, indState_.begin());
        row += nInds_;
    }
    for (const auto& pole : p.linearPoles) opAmpVp_[pole.device] = *row++;
    for (int i = 0; i < m; ++i)
        if (p.laws[i].pole >= 0) opAmpVp_[p.laws[i].pole] = p.q[i];
    for (const int n : map.nodes) node_[n] = *row++;
    map.controls = ctrlResValues_;
    map.crossovers = comp_.dbx200Crossover;
    stepHeldDevices(sources, count);
    map.inputs.swap(map.played);
    map.ahead = true;
    p.accepted = p.q;
    countOffRails();
    lastConverged_ = true;
    lastResidual_ = 0.0;
    consecutiveStateRejects_ = 0;
    ++loadedJunctionHits_;
    ++affineNodeHits_;
    return true;
}

/// The reactive waves the modes stand for now, and in `played` those the last sample started with.
void EngineStep::leaveModes(const detail::ModalMap& modes, std::vector<double>& played, std::vector<double>& inputs) noexcept {
    modes.leave(modes.before, played);
    readModes(modes, inputs);
}

void EngineStep::readModes(const detail::ModalMap& modes, std::vector<double>& inputs) noexcept {
    modes.leave(modes.now, inputs);
    std::copy_n(inputs.begin() + 1, nCaps_, capState_.begin());
    std::copy_n(inputs.begin() + 1 + nCaps_, nInds_, indState_.begin());
}

void EngineStep::settleNodes() noexcept {
    if (std::exchange(loadedJunction_.states.ahead, false)) {
        // Play the last sample again over every node, from the states and controls it started with.
        auto& map = loadedJunction_.states;
        if (map.modes.built()) leaveModes(map.modes, map.played, map.inputs);
        const size_t from = railedAt_;
        const auto exchange = [&] {
            // The replay may have swapped in railed plans: the first of them left this one in its slot.
            auto& map = (railedAt_ == from ? loadedJunction_ : railedJunctions_[from]).states;
            auto at = std::swap_ranges(capState_.begin(), capState_.end(), map.played.begin() + 1);
            at = std::swap_ranges(indState_.begin(), indState_.end(), at) + nsrc_;
            std::swap_ranges(opAmpVp_.begin(), opAmpVp_.end(), at);
            ctrlResValues_.swap(map.controls);
            comp_.dbx200Crossover.swap(map.crossovers);
        };
        exchange();
        loadSources(map.played.data() + 1 + nCaps_ + nInds_, size_t(nsrc_));
        std::copy_n(map.played.begin() + 1 + nCaps_ + nInds_ + nsrc_ + nOpAmp_, nIsrc_, isCur_.begin());
        assembleDrive();
        openCircuitVoltages(false);
        if (tryLoadedJunctionRoot()) reconstructNodes(false);
        vvPrev_ = vvPrev2_ = vv_;
        exchange();
    }
    if (!std::exchange(affineNodes_.ahead, false)) return;
    auto& plan = affineNodes_;
    if (plan.modes.built()) leaveModes(plan.modes, plan.played, plan.inputs);
    std::fill(node_.begin(), node_.end(), 0.0);
    std::fill(ii_.begin(), ii_.end(), 0.0);
    const double* row = plan.coefficients.data();
    for (const double x : plan.played) {
        for (int n = 0; n < N_; ++n) node_[n] += row[n] * x;
        for (int j = 0; j < nOpAmp_; ++j) ii_[plan.amps[j].port] += row[N_ + j] * x;
        row += plan.outputs.size();
    }
    const double* sources = plan.played.data() + 1 + nCaps_ + nInds_;
    for (int r = 0; r < K_; ++r)
        vv_[r] = acrossVec(net_.rp[r], node_) + net_.roffAff[r].eval(sources, size_t(nsrc_));
    vvPrev_ = vvPrev2_ = vv_;
}

bool EngineStep::tryAffineNodes(const double* sources, size_t count, double tolerance) noexcept {
    auto& plan = affineNodes_;
    if (plan.amps.empty() || !affineNodesReady(count))
        return false;
    loadAffineInputs(plan.inputs, sources);
    const int nout = int(plan.outputs.size());
    double* LIVEWDF_RESTRICT out = plan.outputs.data();
    const double* LIVEWDF_RESTRICT row = plan.coefficients.data();
    std::copy_n(row, nout, out);
    for (size_t col = 1; col < plan.inputs.size(); ++col) {
        row += nout;
        const double x = plan.inputs[col];
        for (int n = 0; n < nout; ++n)
            out[n] += row[n] * x;
    }
    for (int n = 0; n < N_; ++n)
        if (!(std::abs(out[n]) <= lim_.maxNodeVolts))
            return false;
    const auto node = [&](int n) { return n == N_ ? 0.0 : out[n]; };
    for (int r = 0; r < K_; ++r) {
        const auto& rp = rootPortInfo_[r];
        vt_[r] = (node(rp.a) - node(rp.b)) + roff_[r];
        const double delta = vt_[r] - vv_[r];
        if (!(delta >= -stepDown_[r] && delta <= stepUp_[r]))
            return false;
    }
    double error = plan.residualBound[0];
    for (size_t col = 1; col < plan.inputs.size(); ++col)
        error += std::abs(plan.inputs[col]) * plan.residualBound[col];
    for (int j = 0; j < nOpAmp_; ++j) {
        const auto& amp = plan.amps[j];
        const int r = amp.port, ci = amp.model;
        const auto& model = opAmps_[ci];
        if (model.softRails || model.hasClassABOutput())
            return false;
        double slope;
        const double v = OpAmpEngineLaw::sourceVoltage(model, vt_[r+1] - vt_[r+2], opAmpVp_[ci],
                                                      opAmpAlpha_[ci], opAmpMaxDv_[ci], false, &slope);
        if (!(slope > 0.0))
            return false;
        const double current = (model.outputVoltageWeight() * vt_[r] - v) / model.outputImpedance;
        error += amp.impedanceBound * std::abs(current - out[N_ + j]);
        iv_[r] = current;
        iv_[r+1] = iv_[r+2] = 0.0;
    }
    if (!(error <= tolerance))
        return false;
    commitCompiledRoot(error);
    std::copy_n(out, N_, node_.begin());
    ++affineNodeHits_;
    return true;
}
void EngineStep::swapAffineNodePreview(EngineStep& prepared) noexcept {
    settleNodes();
    std::swap(affineNodes_, prepared.affineNodes_);
    resetAffineMotion();
    if (!affineNodes_.coefficients.empty())
        affineNodes_.revision = linearRebuilds();
}

}  // namespace wdf
