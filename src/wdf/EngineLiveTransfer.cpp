#include "wdf/Engine.h"
#include "wdf/DenseSolve.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <numeric>
#include <tuple>

namespace wdf {

bool Engine::copyLiveValues(Circuit& to) const noexcept {
    if (to.res.size() != circuit_.res.size() || to.pots.size() != circuit_.pots.size() || to.varRes.size() != circuit_.varRes.size())
        return false;
    for (size_t i = 0; i < circuit_.res.size(); ++i)
        to.res[i].value = circuit_.res[i].value;
    for (size_t i = 0; i < circuit_.pots.size(); ++i)
        to.pots[i].position = circuit_.pots[i].position;
    for (size_t i = 0; i < circuit_.varRes.size(); ++i)
        to.varRes[i].position = circuit_.varRes[i].position;
    return true;
}

bool Engine::captureLiveTransferSetup(LiveTransferSetup& setup, bool planOnly) const noexcept {
    if (setup.prepared_ || hasAdjustedLiveTransfer() == planOnly || !plays(route::closed) || powerSagEnabled_ ||
        !copyLiveValues(setup.circuit_))
        return false;

    setup.owner_ = this;
    setup.planOnly_ = planOnly;
    setup.maskCount_ = 0;
    setup.affineRevision_ = mixedAffineRevision();
    if (const int index = mixedAffineBlock(); planOnly && index >= 0) {
        for (const auto& plan : newtonBlocks_[static_cast<size_t>(index)].alternateLinearSlopes)
            setup.affineMasks_[setup.maskCount_++] = plan.linearSlopeMask;
    }
    setup.rate_ = fs_;
    setup.gridCurrent_ = gridCurrent_;
    setup.linearRevision_ = linearRebuilds();
    setup.controlRevision_ = liveControlRevision();
    setup.refreshLamp_ = lamp_.period > 0 && !lamp_.quick;
    setup.capState_ = capState_;
    setup.indState_ = indState_;
    setup.liveResistors_ = adjustableResistors_;
    return true;
}

Engine::LiveTransferSetup Engine::LiveTransferSetup::makePeer() {
    if (!baseCircuit_)
        baseCircuit_ = std::make_shared<BaseCircuitIdentity>();
    LiveTransferSetup peer(circuit_);
    peer.baseCircuit_ = baseCircuit_;
    return peer;
}

void Engine::LiveTransferSetup::build(size_t inputSource, unsigned routes) {
    prepared_ = std::make_unique<Engine>(circuit_, rate_, gridCurrent_);
    if (!planOnly_) {
        prepared_->prepareLiveControls();
        prepared_->addLiveResistors(liveResistors_);
    }
    const bool prepareAffine = routes & route::mixed && !planOnly_;
    if (planOnly_ || prepareAffine)
        prepared_->prepareCircuitPlan();
    if (routes & route::lag)
        prepared_->prepareSlowLag();
    if (prepareAffine)
        prepared_->prepareMixedAffineReduction(inputSource);
    else if (maskCount_ && prepared_->canPrepareMixedAffineReduction(inputSource))
        prepared_->compileMixedAffinePlans(std::span(affineMasks_).first(maskCount_));
}

void Engine::LiveTransferSetup::prepareRoutes(size_t inputSource, int outputNode, unsigned routes, bool allowOutputOnly,
                                              double requestedPeak, bool allowPad, std::span<const int> readNodes,
                                              const Engine* lampSource, const Engine* twin) {
    if (!prepared_)
        return;
    routes_ = routes;
    // Performance screening may leave the worker at the end of its test signal.
    // Compile each channel at its physical DC point. Live histories stay on the recipient.
    prepared_->reset();
    if (routes & route::lamp && !lampSource && refreshLamp_) {
        prepared_->capState_ = capState_;
        prepared_->indState_ = indState_;
    }
    prepared_->prepareRoutes(inputSource, outputNode, routes, allowOutputOnly, requestedPeak, allowPad, readNodes, refreshLamp_,
                             lampSource, twin);
}

bool Engine::LiveTransferSetup::prepareCompiledPreviewPair(LiveTransferSetup& peer, size_t inputSource,
                                                           int outputNode, bool allowOutputOnly,
                                                           double requestedPeak, bool allowPad, std::span<const int> readNodes) {
    const bool fresh = !routes_ && !peer.routes_;
    const unsigned routes = route::forMode(route::Mode::previewLive);
    prepareRoutes(inputSource, outputNode, routes, allowOutputOnly, requestedPeak, allowPad, readNodes);
    const auto sameValues = [](const auto& a, const auto& b, auto field) {
        return std::ranges::equal(a, b, {}, field, field);
    };
    // Only these three sets of values can differ between snapshots of a shared
    // base circuit. Model cards, wiring and the other components came from the same copy.
    const bool sameSnapshot = fresh && prepared_ && peer.prepared_ &&
        baseCircuit_ && baseCircuit_ == peer.baseCircuit_ &&
        rate_ == peer.rate_ && gridCurrent_ == peer.gridCurrent_ && planOnly_ == peer.planOnly_ &&
        maskCount_ == peer.maskCount_ && affineMasks_ == peer.affineMasks_ &&
        sameValues(circuit_.res, peer.circuit_.res, &Res::value) &&
        sameValues(circuit_.pots, peer.circuit_.pots, &Pot::position) &&
        sameValues(circuit_.varRes, peer.circuit_.varRes, &VarRes::position);
    const Engine* twin = sameSnapshot ? prepared_.get() : nullptr;
    if (sameSnapshot && prepared_->lamp_.period) {
        peer.prepareRoutes(inputSource, outputNode, routes, allowOutputOnly, requestedPeak, allowPad, readNodes, prepared_.get(),
                           twin);
        return false;
    }
    if (sameSnapshot && prepared_->bipolarPreview_) {
        peer.prepared_->reset();
        peer.prepared_->copyBipolarPreviewFrom(*prepared_);
        peer.prepared_->loadedJunction_ = prepared_->loadedJunction_;
        peer.prepared_->railedJunctions_ = prepared_->railedJunctions_;
        peer.prepared_->railedAt_ = prepared_->railedAt_;
        if (routes & route::packed)
            peer.prepared_->preparePackedDrive();
        peer.routes_ = routes;
        return true;
    }
    peer.prepareRoutes(inputSource, outputNode, routes, allowOutputOnly, requestedPeak, allowPad, readNodes, nullptr, twin);
    return false;
}

unsigned route::forMode(Mode mode) {
    static const unsigned kept = [] { const char* r = std::getenv("LIVEWDF_ROUTES"); return r ? unsigned(std::strtoul(r, nullptr, 0)) : ~0u; }();
    constexpr unsigned every = closed | packed | optical | plan;
    constexpr unsigned preview = every | mixed | lag | affine | motion | junction | lamp | bipolar | states;
    constexpr unsigned table[] = {every | affine | motion | zerorows, every | mixed | lag, preview,
                                  preview | triode | zerorows};
    return table[static_cast<int>(mode)] & kept;
}

const SolvePolicy& route::policy(Mode mode) {
    static constexpr SolvePolicy table[] = {
        {},  // accurate
        {.plainBjts = true},  // fast
        {.blockNearMiss = 1e-4, .blockLanding = 1e-5, .rootNearMiss = 3e-5, .railBacktracks = 10, .firstStep = true,
         .skipIdenticalRetry = true, .mixedEveryBlock = true, .plainBjts = true, .storedRecovery = true},  // preview
        {.powerTubeStop = 3e-3, .blockNearMiss = 1e-4, .blockLanding = 1e-5, .rootNearMiss = 3e-5,
         .repairedNearMiss = 3e-2, .repairSweeps = 2, .pushPullSteps = 48, .pushPullStall = 40, .railBacktracks = 10,
         .firstStep = true, .skipIdenticalRetry = true, .mixedEveryBlock = true, .plainBjts = true,
         .storedRecovery = true, .retryClosedTriodes = true, .linearisedStart = true}};  // previewLive
    return table[static_cast<int>(mode)];
}

bool Engine::LiveTransferSetup::needsLampRefinement() const noexcept {
    return prepared_ && prepared_->lamp_.period && prepared_->lamp_.quick;
}

// `reason` by reference: the call that declines sets it while the arguments are evaluated.
static bool why(const char* route, bool taken, const char* const& reason) {
    if (std::getenv("LIVEWDF_ROUTE_WHY")) std::fprintf(stderr, "%s: %s%s\n", route, taken ? "taken" : "declined: ", taken ? "" : reason);
    return taken;
}

bool Engine::prepareNoteRoutes(std::span<const double> note, int outputNode) {
    // A switching op-amp's sub-steps and the exact section solve their own samples.
    if (!latches_.empty())
        return why("note junction", false, "a switching op-amp");
    reset();
    preparePlainBjts();
    note_ = note;
    const bool taken = why("note junction", prepareLoadedJunctionPreview(), declineReason_);
    note_ = {};
    if (taken && why("note junction states", foldJunctionStates(loadedJunction_, outputNode), declineReason_))
        for (auto& plan : railedJunctions_) foldJunctionStates(plan, outputNode);
    return taken;
}

void Engine::prepareRoutes(size_t inputSource, int outputNode, unsigned routes, bool allowOutputOnly,
                           double requestedPeak, bool allowPad, std::span<const int> readNodes, bool quickLamp,
                           const Engine* lampSource, const Engine* twin) {
    if (routes & route::packed)
        preparePackedDrive();
    preparePlainBjts();
    const auto why = [&](const char* route, bool taken) { return wdf::why(route, taken, declineReason_); };
    const bool states = allowOutputOnly && routes & route::states;
    bool bipolar;
    if (twin) {
        affineNodes_ = twin->affineNodes_;
        if (affineNodes_.revision >= 0)
            return;
        loadedJunction_ = twin->loadedJunction_;
        railedJunctions_ = twin->railedJunctions_;
        railedAt_ = twin->railedAt_;
        if ((bipolar = loadedJunction_.behind))
            copyBipolarPreviewFrom(*twin);
        if (twin->lagRevision_ == twin->linearRebuilds())
            copySlowLagFrom(*twin);
    } else {
        if (routes & (route::affine | route::motion) &&
            why(states ? "state step" : "affine nodes", prepareAffineNodePreview(inputSource, outputNode, states))) {
            if (states) why("modes", affineNodes_.modes.built() || decline("no cheaper, or too close to parallel"));
            return;
        }
        bipolar = routes & route::bipolar && allowOutputOnly && prepareBipolarPreview(inputSource, outputNode, requestedPeak, allowPad);
        if (routes & route::junction) {
            junctionReads_.assign(readNodes.begin(), readNodes.end());
            junctionReads_.push_back(outputNode);
            if (!allowOutputOnly && readNodes.empty()) {  // the caller does not say what else it reads
                junctionReads_.resize(N_);
                std::iota(junctionReads_.begin(), junctionReads_.end(), 0);
            }
            if (why("junction", prepareRatedJunctions(inputSource, requestedPeak)) && routes & route::states && (allowOutputOnly || !readNodes.empty())) {
                why("junction states", foldJunctionStates(loadedJunction_, outputNode, readNodes));
                for (auto& plan : railedJunctions_) foldJunctionStates(plan, outputNode, readNodes);
            }
        }
        loadedJunction_.behind = bipolar;
    }
    if (bipolar)
        return;
    if (routes & route::lag && lagRevision_ != linearRebuilds())
        prepareSlowLag();
    if (routes & route::lamp && lampSource && lampSource->lamp_.period)
        lamp_ = lampSource->lamp_;
    else if (routes & route::lamp)
        prepareLampReplay(quickLamp);
}

void EngineStep::prepareLampReplay(bool quick) {
    lamp_ = {};
    lamp_.quick = quick;
    std::vector<int> side(static_cast<size_t>(K_));
    std::iota(side.begin(), side.end(), 0);
    const auto find = [&](int p) { while (side[p] != p) p = side[p] = side[side[p]]; return p; };
    for (int r = 0; r < K_; ++r)
        for (int c = 0; c < K_; ++c)
            if (Z_[size_t(r) * K_ + c] != 0.0) side[find(r)] = find(c);
    // A photoresistor whose light comes only from ports with no coupling to its own side watches a lamp.
    for (const auto& photo : photoresistors_) {
        const auto own = std::ranges::find_if(rootDevices_, [&](const RootDevice& d) {
            return d.kind == DeviceKind::ControlledRes && d.compIndex == photo.index; });
        const auto& light = plays(route::optical) && sharedLamps_ ? photoresistors_[photo.lamp] : photo;
        int lamp = -1;
        bool alone = own != rootDevices_.end();
        for (const int node : {light.sensePos, light.senseNeg})
            for (int p = 0; node >= 0 && p < K_ && alone; ++p)
                if (Xr_[size_t(node) * K_ + p] != 0.0) {
                    alone = find(p) != find(own->portBase) && (lamp < 0 || find(p) == lamp);
                    lamp = find(p);
                }
        if (!alone || lamp < 0)
            continue;
        for (int p = 0; p < K_; ++p)
            if (find(p) == lamp) lamp_.ports.push_back(p);
        lamp_.frozen.assign(size_t(K_), 0);
        for (const int p : lamp_.ports) lamp_.frozen[size_t(p)] = 1;
        lamp_.watch = int(photo.index);
        lamp_.port = own->portBase;
        lamp_.length = int(fs_);
        lamp_.ring.assign(size_t(lamp_.length) * (lamp_.ports.size() + 1), 0.0);
        lamp_.zLamp.assign(lamp_.ports.size() * lamp_.ports.size(), 0.0);
        lamp_.order.reserve(rootDevices_.size());

        // Fold only a cell from a node to ground whose other neighbours are tube ports; others record while playing.
        const int r = lamp_.port;
        bool fits = rootPortInfo_[size_t(r)].a == N_ || rootPortInfo_[size_t(r)].b == N_;
        for (const auto& d : rootDevices_)
            for (int p = d.portBase; p < d.portBase + d.numPorts && fits; ++p)
                fits = p == r || lamp_.frozen[size_t(p)] || Z_[size_t(r) * K_ + p] == 0.0 ||
                       d.kind == DeviceKind::Triode || d.kind == DeviceKind::Pentode;
        if (!fits)
            return;

        // Record one period with the lamp side solved alone from the DC point. Preview so loses the few
        // percent the rate drifts while playing, which the supply carries back to the oscillator.
        lamp_.alone.assign(size_t(K_), 1);
        for (const int p : lamp_.ports) lamp_.alone[size_t(p)] = 0;
        std::vector<double> sources;
        for (const auto& s : circuit_.src) sources.push_back(s.dc);
        for (const auto& s : circuit_.isrc) sources.push_back(s.dc);
        for (int n = 0; n < 30 * lamp_.length && !lamp_.period; ++n) {
            leaveStoppedBuild();
            step(sources);
        }
        lamp_.alone.clear();
        if (!lamp_.period) {
            lamp_.held = 0.0;
            return;
        }
        lamp_.frozen[size_t(r)] = 1;
        lamp_.devices = rootDevices_;
        for (auto& d : lamp_.devices) {
            if (lamp_.frozen[size_t(d.portBase)]) {
                d.numActiveRows = 0;
                continue;
            }
            for (int q = 0; q < d.numActiveRows; ++q)
                lamp_.redCol.push_back(redCol_[size_t(d.activeRowBase + q)]);
            d.activeRowBase = lamp_.nRed;
            lamp_.nRed += d.numActiveRows;
        }
        lamp_.Z.resize(Z_.size());
        lamp_.Zred.resize(size_t(K_) * size_t(lamp_.nRed));
        foldLamp();
        return;
    }
}

void EngineStep::foldLamp() {
    auto& L = lamp_;
    const size_t r = size_t(L.port), K = size_t(K_);
    const double k = 1.0 / (Z_[r * K + r] + L.held);
    for (size_t p = 0; p < K; ++p)
        for (size_t q = 0; q < K; ++q)
            L.Z[p * K + q] = p == r || q == r ? 0.0 : Z_[p * K + q] - Z_[p * K + r] * Z_[r * K + q] * k;
    for (size_t p = 0; p < K; ++p)
        for (int j = 0; j < L.nRed; ++j)
            L.Zred[p * size_t(L.nRed) + j] = L.Z[p * K + size_t(L.redCol[size_t(j)])];
    L.foldedControls = liveControlRevision();
}

void EngineStep::stepLampReplay() {
    auto& L = lamp_;
    const bool folded = !L.Z.empty();
    if (folded && !plays(route::lamp))
        return;
    const size_t nS = L.ports.size(), w = nS + 1;
    bool moved = L.rebuilds != linearRebuilds() || (!plays(route::lamp) && L.alone.empty());
    for (size_t i = 0; i < nS * nS && !moved && L.controls != liveControlRevision(); ++i)
        moved = L.zLamp[i] != Z_[size_t(L.ports[i / nS]) * K_ + L.ports[i % nS]];
    L.controls = liveControlRevision();
    // A folded curve keeps playing after a control move until the curve recorded for the new setting is installed.
    if (moved && L.period && folded) {
        L.rebuilds = linearRebuilds();
    } else if (moved) {
        L.n = L.period = L.previous = 0;
        L.crossing = -1;
        L.mid = NAN;
        L.span = 0.0;
        L.lengths.clear();
        L.spans.clear();
        L.lo = HUGE_VAL;
        L.hi = -HUGE_VAL;
        L.rebuilds = linearRebuilds();
        for (size_t i = 0; i < nS * nS; ++i) L.zLamp[i] = Z_[size_t(L.ports[i / nS]) * K_ + L.ports[i % nS]];
    }
    if (!plays(route::lamp) && L.alone.empty())
        return;
    if (L.period) {
        const double* rec = &L.ring[size_t((L.base + L.phase) % L.length) * w];
        for (size_t i = 0; i < nS; ++i) ii_[size_t(L.ports[i])] = rec[i];
        for (const int r : L.ports) {
            double v = vOc_[size_t(r)];
            for (const int c : L.ports) v -= Z_[size_t(r) * K_ + c] * ii_[size_t(c)];
            vv_[size_t(r)] = v;
        }
        L.phase = (L.phase + 1) % L.period;
        return;
    }
    // Record until two successive periods of the watched resistance agree, then loop the last one. Alone the neon
    // relaxation never repeats exactly, so after settling it loops the first cycle of median length and swing.
    double* rec = &L.ring[size_t(L.n % L.length) * w];
    for (size_t i = 0; i < nS; ++i) rec[i] = ii_[size_t(L.ports[i])];
    const double x = rec[nS] = std::log(ctrlResValues_[size_t(L.watch)]);
    if (L.previous && L.n >= L.previous)
        L.deviation = std::max(L.deviation, std::abs(x - L.ring[size_t((L.n - L.previous) % L.length) * w + nS]));
    // A level not crossed for a second was set by the start transient: look for it again.
    if (L.n - L.crossing > L.length) {
        L.crossing = L.n;
        L.mid = NAN;
        L.span = 0.0;
        L.lo = HUGE_VAL;
        L.hi = -HUGE_VAL;
    }
    const double mid = std::isnan(L.mid) ? 0.5 * (L.lo + L.hi) : L.mid;
    if (L.n > 0 && L.last < mid && x >= mid && (L.alone.empty() || L.lo < mid - std::max(0.05, 0.25 * L.span))) {
        const long long p = L.n - L.crossing;
        const auto median = [](std::vector<double> v) {
            std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
            return v[v.size() / 2];
        };
        bool clean = L.alone.empty() && L.previous && std::abs(p - L.previous) <= 1 && L.deviation <= 0.02;
        if (!L.alone.empty() && (L.quick ? L.crossing >= 0 : L.crossing >= 2 * L.length)) {
            clean = L.quick ? !L.lengths.empty() && std::abs(p - L.lengths.back()) <= 0.05 * p
                            : L.lengths.size() >= 16 && std::abs(p - median(L.lengths)) <= 0.01 * median(L.lengths) &&
                              std::abs(L.hi - L.lo - median(L.spans)) <= 0.05 * median(L.spans);
            L.lengths.push_back(double(p));
            L.spans.push_back(L.hi - L.lo);
        }
        if (L.crossing >= 0 && clean && p < L.length && L.hi - L.lo > 0.1) {
            L.period = int(p);
            L.base = int((L.n + 1 - p) % L.length);
            L.phase = 0;
            // The held value keeps the mean current the cell draws from its own open-circuit voltage.
            const double z = Z_[size_t(L.port) * K_ + L.port];
            double k = 0.0;
            for (int s = 0; s < L.period; ++s)
                k += 1.0 / (z + std::exp(L.ring[size_t((L.base + s) % L.length) * w + nS]));
            L.held = L.period / k - z;
            L.foldedControls = -1;
        }
        L.previous = L.crossing >= 0 && p < L.length ? int(p) : 0;
        L.mid = 0.5 * (L.lo + L.hi);
        L.span = L.hi - L.lo;
        L.lo = HUGE_VAL;
        L.hi = -HUGE_VAL;
        L.deviation = 0.0;
        L.crossing = L.n;
    }
    L.lo = std::min(L.lo, x);
    L.hi = std::max(L.hi, x);
    L.last = x;
    ++L.n;
}

void EngineStep::copySlowLagFrom(const EngineStep& twin) {
    std::tie(lagBlocks_, lagOrder_, lagCount_, partBlocks_, partOrder_, partCount_, lagHeld_, lagAcrossThrows_, feedback_) =
        std::tie(twin.lagBlocks_, twin.lagOrder_, twin.lagCount_, twin.partBlocks_, twin.partOrder_, twin.partCount_, twin.lagHeld_, twin.lagAcrossThrows_, twin.feedback_);
    lagRevision_ = linearRebuilds();
}

void EngineStep::prepareSlowLag() {
    // Steepest loaded slope |(I + J Zdd)^-1 J| of each device over a sweep of its port voltages.
    std::vector<double> slope(size_t(K_) * K_, 0.0), v, i(K_), a, x(K_);
    std::vector<int> pivots(K_);
    auto newton = makeNewtonContext();
    constexpr double sweep[] = {-50, -20, -5, -2, -1, -0.5, 0, 0.5, 1, 2, 5, 10, 20, 50, 200, 400};
    // An amp's inputs act only between its slew and rail clamps, a window the offsets miss once
    // it rests on a rail: sweep every amp from mid-rail with its inputs balanced there.
    const std::vector<double> rest = opAmpVp_;
    for (const auto& d : rootDevices_)
        if (d.kind == DeviceKind::OpAmp)
            opAmpVp_[d.compIndex] = 0.5 * (opAmps_[d.compIndex].railHigh() + opAmps_[d.compIndex].railLow());
    const auto at = [&](int point) {
        v = vv_;
        for (const auto& d : rootDevices_) {
            for (int q = 0; q < std::min(d.numPorts, 3); ++q)
                v[d.portBase + q] += sweep[(point >> (4 * q)) & 15];
            if (d.kind == DeviceKind::OpAmp)
                v[d.portBase + 1] = v[d.portBase + 2] + opAmpVp_[d.compIndex] / opAmps_[d.compIndex].openLoopGain;
        }
        solver::RootNewton::currentsInto(newton, v, i, J_);
    };
    for (int point = 0; point < 4096; ++point) {
        at(point);
        for (const auto& d : rootDevices_) {
            const int m = d.numPorts, b = d.portBase;
            a.assign(size_t(m) * m, 0.0);
            for (int r = 0; r < m; ++r)
                for (int c = 0; c < m; ++c) {
                    a[r * m + c] = r == c;
                    for (int k = 0; k < m; ++k)
                        a[r * m + c] += J_[size_t(b + r) * K_ + b + k] * Z_[size_t(b + k) * K_ + b + c];
                }
            const bool factored = detail::factorLUData(a.data(), pivots.data(), m);
            for (int c = 0; c < m; ++c) {
                for (int r = 0; r < m; ++r)
                    x[r] = J_[size_t(b + r) * K_ + b + c];
                if (factored)
                    detail::solveLUData(a.data(), pivots.data(), x.data(), m);
                for (int r = 0; r < m; ++r) {
                    double& s = slope[size_t(b + r) * K_ + b + c];
                    s = factored && std::isfinite(x[r]) ? std::max(s, std::abs(x[r])) : HUGE_VAL;
                }
            }
        }
    }
    feedback_.clear();
    if (const char* groups = std::getenv("LIVEWDF_TUBE_GROUPS"); nTri_ + nPent_ > 0 && nBjt_ == 0 && (!groups || *groups != '0')) {
        auto played = slope;
        for (const auto& d : rootDevices_)
            if (d.kind == DeviceKind::ControlledRes)
                played[size_t(d.portBase) * (K_ + 1)] = 1.0 / Z_[size_t(d.portBase) * (K_ + 1)];  // down to a short
        for (const auto& members : solver::FeedbackGroup::find(rootDevices_, Z_, K_, played))
            feedback_.emplace_back(members, rootDevices_, Z_, K_);
    }
    std::vector<uint8_t> lag;
    std::vector<int> owner;
    bool closed = false, antiParallel = false;
    int scalars = 0;
    auto part = partsBehindOpenThrows(circuit_);
    const auto steepest = slope;
    std::vector<int> partOf(K_);
    for (size_t g = 0; g < rootDevices_.size(); ++g)
        std::fill_n(partOf.begin() + rootDevices_[g].portBase, rootDevices_[g].numPorts, part[g]);
    // Reordered around the reads across a throw, a partition can join blocks that solve apart without them: then keep
    // the throws joined.
    const auto work = [](const std::vector<NewtonBlock>& blocks, int count) {
        return std::transform_reduce(blocks.begin(), blocks.begin() + count, 0.0, std::plus{},
                                     [](const auto& b) { return std::pow(b.ports.size(), 3); });
    };
    std::vector<uint8_t> readLate(K_);
    std::vector<double> late(size_t(K_) * K_), m(size_t(K_) * K_), t(K_);
    for (bool retry = true; retry;) {
        retry = false;
        lagOrder_.resize(rootDevices_.size());
        auto ctx = makeRootGroupsContext(lagBlocks_, lagOrder_, owner, closed, antiParallel, lagCount_, scalars);
        if (!solver::RootGroups::buildRootOrder(ctx, true, &slope, &lag, part) ||
            (lagCount_ == blockCount_ && std::all_of(lagBlocks_.begin(), lagBlocks_.begin() + lagCount_, [](const auto& b) { return b.lagged.empty(); })))
            lagCount_ = 0;
        for (int b = 0; b < lagCount_; ++b)
            solver::RootLinearPlan::build(lagBlocks_[size_t(b)], rootDevices_.data(), Z_.data(), K_, comp_, opAmps_,
                                          ctrlResValues_, fs_);
        // The pairwise rule misses a long loop: a late column closing around the solved
        // forward path. Refuse unless |J (I + Zs J)^-1 Zl| stays below 1/4 over the sweep.
        std::fill(late.begin(), late.end(), 0.0);
        std::fill(readLate.begin(), readLate.end(), uint8_t{0});
        lagAcrossThrows_ = false;
        for (int b = 0; b < lagCount_; ++b)
            for (const auto& [r, d] : lagBlocks_[size_t(b)].lagged) {
                late[size_t(r) * K_ + d.col] = d.z, readLate[size_t(d.col)] = 1;
                lagAcrossThrows_ |= partOf[r] != partOf[d.col];
            }
        if (lagAcrossThrows_ && work(lagBlocks_, lagCount_) > work(newtonBlocks_, blockCount_)) {
            std::ranges::fill(part, 0);
            std::ranges::fill(partOf, 0);
            slope = steepest;
            retry = true;
            continue;
        }
        for (int point = 0; point < 4096 && lagCount_ > 1; point += 29) {
            at(point);
            std::fill(m.begin(), m.end(), 0.0);
            for (int r = 0; r < K_; ++r)
                m[size_t(r) * K_ + r] = 1.0;
            for (const auto& d : rootDevices_)
                for (int r = 0; r < K_; ++r)
                    for (int c = d.portBase; c < d.portBase + d.numPorts; ++c)
                        for (int k = d.portBase; k < d.portBase + d.numPorts; ++k)
                            m[size_t(r) * K_ + c] += (Z_[size_t(r) * K_ + k] - late[size_t(r) * K_ + k]) * J_[size_t(k) * K_ + c];
            bool ok = detail::factorLUData(m.data(), pivots.data(), K_);
            std::fill(t.begin(), t.end(), 0.0);
            int worst = -1;
            double worstGain = 0.0;
            for (int c = 0; c < K_ && ok; ++c) {
                for (int r = 0; r < K_; ++r)
                    x[r] = late[size_t(r) * K_ + c];
                if (std::none_of(x.begin(), x.end(), [](double z) { return z != 0.0; }))
                    continue;
                detail::solveLUData(m.data(), pivots.data(), x.data(), K_);
                for (const auto& d : rootDevices_)
                    for (int r = d.portBase; r < d.portBase + d.numPorts; ++r) {
                        // Across an open throw a unit current is far past any the part can draw: count only what loops.
                        if (partOf[r] != partOf[c] && !readLate[r])
                            continue;
                        double di = 0.0;
                        for (int k = d.portBase; k < d.portBase + d.numPorts; ++k)
                            di += J_[size_t(r) * K_ + k] * x[k];
                        t[r] += std::abs(di);
                        if (std::abs(di) > worstGain) {
                            worstGain = std::abs(di);
                            worst = c;
                        }
                    }
            }
            if (ok && *std::max_element(t.begin(), t.end()) < 0.25)
                continue;
            lagCount_ = 0;
            // Read the worst late device on time and keep the other cuts: a finite
            // maximum slope keeps it out of every lag, where infinity times a zero Z is NaN.
            for (const auto& d : rootDevices_)
                if (worst >= d.portBase && worst < d.portBase + d.numPorts)
                    for (int r = 0; r < d.numPorts; ++r)
                        for (int c = 0; c < d.numPorts; ++c)
                            slope[size_t(d.portBase + r) * K_ + d.portBase + c] = std::numeric_limits<double>::max();
            retry = worst >= 0;
        }
    }
    // The parts keep a subset of the late reads accepted above.
    partOrder_.resize(rootDevices_.size());
    auto parts = makeRootGroupsContext(partBlocks_, partOrder_, owner, closed, antiParallel, partCount_, scalars);
    if (lagCount_ == 0 || !solver::RootGroups::buildRootOrder(parts, true, &slope, &lag, part, true) ||
        std::all_of(partBlocks_.begin(), partBlocks_.begin() + partCount_, [](const auto& b) { return b.lagged.empty(); }))
        partCount_ = 0;
    opAmpVp_ = rest;
    lagHeld_.assign(K_, 0.0);
    lagRevision_ = linearRebuilds();
}

bool Engine::canInstallLiveTransferSetup(const LiveTransferSetup& setup) const noexcept {
    const auto& prepared = setup.prepared_;
    return setup.owner_ == this && prepared && (hasAdjustedLiveTransfer() != setup.planOnly_) &&
           (!setup.planOnly_ || setup.affineRevision_ == mixedAffineRevision()) &&
           setup.linearRevision_ == linearRebuilds() &&
           setup.controlRevision_ == liveControlRevision() &&
           plays(route::closed) &&
           !powerSagEnabled_ &&
           std::equal(opAmps_.begin(), opAmps_.end(), prepared->opAmps_.begin(),
                      prepared->opAmps_.end(), [](const auto& a, const auto& b) {
                          return a.softRails == b.softRails &&
                                 a.outputResistanceEmbedded == b.outputResistanceEmbedded;
                      }) &&
           prepared->net_.epA == net_.epA &&
           prepared->net_.epB == net_.epB && prepared->net_.rp == net_.rp &&
           prepared->net_.eG == net_.eG && prepared->net_.liveCols == net_.liveCols;
}

bool Engine::installLiveTransferSetup(LiveTransferSetup& setup) noexcept {
    if (!canInstallLiveTransferSetup(setup))
        return false;

    releaseBipolarPreview();
    settleNodes();
    setup.owner_ = nullptr;
    auto& preparedEngine = *setup.prepared_;
    if (preparedEngine.hasRecoveryState())
        std::swap(recovery_, preparedEngine.recovery_);
    std::swap(affineRoot_, preparedEngine.affineRoot_);
    certifiedResistance_.swap(preparedEngine.certifiedResistance_);
    affineRootCooldown_ = 0;
    affineRootRetry_ = 8;
    rootFactors_.swap(preparedEngine.rootFactors_);
    circuitResidualColumns_.swap(preparedEngine.circuitResidualColumns_);
    rootPivots_.swap(preparedEngine.rootPivots_);
    circuitPlanCooldown_ = 0;
    circuitPlanRetry_ = preparedEngine.circuitPlanRetry_;
    const auto installPreview = [&] {
        std::swap(plainBjts_, preparedEngine.plainBjts_);
        plainBjtsRevision_ = plainBjts_.empty() ? -1 : linearRebuilds();
        const bool lagPrepared = preparedEngine.lagRevision_ == preparedEngine.linearRebuilds();
        if (setup.routes_ & route::lag || lagPrepared) {
            std::swap(lagBlocks_, preparedEngine.lagBlocks_);
            std::swap(feedback_, preparedEngine.feedback_);
            std::swap(lagOrder_, preparedEngine.lagOrder_);
            std::swap(partBlocks_, preparedEngine.partBlocks_);
            std::swap(partOrder_, preparedEngine.partOrder_);
            partCount_ = preparedEngine.partCount_;
            std::swap(lagHeld_, preparedEngine.lagHeld_);
            lagCount_ = preparedEngine.lagCount_;
            lagAcrossThrows_ = preparedEngine.lagAcrossThrows_;
            lagRevision_ = lagPrepared ? linearRebuilds() : -1;
        }
        if (setup.routes_) {
            std::swap(packedDrive_, preparedEngine.packedDrive_);
            if (!packedDrive_.panels.empty())
                packedDrive_.revision = linearRebuilds();
            std::swap(lamp_, preparedEngine.lamp_);
            swapAffineNodePreview(preparedEngine);
            adoptBipolarPreview(preparedEngine);
        }
        if (setup.routes_ & route::junction)
            swapLoadedJunctionPreview(preparedEngine);
    };
    if (setup.planOnly_) {
        circuitPlanRevision_ = linearRebuilds();
        installPreview();
        return true;
    }

    // The old transfer goes back to the control side through setup. Live
    // capacitor/inductor waves, device histories and sample scratch stay put.
    const auto transfer = [](Engine& e) {
        return std::tie(
            e.net_.elems, e.Xe_, e.Xr_, e.Z_, e.Xis_,
            e.linY_, e.linRhs_, e.linXe_, e.linXr_, e.networkFactors_,
            e.xeRowOffsets_, e.xeCols_, e.xeVals_, e.xeRows1_, e.xeRows2_, e.xeRowsN_,
            e.xrRowOffsets_, e.xrCols_, e.xrVals_, e.xrRows1_, e.xrRows2_, e.xrRowsN_,
            e.isrcRows_, e.rootPanels_, e.rootPanelValues_, e.adjustableTransfer_,
            e.Zred_, e.Zpanels_, e.newtonBlocks_, e.groupOrder_, e.grpDiode_, e.blockOf_,
            e.blockCount_, e.groupCount_, e.explicitRootsActive_,
            e.allClosedFormBlocks_, e.scalarBlockCount_, e.hasAntiParallelBlock_,
            e.hasLinearReduction_);
    };
    auto live = transfer(*this);
    auto prepared = transfer(*setup.prepared_);
    live.swap(prepared);
    ++linearRebuilds_;
    circuitPlanRevision_ = preparedEngine.circuitPlanPrepared() ? linearRebuilds() : -1;
    installPreview();
    return true;
}

}  // namespace wdf
