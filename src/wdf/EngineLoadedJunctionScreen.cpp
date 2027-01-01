#include "wdf/Engine.h"

#include <optional>

namespace wdf {

/// A linked stereo unit is one circuit with two inputs, and its right lane has to pass every screen as its left does.
void EngineStep::driveInputs(std::vector<double>& source, size_t input, double volts) const noexcept {
    source[input] = dcValues_[input] + volts;
    for (size_t i = 0; i < circuit_.src.size(); ++i)
        if (circuit_.src[i].name == circuit_.src[input].name + "_R") source[i] = dcValues_[i] + volts;
}

// This probe nominates op-amps on their linear branch and transistors whose
// base-emitter voltage barely moves. The same conditions are checked again
// on each actual sample, including signals absent from the probe.
void EngineStep::screenJunctionDevices(size_t inputSource, std::vector<bool>& linearAmps,
                                       std::vector<bool>& buffers) const {
    if (linearAmps.empty() && buffers.empty()) return;
    if (note_.empty() && inputSource >= dcValues_.size()) {
        const auto candidate = std::find(dcValues_.begin(), dcValues_.end(), 0.0);
        if (candidate == dcValues_.end()) return;
        inputSource = static_cast<size_t>(candidate - dcValues_.begin());
    }
    Engine probe(circuit_, fs_);
    if (probe.Z_ != Z_) return;
    std::fill(linearAmps.begin(), linearAmps.end(), true);
    std::fill(buffers.begin(), buffers.end(), true);
    auto source = dcValues_;
    // The second pass is hot enough to rail an op-amp that hard playing drives into its rails; one that rails keeps its clamped law.
    // It only demotes op-amps: a probe that fails to converge there ends the pass and keeps the plan the first pass chose.
    constexpr int quietSamples = 512, hotSamples = 512;
    constexpr double hotDrive = 4.0;
    for (int n = 0; n < quietSamples + hotSamples; ++n) {
        leaveStoppedBuild();
        const bool hot = note_.empty() && n >= quietSamples;
        const double t = (n % quietSamples)/fs_;
        const double pulse = n % quietSamples < 192 ? std::sin(t*1730.0) : .55*std::sin(t*4100.) + .45*std::sin(t*31700.);
        if (note_.empty()) driveInputs(source, inputSource, (hot ? hotDrive : 1.0)*screenLevel_*kScreenVolts*pulse);
        else loadNote(n, source);
        probe.step(source, 60, 1e-7);
        if (!probe.lastConverged() || probe.lastStateRejected()) {
            if (hot) return;
            std::fill(linearAmps.begin(), linearAmps.end(), false);
            std::fill(buffers.begin(), buffers.end(), false);
            return;
        }
        for (const auto& d : rootLayout_.devices) {
            const int r = d.portBase, ci = d.compIndex;
            if (d.kind == RootKind::OpAmp) {
                const auto& a = opAmps_[ci];
                const double v = probe.opAmpVp_[ci];
                if (v < a.railLow() + .05 || v > a.railHigh() - .05)
                    linearAmps[ci] = false;
            } else if (d.kind == RootKind::Bjt && !hot) {
                const double sign = bjts_[ci].pnp ? -1.0 : 1.0;
                const double vbe = sign * probe.vv_[r + 1];
                if (std::abs(vbe - sign * vv_[r + 1]) > bufferTravel_ || vbe - sign * probe.vv_[r] > .10)
                    buffers[ci] = false;
            }
        }
    }
}

/// The op-amps of `linear` that a tenth of a second of loud input leaves linear. The plans themselves play it, so a slow envelope gets there too.
std::vector<bool> EngineStep::screenClippingAmps(size_t inputSource, std::vector<bool> linear) const {
    Engine probe(circuit_, fs_);
    if (probe.Z_ != Z_ || inputSource >= dcValues_.size()) return linear;
    probe.prepareCircuitPlan();
    probe.loadedJunction_ = loadedJunction_;
    probe.railedJunctions_ = railedJunctions_;
    for (auto* plan : {&probe.loadedJunction_, &probe.railedJunctions_[0]})
        plan->revision = probe.linearRebuilds(), plan->controlRevision = probe.liveControlRevision();
    probe.useRoutes(route::Mode::preview);
    auto source = dcValues_, last = probe.opAmpVp_;
    for (int n = 0; n < .1 * fs_; ++n) {
        leaveStoppedBuild();
        driveInputs(source, inputSource, screenLevel_ * 4.8 * (.6 * std::sin(2300. * n / fs_) + .4 * std::sin(38700. * n / fs_)));
        probe.step(source, kDefaultMaxIterations, kFastLiveTolerance);
        for (int i = 0; i < nOpAmp_; ++i) {
            const double v = probe.opAmpVp_[i], slew = opAmpMaxDv_[i];
            if (v <= opAmps_[i].railLow() || v >= opAmps_[i].railHigh() || (slew > 0.0 && std::abs(v - last[i]) >= slew)) linear[i] = false;
        }
        last = probe.opAmpVp_;
    }
    return linear;
}

/// Whether solving the plan's stages one by one costs less than solving their blocks whole, counted at a guitar's level and pitch.
bool EngineStep::stagesSaveWork(size_t inputSource) const {
    const auto& plan = loadedJunction_;
    bool several = false;
    for (int from = 0; from < int(plan.laws.size()); from = plan.ends[from]) several |= plan.stageSizes[from] != plan.ends[from] - from;
    if (!several) return false;
    if (note_.empty() && inputSource >= dcValues_.size())
        inputSource = std::ranges::find(dcValues_, 0.0) - dcValues_.begin();
    if (note_.empty() && inputSource >= dcValues_.size()) return false;
    long long work[2]{};
    for (const bool staged : {false, true}) {
        Engine probe(circuit_, fs_);
        probe.prepareCircuitPlan();
        probe.loadedJunction_ = plan;
        probe.loadedJunction_.staged = staged;
        probe.loadedJunction_.revision = probe.linearRebuilds();
        probe.loadedJunction_.controlRevision = probe.liveControlRevision();
        probe.useRoutes(route::Mode::preview);
        probe.work_ = 0;
        auto source = dcValues_;
        for (int n = 0; n < 1024; ++n) {
            leaveStoppedBuild();
            if (note_.empty()) source[inputSource] = dcValues_[inputSource] + (n < 512 ? .1 : .5) * (.7 * std::sin(2100. * n / fs_) + .3 * std::sin(8300. * n / fs_));
            else loadNote(n, source);
            probe.step(source, kDefaultMaxIterations, kFastLiveTolerance);
        }
        work[staged] = probe.work_;
    }
    return work[1] < .95 * work[0];
}

bool EngineStep::screenJunctionBenefit(size_t inputSource, std::span<std::uint8_t> crossedCutoffs, LoadedJunctionPlan* unfolded) {
    if (note_.empty() && inputSource >= dcValues_.size()) {
        const auto candidate = std::find(dcValues_.begin(), dcValues_.end(), 0.0);
        if (candidate == dcValues_.end()) return decline("no probe source");
        inputSource = static_cast<size_t>(candidate - dcValues_.begin());
    }
    // The route's work is counted against the generic Preview solve and checked against Fast: the generic Preview
    // solve alone sits near −87 dB of Fast on the MT-2.
    // a fixed screen compares no work, so the generic solve only plays for the cutoff guards
    std::optional<Engine> reference;
    if (!fixedPlanScreen || !crossedCutoffs.empty())
        reference.emplace(circuit_, fs_);
    Engine preview(circuit_, fs_), fast(circuit_, fs_);
    if ((reference && reference->Z_ != Z_) || preview.Z_ != Z_ || fast.Z_ != Z_) return decline("screen engines differ in network");
    if (reference) {
        reference->prepareCircuitPlan();
        reference->useRoutes(route::Mode::preview);
    }
    fast.prepareCircuitPlan();
    fast.useRoutes(route::Mode::fast);
    const auto load = [](Engine& engine, LoadedJunctionPlan& plan) {
        engine.prepareCircuitPlan();
        engine.loadedJunction_ = std::move(plan);
        engine.loadedJunction_.revision = engine.linearRebuilds();
        engine.loadedJunction_.controlRevision = engine.liveControlRevision();
        engine.useRoutes(route::Mode::preview);
    };
    load(preview, loadedJunction_);
    std::optional<Engine> drawn;
    if (unfolded) load(drawn.emplace(circuit_, fs_), *unfolded);

    static const int longer = [] { const char* v = std::getenv("LIVEWDF_SCREEN_LONG"); return v ? std::atoi(v) : 1; }();
    const int blocks = 24 * longer;
    constexpr int frames = 32;
    long long work[2]{};  // the generic solve's, the route's
    std::vector<double> signal(N_), difference(N_), genericDifference(N_), foldDifference(N_);
    const auto initial = reference ? reference->node_ : fast.node_;
    auto source = dcValues_;
    bool valid = true;
    std::array<std::vector<double>, 4> samples;
    auto travelled = preview.loadedJunction_.buffers;
    for (auto& buffer : travelled) buffer.vbeReach = buffer.vceReach = kPreviewTolerance;
    for (auto& s : samples) s.resize(size_t(N_)*frames);
    for (int b = 0; b < blocks; ++b) {
        leaveStoppedBuild();
        std::array<double, frames> input{};
        const auto drive = [&](int i) {
            if (note_.empty()) driveInputs(source, inputSource, input[i]);
            else loadNote(b*frames + i, source);
        };
        for (int i = 0; i < frames; ++i) {
            const double t = (b*frames+i)/fs_;
            const double a = screenLevel_ * (b < 5 * longer ? .008 : kScreenVolts);
            input[i] = b >= 19 * longer ? 0.0 : a*(.6*std::sin(2300.*t) + .4*std::sin(38700.*t));
        }
        for (int mode = 0; mode < 2; ++mode) {
            if (!mode && !reference)
                continue;
            Engine& engine = mode ? preview : *reference;
            const auto start = engine.work_;
            for (int i = 0; i < frames; ++i) {
                drive(i);
                const auto& nodes = engine.step(source, kDefaultMaxIterations, kFastLiveTolerance);
                valid &= !engine.lastStateRejected();
                if (mode)
                    for (auto& buffer : travelled) {
                        const double sign = bjts_[buffer.device].pnp ? -1.0 : 1.0;
                        buffer.vbeReach = std::max(buffer.vbeReach, std::abs(sign * engine.vv_[buffer.port + 1] - buffer.vbe));
                        buffer.vceReach = std::max(buffer.vceReach, std::abs(engine.vv_[buffer.port] - buffer.vce));
                    }
                std::copy_n(nodes.begin(), N_, samples[mode].data()+size_t(i)*N_);
            }
            work[mode] += engine.work_ - start;
        }
        for (int i = 0; i < frames; ++i) {
            drive(i);
            std::copy_n(fast.step(source, kDefaultMaxIterations, kFastLiveTolerance).begin(), N_, samples[2].data()+size_t(i)*N_);
        }
        for (int i = 0; drawn && i < frames; ++i) {
            drive(i);
            std::copy_n(drawn->step(source, kDefaultMaxIterations, kFastLiveTolerance).begin(), N_, samples[3].data()+size_t(i)*N_);
            valid &= !drawn->lastStateRejected();
        }
        if (!crossedCutoffs.empty()) {
            // Reconstruct the reference terminals outside both counted regions.
            const auto voltage = [&](int port, int frame) {
                const auto& term = rootPortInfo_[port];
                const auto node = [&](int n) { return n == N_ ? 0.0 : samples[0][size_t(frame)*N_ + n]; };
                return node(term.a) - node(term.b) + net_.roffAff[port].eval(source);
            };
            for (int i = 0; i < frames; ++i) {
                drive(i);
                for (const auto& guard : preview.loadedJunction_.reverseCutoffs) {
                    const double vbc = voltage(guard.port + 1, i) - voltage(guard.port, i);
                    if ((bjts_[guard.device].pnp ? -vbc : vbc) > guard.maxVbc)
                        crossedCutoffs[guard.device] = 1;
                }
            }
        }
        for (int j = 0; j < N_; ++j)
            for (int i = 0; i < frames; ++i) {
                const size_t k = size_t(i)*N_+j;
                const double err = samples[drawn ? 3 : 1][k] - samples[2][k];
                const double ac = samples[2][k] - initial[j];
                signal[j] += ac*ac;
                difference[j] += err*err;
                if (drawn) {
                    const double foldErr = samples[1][k] - samples[3][k];
                    foldDifference[j] += foldErr*foldErr;
                }
                if (reference) {
                    const double genericErr = samples[0][k] - samples[2][k];
                    genericDifference[j] += genericErr*genericErr;
                }
            }
    }
    // A node nobody reads may be off: what it does to the circuit shows at a law, a state or a node somebody reads.
    std::vector<bool> judged(N_, junctionReads_.empty() || std::getenv("LIVEWDF_SCREEN_ALL_NODES"));  // the caller does not say what it reads
    const auto judge = [&](int node) { if (node >= 0 && node < N_) judged[node] = true; };
    std::ranges::for_each(heldReads(), judge);
    const auto judgeEnds = [&](const auto& part) { judge(nodeIndex(part.a)), judge(nodeIndex(part.b)); };
    std::ranges::for_each(circuit_.cap, judgeEnds);
    std::ranges::for_each(circuit_.ind, judgeEnds);
    const auto judgePort = [&](int port) { if (port >= 0) judge(rootPortInfo_[port].a), judge(rootPortInfo_[port].b); };
    for (const auto& law : preview.loadedJunction_.laws) judgePort(law.sense.port), judgePort(law.sense.negativePort);
    for (const auto& fet : preview.loadedJunction_.fets) judgePort(fet.port + 1);
    // Every judged node within −90 dB of Fast, or within the Preview stop when it barely moves.
    // The route replaces the generic solve, so a node where that solve is further from Fast is no loss.
    // Leaving a pair's leak out moves the NS-2's clipper by up to −82.4 dB, so the fold may take −80; its midpoint is read by nobody.
    const auto& pairs = preview.loadedJunction_.pairs;
    for (int j = 0; j < N_; ++j) {
        const double floor = kPreviewTolerance*kPreviewTolerance*blocks*frames;
        if (std::getenv("LIVEWDF_ROUTE_WHY") && !(difference[j] <= std::max({floor, 1e-9*signal[j], genericDifference[j]}))) {
            std::string name;
            for (const auto& [n, i] : comp_.index) if (i == j) name = n;
            std::fprintf(stderr, "screen miss: level %.3f laws %zu buffers %zu node %s %s off %.3g uV of %.3g V, generic %.3g uV\n", screenLevel_, preview.loadedJunction_.laws.size(),
                         travelled.size(), name.c_str(), judged[j] ? "read" : "unread", 1e6*std::sqrt(difference[j]/(blocks*frames)), std::sqrt(signal[j]/(blocks*frames)), 1e6*std::sqrt(genericDifference[j]/(blocks*frames)));
        }
        if (!judged[j]) continue;
        if (!(difference[j] <= std::max({floor, 1e-9*signal[j], genericDifference[j]})) ||
            (!(foldDifference[j] <= std::max(floor, 1e-8*signal[j])) &&
             std::ranges::find(pairs, j, &LoadedJunctionPlan::OpposedPair::middle) == pairs.end()))
            valid = false;
    }
    loadedJunction_ = std::move(preview.loadedJunction_);
    if (screenLevel_ < 1.0) loadedJunction_.buffers = std::move(travelled);
    loadedJunction_.seed = true;
    loadedJunction_.cooldown = loadedJunction_.misses = 0;
    loadedJunction_.revision = linearRebuilds();
    loadedJunction_.controlRevision = liveControlRevision();
    if (std::getenv("LIVEWDF_ROUTE_WHY"))
        std::fprintf(stderr, "screened: level %.3f laws %zu buffers %zu valid %d hits %lld of %d\n", screenLevel_, loadedJunction_.laws.size(), loadedJunction_.buffers.size(), int(valid), preview.loadedJunctionHits(), blocks*frames);
    if (!valid) return decline(kReplayDiffers);
    if (!(preview.loadedJunctionHits() > blocks*frames*3/5)) return decline("screen: route misses too often");
    if (fixedPlanScreen ? fixedPlanScreen != 1 : work[1] >= .92 * work[0]) return decline("screen: not less work");
    return true;
}

} // namespace wdf
