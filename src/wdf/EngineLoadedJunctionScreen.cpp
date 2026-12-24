#include "wdf/Engine.h"

#include <chrono>
#include <random>
#include <optional>

namespace wdf {

// This probe nominates op-amps on their linear branch and transistors whose
// base-emitter voltage barely moves. The same conditions are checked again
// on each actual sample, including signals absent from the probe.
void EngineStep::screenJunctionDevices(size_t inputSource, std::vector<bool>& linearAmps,
                                       std::vector<bool>& buffers) const {
    if (linearAmps.empty() && buffers.empty()) return;
    if (inputSource >= dcValues_.size()) {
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
        const bool hot = n >= quietSamples;
        const double t = (n % quietSamples)/fs_;
        const double pulse = n % quietSamples < 192 ? std::sin(t*1730.0) : .55*std::sin(t*4100.) + .45*std::sin(t*31700.);
        source[inputSource] = dcValues_[inputSource] + (hot ? hotDrive : 1.0)*1.2*pulse;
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
                if (std::abs(vbe - sign * vv_[r + 1]) > .010 || vbe - sign * probe.vv_[r] > .10)
                    buffers[ci] = false;
            }
        }
    }
}
/// Whether this circuit's junctions solve faster from a kept inverse than from a factorisation per step, on noise that
/// falls off like programme, about as loud as programme is in a circuit driven up to `peak` volts.
bool EngineStep::keptInversePays(size_t inputSource, double peak) {
    if (fixedPlanScreen) return fixedPlanScreen == 1;
    if (inputSource >= dcValues_.size()) return decline("no probe source");
    std::array<Engine, 2> engines{Engine(circuit_, fs_), Engine(circuit_, fs_)};
    for (const bool kept : {false, true}) {
        auto& engine = engines[kept];
        if (engine.Z_ != Z_) return decline("screen engines differ in network");
        engine.loadedJunction_ = loadedJunction_;
        engine.railedJunction_ = railedJunction_;
        for (auto* plan : {&engine.loadedJunction_, &engine.railedJunction_}) {
            plan->revision = engine.linearRebuilds();
            plan->controlRevision = engine.liveControlRevision();
            plan->kept.pays = kept;
        }
        engine.useRoutes(route::Mode::preview, route::forMode(route::Mode::preview) | route::kept);
    }
    constexpr int blocks = 64, frames = 32;
    std::array<std::array<double, blocks>, 2> times;
    std::array<double, frames> input;
    std::minstd_rand random(1);
    double slow = 0.0;
    auto source = dcValues_;
    for (int b = 0; b < blocks; ++b) {
        leaveStoppedBuild();
        for (double& x : input) {
            const double white = std::uniform_real_distribution<double>(-1.0, 1.0)(random);
            slow += .05 * (white - slow);
            x = dcValues_[inputSource] + peak * (.7 * slow + .05 * white);
        }
        for (int pass = 0; pass < 2; ++pass) {
            const int kept = (b + pass) % 2;
            const auto start = std::chrono::steady_clock::now();
            for (const double x : input) {
                source[inputSource] = x;
                engines[kept].step(source, kDefaultMaxIterations, kFastLiveTolerance);
            }
            times[kept][b] = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        }
    }
    // The dear blocks decide what fits: a gate or compressor costs the same either way while it rests.
    for (auto& t : times) std::ranges::sort(t);
    return times[1][blocks*3/4] < .92 * times[0][blocks*3/4] || decline("not faster");
}

bool EngineStep::screenJunctionBenefit(size_t inputSource, std::span<std::uint8_t> crossedCutoffs) {
    if (inputSource >= dcValues_.size()) {
        const auto candidate = std::find(dcValues_.begin(), dcValues_.end(), 0.0);
        if (candidate == dcValues_.end()) return decline("no probe source");
        inputSource = static_cast<size_t>(candidate - dcValues_.begin());
    }
    // The route is timed against the generic Preview solve and checked against Fast: the generic Preview
    // solve alone sits near −87 dB of Fast on the MT-2.
    // a fixed screen takes no timing decision, so the generic solve only plays for the cutoff guards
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
    preview.prepareCircuitPlan();
    preview.loadedJunction_ = std::move(loadedJunction_);
    preview.loadedJunction_.revision = preview.linearRebuilds();
    preview.loadedJunction_.controlRevision = preview.liveControlRevision();
    preview.useRoutes(route::Mode::preview);

    constexpr int blocks = 24, frames = 32;
    std::array<double, blocks> ratios{};
    std::vector<double> signal(N_), difference(N_), genericDifference(N_);
    const auto initial = reference ? reference->node_ : fast.node_;
    auto source = dcValues_;
    bool valid = true;
    std::array<std::vector<double>, 3> samples;
    for (auto& s : samples) s.resize(size_t(N_)*frames);
    for (int b = 0; b < blocks; ++b) {
        leaveStoppedBuild();
        std::array<double, frames> input{};
        for (int i = 0; i < frames; ++i) {
            const double t = (b*frames+i)/fs_;
            const double a = b < 5 ? .008 : 1.2;
            input[i] = b > 18 ? 0.0 : a*(.6*std::sin(2300.*t) + .4*std::sin(38700.*t));
        }
        double times[2]{};
        // Alternate the timed order without charging waveform comparison to a path.
        for (int pass = 0; pass < 2; ++pass) {
            const int mode = (b+pass)%2;
            if (!mode && !reference)
                continue;
            Engine& engine = mode ? preview : *reference;
            const auto start = std::chrono::steady_clock::now();
            for (int i = 0; i < frames; ++i) {
                source[inputSource] = dcValues_[inputSource] + input[i];
                const auto& nodes = engine.step(source, kDefaultMaxIterations, kFastLiveTolerance);
                valid &= !engine.lastStateRejected();
                std::copy_n(nodes.begin(), N_, samples[mode].data()+size_t(i)*N_);
            }
            times[mode] = std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
        }
        ratios[b] = times[1] / std::max(1e-12, times[0]);
        for (int i = 0; i < frames; ++i) {
            source[inputSource] = dcValues_[inputSource] + input[i];
            std::copy_n(fast.step(source, kDefaultMaxIterations, kFastLiveTolerance).begin(), N_, samples[2].data()+size_t(i)*N_);
        }
        if (!crossedCutoffs.empty()) {
            // Reconstruct the reference terminals outside both timed regions.
            const auto voltage = [&](int port, int frame) {
                const auto& term = rootPortInfo_[port];
                const auto node = [&](int n) { return n == N_ ? 0.0 : samples[0][size_t(frame)*N_ + n]; };
                return node(term.a) - node(term.b) + net_.roffAff[port].eval(source);
            };
            for (int i = 0; i < frames; ++i) {
                source[inputSource] = dcValues_[inputSource] + input[i];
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
                const double err = samples[1][k] - samples[2][k];
                const double ac = samples[2][k] - initial[j];
                signal[j] += ac*ac;
                difference[j] += err*err;
                if (reference) {
                    const double genericErr = samples[0][k] - samples[2][k];
                    genericDifference[j] += genericErr*genericErr;
                }
            }
    }
    // Every node within −90 dB of Fast, or within the Preview stop when it barely moves.
    // The route replaces the generic solve, so a node where that solve is further from Fast is no loss.
    for (int j = 0; j < N_; ++j)
        if (!(difference[j] <= std::max({kPreviewTolerance*kPreviewTolerance*blocks*frames, 1e-9*signal[j], genericDifference[j]})))
            valid = false;
    std::sort(ratios.begin(), ratios.end());
    loadedJunction_ = std::move(preview.loadedJunction_);
    loadedJunction_.seed = true;
    loadedJunction_.cooldown = loadedJunction_.misses = 0;
    loadedJunction_.revision = linearRebuilds();
    loadedJunction_.controlRevision = liveControlRevision();
    if (!valid) return decline("screen: replay differs from generic");
    if (!(preview.loadedJunctionHits() > blocks*frames*3/5)) return decline("screen: route misses too often");
    if (fixedPlanScreen ? fixedPlanScreen != 1 : !(ratios[blocks/2] < .92 && ratios[blocks*3/4] < 1.0)) return decline("screen: not faster");
    return true;
}

} // namespace wdf
