#include "format/ProbeCache.h"
#include "wdf/Engine.h"

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <numbers>
#include <numeric>

namespace wdf {

thread_local int fixedPlanScreen = [] {
    const char* choice = std::getenv("LIVEWDF_PLAN_SCREEN");
    return !choice ? 0 : !std::strcmp(choice, "first") ? 1 : !std::strcmp(choice, "second") ? 2 : 0;
}();

namespace {

double profileSeconds() noexcept {
#if defined(CLOCK_THREAD_CPUTIME_ID)
    timespec ts{};
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) == 0)
        return double(ts.tv_sec) + 1e-9 * double(ts.tv_nsec);
    return std::numeric_limits<double>::quiet_NaN();
#else
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
#endif
}

// The two worker-owned engines start at their DC point with the same controls.
// Compare the existing Fast Live solver to exactly the plan being published.
template<size_t blocks = 32, bool moveControls = false>
bool winsPlaybackScreen(Engine& candidate, Engine& reference, size_t input, int output,
                        bool referenceCompiled, std::chrono::steady_clock::time_point stop,
                        bool testOverload = false, bool exact = false) {
    if (fixedPlanScreen == 2)
        return false;
    const double tolerance = exact ? Engine::kDefaultTolerance : Engine::kFastLiveTolerance;
    constexpr size_t frames = 128;
    using Clock = std::chrono::steady_clock;
    std::array<std::array<double, blocks>, 2> elapsed{};
    std::array<std::array<double, frames>, 2> audio{};
    std::array<double, frames> drive{};
    auto sources = reference.dcValues();
    const double bias = sources[input];
    const double rate = reference.fs();
    std::array<Engine*, 2> engines{&reference, &candidate};
    candidate.useRoutes(candidate.mode(), candidate.routes() | route::plan);
    reference.useRoutes(reference.mode(), referenceCompiled ? reference.routes() | route::plan : reference.routes() & ~route::plan);
    const double secondsPerBlock = frames / rate;
    std::vector<std::pair<int, double>> pots, rheostats;
    if constexpr (moveControls) {
        for (auto* e : engines) {
            e->prepareLiveControls();
            e->reset();
        }
        if (!reference.pots().empty()) pots.emplace_back(0, 0.);
        if (!reference.varRes().empty()) rheostats.emplace_back(0, 0.);
        if (pots.empty() && rheostats.empty()) return false;
    }
    int misses[2]{};
    // a fixed screen only checks validity, so two blocks per segment do
    const size_t played = fixedPlanScreen ? 8 : blocks;
    for (size_t b = 0; b < played; ++b) {
        leaveStoppedBuild();
        for (size_t i = 0; i < frames; ++i) {
            const double time = (b * frames + i) / rate;
            // Quiet input, clipping, a decaying note, then silence.
            const double level = b < played / 4 ? .005 : b < played / 2 ? 1.2 :
                b < 3 * played / 4 ? 1.2 * std::exp(-6.0 * ((b - played / 2) + double(i) / frames) / double(played / 4)) : 0.;
            const double phase = 2.0 * std::numbers::pi * time;
            if (testOverload) {
                // Exercise clip entry, sustained overload and recovery. An ill-conditioned
                // reference can first reject well after the initial transition.
                const double driveLevel = b < played/4 ? .01 : b < played/2 ? 38. :
                                          b < 3*played/4 ? 1.5 : .0001;
                drive[i] = bias + driveLevel * (.6 * std::sin(997. * phase) + .34 * std::sin(6393. * phase) +
                                                .098 * std::sin(19103. * phase));
            } else
                drive[i] = bias + level * (.7 * std::sin(193. * phase) + .3 * std::sin(1327. * phase));
        }
        for (size_t order = 0; order < 2; ++order) {
            const size_t mode = (b + order) % 2;
            Engine& engine = *engines[mode];
            const double start = profileSeconds();
            for (size_t i = 0; i < frames; ++i) {
                if constexpr (moveControls) {
                    if (i % 8 == 0) {
                        const int phase = int((b * frames + i) / 8) % 128;
                        const double position = .2 + .6 * std::min(phase, 128 - phase) / 64.;
                        if (!pots.empty()) pots[0].second = position;
                        if (!rheostats.empty()) rheostats[0].second = position;
                        if (!engine.setLiveControls(pots, rheostats)) return false;
                    }
                }
                sources[input] = drive[i];
                audio[mode][i] = engine.step(sources, Engine::kDefaultMaxIterations,
                                             tolerance)[output];
                if (engine.lastStateRejected() || !std::isfinite(audio[mode][i]) ||
                    (!fixedPlanScreen && (i % 16) == 15 && Clock::now() >= stop))
                    return false;
            }
            elapsed[mode][b] = profileSeconds() - start;
            if (!fixedPlanScreen && (!(elapsed[mode][b] > 0.0) || Clock::now() >= stop))
                return false;
            misses[mode] += elapsed[mode][b] > secondsPerBlock;
        }
        for (size_t i = 0; i < frames; ++i) {
            // While every op-amp is linear an exact map differs by rounding and the reference's own stop alone.
            const double expected = std::abs(audio[0][i]);
            const double allowed = exact && b < played / 4 ? 5 * tolerance + 1e-9 * expected : 2e-6 + 1e-5 * expected;
            if (std::abs(audio[1][i] - audio[0][i]) > allowed)
                return false;
        }
    }
    if (fixedPlanScreen)
        return true;
    for (auto& times : elapsed)
        std::sort(times.begin(), times.end());
    // Require a clear median win without buying it with worse callback tails. The tail is the slowest
    // quarter's total, since one block's time swings past 10% with machine load and flipped the choice.
    const auto tail = [](const auto& times) { return std::accumulate(times.end() - blocks / 4, times.end(), 0.0); };
    // A railed block plays the generic solve either way, so an exact map is timed on the blocks it can play
    // and its tail only bounds what the retries add.
    if (exact)
        return elapsed[1][blocks / 8] < .90 * elapsed[0][blocks / 8] && tail(elapsed[1]) <= 1.25 * tail(elapsed[0]);
    const size_t typical = blocks / 2;
    return elapsed[1][typical] < .90 * elapsed[0][typical] && tail(elapsed[1]) <= 1.05 * tail(elapsed[0]) &&
           misses[1] <= misses[0];
}
} // namespace

bool Engine::prepareAffineNodePreview(size_t inputSource, int outputNode, bool outputOnly) {
    settleNodes();
    if (inputSource >= dcValues_.size() || outputNode < 0 || outputNode >= N_) {
        affineNodes_ = {};
        return decline("no input or output");
    }
    if (!buildAffineNodePreview(outputOnly ? outputNode : -1))
        return false;
    Engine candidate(circuit_, fs_, gridCurrent_), reference(circuit_, fs_, gridCurrent_);
    // Exercise private engines so screening never consumes a live sample or
    // leaves a fallback factorization from the overload test attached.
    if (reference.Z_ != Z_ || reference.Xe_ != Xe_ || reference.Xr_ != Xr_) {
        affineNodes_ = {};
        return decline("screen engines differ in network");
    }
    for (Engine* engine : {&candidate, &reference}) {
        engine->prepareCircuitPlan();
        if (affineRoot_.rows.empty())
            engine->affineRoot_ = {};
        if (rootFactors_.empty())
            engine->rootFactors_.clear();
    }
    const bool exact = !affineNodes_.states.panels.empty();
    candidate.affineNodes_ = std::move(affineNodes_);
    candidate.affineNodes_.revision = candidate.linearRebuilds();
    candidate.useRoutes(route::Mode::preview);
    const std::vector<double> settings{double(gridCurrent_), double(affineRoot_.rows.empty()), double(rootFactors_.empty()), double(exact)};
    const bool passed = ProbeCache::decide(circuit_, "affine", fs_, inputSource, settings, [&] {
        // Sustained overload is slow to solve: the exact map gets by on a third of it and waits out a busy core.
        const auto stop = std::chrono::steady_clock::now() + std::chrono::milliseconds(exact ? 2000 : 350);
        const auto screen = exact ? winsPlaybackScreen<32> : winsPlaybackScreen<96>;
        return screen(candidate, reference, inputSource, outputNode, true, stop, true, exact) &&
               candidate.affineNodePreviewHits() > 0 ? "1" : "0";
    }) == "1";
    if (passed) {
        candidate.prepareAffineMotion();
        if (candidate.affineNodes_.motion) {
            if (ProbeCache::decide(circuit_, "motion", fs_, inputSource, settings, [&] {
                    const auto hits = candidate.affineRootHits();
                    const auto moveStop = std::chrono::steady_clock::now() + std::chrono::milliseconds(350);
                    return winsPlaybackScreen<32, true>(candidate, reference, inputSource, outputNode, true, moveStop) &&
                           candidate.affineRootHits() != hits ? "1" : "0";
                }) != "1")
                candidate.affineNodes_.motion.reset();
            candidate.resetAffineMotion();
        }
        affineNodes_ = std::move(candidate.affineNodes_);
        affineNodes_.revision = linearRebuilds();
        affineNodes_.ahead = false;
        affineNodes_.cooldown = 0;
        affineNodes_.retry = 1;
    } else {
        affineNodes_ = {};
    }
    return passed || decline("screen: replay differs or is not faster");
}

bool Engine::LiveTransferSetup::screenCircuitPlan(LiveTransferSetup& peer, size_t inputSource, int outputNode) {
    if (!prepared_ || !peer.prepared_)
        return false;
    auto& candidate = *prepared_;
    auto& reference = *peer.prepared_;
    const bool eligible = !candidate.rootFactors_.empty() || candidate.hasAffineRootPlan();
    if (eligible && maskCount_ == peer.maskCount_ &&
        std::equal(affineMasks_.begin(), affineMasks_.begin() + maskCount_, peer.affineMasks_.begin()) &&
        rate_ == peer.rate_ && candidate.net_.eG == reference.net_.eG &&
        inputSource < candidate.dcValues().size() && candidate.dcValues() == reference.dcValues() &&
        outputNode >= 0 && outputNode < candidate.N_ && outputNode < reference.N_) {
        const auto stop = std::chrono::steady_clock::now() + std::chrono::milliseconds(350);
        const auto wins = [&](bool compiled) {
            std::vector<double> settings{double(compiled), double(candidate.hasAffineRootPlan()), double(gridCurrent_), double(planOnly_)};
            settings.insert(settings.end(), affineMasks_.begin(), affineMasks_.begin() + maskCount_);
            return ProbeCache::decide(circuit_, "plan", rate_, inputSource, settings, [&] {
                return winsPlaybackScreen(candidate, reference, inputSource, outputNode, compiled, stop) ? "1" : "0";
            }) == "1";
        };
        if (candidate.hasAffineRootPlan()) {
            // Pay for a direct candidate only if it beats the already prepared
            // nonlinear predictor. Compare both from the same physical reset.
            auto direct = std::move(reference.affineRoot_);
            const auto initialFactors = reference.rootFactors_;
            const auto initialPivots = reference.rootPivots_;
            if (wins(true))
                reference.affineRoot_ = std::move(direct);
            else
                candidate.affineRoot_ = {};
            for (auto* engine : {&candidate, &reference}) {
                engine->rootFactors_ = initialFactors;
                engine->rootPivots_ = initialPivots;
                engine->reset();
            }
        }
        if (wins(false)) {
            // Screening can refactor the candidate at a hot sample. Publish
            // the same initial tangent to both newly installed channels.
            candidate.rootFactors_ = reference.rootFactors_;
            candidate.rootPivots_ = reference.rootPivots_;
            candidate.circuitPlanRetry_ = reference.circuitPlanRetry_;
            return true;
        }
    }

    for (auto* engine : {&candidate, &reference}) {
        engine->affineRoot_ = {};
        engine->rootFactors_.clear();
        engine->circuitResidualColumns_.clear();
        engine->rootPivots_.clear();
    }
    return false;
}

} // namespace wdf
