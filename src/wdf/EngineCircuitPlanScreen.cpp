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
                        bool testOverload = false) {
    if (fixedPlanScreen == 2)
        return false;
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
                                             Engine::kFastLiveTolerance)[output];
                if (engine.lastStateRejected() || !std::isfinite(audio[mode][i]) ||
                    (!fixedPlanScreen && (i % 16) == 15 && Clock::now() >= stop))
                    return false;
            }
            elapsed[mode][b] = profileSeconds() - start;
            if (!fixedPlanScreen && (!(elapsed[mode][b] > 0.0) || Clock::now() >= stop))
                return false;
            misses[mode] += elapsed[mode][b] > secondsPerBlock;
        }
        for (size_t i = 0; i < frames; ++i)
            if (std::abs(audio[1][i] - audio[0][i]) > 2e-6 + 1e-5 * std::abs(audio[0][i]))
                return false;
    }
    if (fixedPlanScreen)
        return true;
    for (auto& times : elapsed)
        std::sort(times.begin(), times.end());
    // Require a clear median win without buying it with worse callback tails. The tail is the slowest
    // quarter's total, since one block's time swings past 10% with machine load and flipped the choice.
    const auto tail = [](const auto& times) { return std::accumulate(times.end() - blocks / 4, times.end(), 0.0); };
    return elapsed[1][blocks / 2] < .90 * elapsed[0][blocks / 2] && tail(elapsed[1]) <= 1.05 * tail(elapsed[0]) &&
           misses[1] <= misses[0];
}
} // namespace

bool Engine::prepareAffineNodePreview(size_t inputSource, int outputNode) {
    if (inputSource >= dcValues_.size() || outputNode < 0 || outputNode >= N_) {
        affineNodes_ = {};
        return false;
    }
    if (!buildAffineNodePreview())
        return false;
    Engine candidate(circuit_, fs_, gridCurrent_), reference(circuit_, fs_, gridCurrent_);
    // Exercise private engines so screening never consumes a live sample or
    // leaves a fallback factorization from the overload test attached.
    if (reference.Z_ != Z_ || reference.Xe_ != Xe_ || reference.Xr_ != Xr_) {
        affineNodes_ = {};
        return false;
    }
    for (Engine* engine : {&candidate, &reference}) {
        engine->prepareCircuitPlan();
        if (affineRoot_.rows.empty())
            engine->affineRoot_ = {};
        if (rootFactors_.empty())
            engine->rootFactors_.clear();
    }
    candidate.affineNodes_ = std::move(affineNodes_);
    candidate.affineNodes_.revision = candidate.linearRebuilds();
    candidate.useRoutes(route::Mode::preview);
    const auto stop = std::chrono::steady_clock::now() + std::chrono::milliseconds(350);
    const bool passed = winsPlaybackScreen<96>(candidate, reference, inputSource, outputNode, true, stop, true) &&
                        candidate.affineNodePreviewHits() > 0;
    if (passed) {
        candidate.prepareAffineMotion();
        if (candidate.affineNodes_.motion) {
            const auto hits = candidate.affineRootHits();
            const auto moveStop = std::chrono::steady_clock::now() + std::chrono::milliseconds(350);
            if (!winsPlaybackScreen<32, true>(candidate, reference, inputSource, outputNode, true, moveStop) ||
                candidate.affineRootHits() == hits)
                candidate.affineNodes_.motion.reset();
            candidate.resetAffineMotion();
        }
        affineNodes_ = std::move(candidate.affineNodes_);
        affineNodes_.revision = linearRebuilds();
    } else {
        affineNodes_ = {};
    }
    return passed;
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
        if (candidate.hasAffineRootPlan()) {
            // Pay for a direct candidate only if it beats the already prepared
            // nonlinear predictor. Compare both from the same physical reset.
            auto direct = std::move(reference.affineRoot_);
            const auto initialFactors = reference.rootFactors_;
            const auto initialPivots = reference.rootPivots_;
            if (winsPlaybackScreen(candidate, reference, inputSource, outputNode, true, stop))
                reference.affineRoot_ = std::move(direct);
            else
                candidate.affineRoot_ = {};
            for (auto* engine : {&candidate, &reference}) {
                engine->rootFactors_ = initialFactors;
                engine->rootPivots_ = initialPivots;
                engine->reset();
            }
        }
        if (winsPlaybackScreen(candidate, reference, inputSource, outputNode, false, stop)) {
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

void Engine::screenJunctionSeed(Engine& reference, size_t input, int output, unsigned routes) {
    // A profitable circuit plan already owns this solve. Only challenge the ordinary Newton fallback.
    if (!rootFactors_.empty() || hasAffineRootPlan() || nRed_ < 24 || K_ > LoadedJunctionPlan::maxPorts ||
        blockCount_ != 1 || !nBjt_ || !nD_ || nOpAmp_ || nCtrl_ || powerSagEnabled_ ||
        input >= dcValues_.size() || output < 0 || output >= N_)
        return;

    bool negativeReverse = false;
    if (!buildLoadedJunctionPlan({}, std::vector<bool>(nBjt_), false, negativeReverse, {}, true))
        return;
    useRoutes(route::Mode::fast, routes);
    reference.useRoutes(route::Mode::fast, routes);
    const auto stop = std::chrono::steady_clock::now() + std::chrono::milliseconds(350);
    if (!winsPlaybackScreen<8>(*this, reference, input, output, false, stop) || !loadedJunctionHits()) {
        loadedJunction_ = {};
        return;
    }
    loadedJunction_.seed = true;
    loadedJunction_.cooldown = loadedJunction_.misses = 0;
    std::ranges::fill(loadedJunction_.accepted, 0.);
    reference.loadedJunction_ = loadedJunction_;
}

} // namespace wdf
