#pragma once

// Time-domain WDF engine: R-type root network, bilinear reactive elements.
//
// This header is the public face of the engine and nothing else -- the whole
// implementation lives beside it in `src/wdf/`, one level per job:
//
//     EngineCore     topology, state, buffers, diagnostics   (level 1)
//     EngineSolve    the nonlinear root: Newton + closed form (level 2)
//     EngineCompile  the R-type transfer, DC, parameters      (level 3)
//     EngineStep     seeding and one sample                   (level 4)
//
// `Engine` is the single type a caller uses. The levels below it are an
// implementation detail of this file's organization, not a second API: they are
// public bases so their methods stay reachable on an `Engine`.
//
// The per-sample math, and why each piece is where it is, is documented at the
// top of `EngineCore.h`; the derivations are in `docs/PERFORMANCE.md`.

#include "wdf/EngineStep.h"

#include <array>
#include <memory>
#include <optional>
#include <span>

namespace wdf {

// 1 (pool renders, or LIVEWDF_PLAN_SCREEN=first) takes a faster plan whenever it plays as the exact one does, 2 (=second)
// never; 0 races them on CPU time, which load can swing, so two renders of a piece may play different plans. Per thread.
extern thread_local int fixedPlanScreen;

class Engine : public EngineStep {
    static constexpr size_t planLimit = 5;
public:
    /// Compile `circuit` and prepare to run at `fs` Hz. Throws if the network is
    /// singular. Runs the transfer build, sizes every buffer, and seeds the
    /// reactive states from the DC operating point, so the first `step()` already
    /// reproduces the operating point. `gridCurrent = false` builds every triode
    /// with the plate-only law.
    Engine(const Circuit& circuit, double fs, bool gridCurrent = true)
        : EngineStep(circuit, fs, gridCurrent), gridCurrent_(gridCurrent) {
        // A floating group's last pivot cancels to zero or to rounding depending on the rate, so its nodes decide, not the pivot.
        const auto builds = [this] { return floatingNodes(net_.elems, N_, &net_.rp).empty() && rebuildLinear(); };
        if (!builds() && !(embedOpAmpOutputResistance() && builds()) && !(keepFloatingNodes() && rebuildLinear()))
            throw std::runtime_error("rootTransfer failed (singular linear network)");
        detectSwitchLatches();
        allocateBuffers();
        reset();
        if (consecutiveStateRejects_ >= 8)
            throw std::runtime_error("no DC operating point, and the circuit does not start from its network bias: the solve fails at node " +
                                     nodeNames().at(static_cast<size_t>(lastRejectNodeIndex_)));
        preparePlainBjts();
    }

    void reset() {
        if (bipolarPreview_) resetBipolarPreviewHistory();
        EngineStep::reset();
    }
    /// Back to where the last `reset` settled, its delay lines too; copies only, so the audio thread may.
    void silence() noexcept {
        if (bipolarPreview_) resetBipolarPreviewHistory();
        returnToRest();
        cap_.goesOn = false;
        iiBefore_ = ii_;
        for (auto& bbd : bucketBrigades_)
            bbd.delay.reset(bbd.input.voltage(rest_.nodes, dcValues_.data(), dcValues_.size()));
    }

    /// Counts, saves or restores this engine's own state.
    void walkState(StateWalk& walk) {
        if (walk.mode != StateWalk::count)
            releaseBipolarPreview(), settleNodes();
        EngineStep::walkState(walk, *this);
        if (walk.mode != StateWalk::count)
            startFromState();
    }

    /// A bipolar Preview that stops playing hands its state back at once; while it plays, `stepOutputOnly` solves the output alone.
    void useRoutes(route::Mode mode, unsigned routes) {
        EngineStep::useRoutes(mode, routes);
        if (!plays(route::bipolar)) releaseBipolarPreview();
    }
    void useRoutes(route::Mode mode) { useRoutes(mode, route::forMode(mode)); }
    bool stepOutputOnly(double in, double& out) noexcept { return plays(route::bipolar) && stepBipolarPreview(in, out); }

    const std::vector<double>& step(const std::vector<double>& sources,
                                    int maxIter = kDefaultMaxIterations, double tol = kDefaultTolerance) {
        return step(sources.data(), sources.size(), maxIter, tol);
    }

    const std::vector<double>& step(const double* sources, size_t count,
                                    int maxIter = kDefaultMaxIterations, double tol = kDefaultTolerance) {
        if (bipolarPreview_) releaseBipolarPreview();
        return EngineStep::step(sources, count, maxIter, tol);
    }

    // A single-output approximation for static BJT/diode networks. Preparation
    // allocates and qualifies the fixed schematic away from the audio thread.
    bool prepareBipolarPreview(size_t inputSource, int outputNode, double requestedPeak = 1.2, bool allowPad = false);
    /// Off-thread preparation and playback screen against the current Fast solve. `outputOnly` steps the states alone.
    bool prepareAffineNodePreview(size_t inputSource, int outputNode, bool outputOnly = false);
    bool stepBipolarPreview(double inputVolts, double& outputVolts) noexcept;
    bool bipolarPreviewActive() const noexcept;
    /// A completed input attenuation can make a tripped plan usable before silence.
    void retryBipolarPreviewAfterAttenuation() noexcept;
    void releaseBipolarPreview() noexcept;
    /// A bipolar Preview follows moving pots, not a moving switch contact: the solver plays until the next one is prepared.
    bool setLiveControls(const std::vector<std::pair<int, double>>& pots, const std::vector<std::pair<int, double>>& rheostats,
                         const std::vector<std::pair<int, double>>& resistors = {});
    // The caller has validated the worker's topology and controls for this engine.
    void adoptBipolarPreview(Engine& prepared) noexcept;

    /// Prepare at most five affine slope patterns for a coupled root. Call
    /// outside the audio callback. A separate engine measures the patterns,
    /// so preparing a plan never changes this engine's audio state. A change
    /// to the linear network discards the plans along with the root partition.
    size_t prepareMixedAffineReduction(size_t inputSource, double peakVolts = 0.36);

    /// Snapshot setup data on the control side. The job can be built without
    /// touching the live engine and installed with a short buffer swap.
    class MixedAffineSetup {
    public:
        MixedAffineSetup(const Engine& engine, const Circuit& circuit)
            : circuit_(foldDiodeStacks(circuit)), transfer_(static_cast<size_t>(engine.rootCount() * engine.rootCount())) {}
        void build(std::optional<std::span<const unsigned>> cachedMasks = {});
        std::vector<unsigned> slopeMasks() const;
        double sampleRate() const noexcept { return rate_; }
        size_t inputSource() const noexcept { return input_; }
        std::span<const double> transferMatrix() const noexcept { return transfer_; }

    private:
        friend class Engine;
        const Engine* owner_ = nullptr;
        Circuit circuit_;
        double rate_ = 0.0;
        size_t input_ = 0;
        bool gridCurrent_ = true, holds_ = false;
        long long revision_ = 0;
        std::vector<double> transfer_;
        std::vector<NewtonBlock> plans_;
    };

    std::optional<MixedAffineSetup> captureMixedAffineSetup(size_t inputSource) const;
    /// Into storage made beforehand, so the audio thread can take it.
    bool captureMixedAffineSetup(MixedAffineSetup& setup, size_t inputSource) const noexcept;
    bool installMixedAffineSetup(MixedAffineSetup& setup);

    long long mixedAffineRevision() const noexcept { return mixedAffineRevision_; }
    long long mixedAffineAttempts() const { return mixedAffineAttempts_; }
    long long mixedAffineAccepted() const { return mixedAffineAccepted_; }

    class LiveTransferSetup {
    public:
        explicit LiveTransferSetup(const Circuit& circuit)
            : circuit_(foldDiodeStacks(circuit)), capState_(circuit.cap.size()), indState_(circuit.ind.size()) { liveResistors_.reserve(circuit_.res.size()); }
        /// Create the other channel's snapshot from this same base circuit.
        LiveTransferSetup makePeer();
        /// Reads mixed (only with a transfer to adjust) and lag from `routes`; prepareRoutes keeps a lag prepared here.
        void build(size_t inputSource, unsigned routes = 0);
        /// Prepare the routes in `routes` from the DC point; a masked-off route is not prepared.
        void prepareRoutes(size_t inputSource, int outputNode, unsigned routes, bool allowOutputOnly = false,
                           double requestedPeak = 1.2, bool allowPad = false, std::span<const int> readNodes = {},
                           const Engine* lampSource = nullptr, const Engine* twin = nullptr);
        /// Prepare both channels. True means they share a qualification and own separate playback state.
        bool prepareCompiledPreviewPair(LiveTransferSetup& peer, size_t inputSource, int outputNode,
                                        bool allowOutputOnly, double requestedPeak, bool allowPad,
                                        std::span<const int> readNodes = {});
        bool needsLampRefinement() const noexcept;
        /// Compare the prepared channels on the worker and drop unprofitable plans.
        bool screenCircuitPlan(LiveTransferSetup& peer, size_t inputSource, int outputNode);

    private:
        friend class Engine;
        const Engine* owner_ = nullptr;
        Circuit circuit_;
        double rate_ = 0.0;
        bool gridCurrent_ = true, planOnly_ = false;
        unsigned routes_ = 0;
        std::array<unsigned, planLimit> affineMasks_{};
        size_t maskCount_ = 0;
        long long linearRevision_ = 0, controlRevision_ = 0, affineRevision_ = 0;
        bool refreshLamp_ = false;
        std::vector<double> capState_, indState_;
        std::vector<int> liveResistors_;
        std::unique_ptr<Engine> prepared_;
        struct BaseCircuitIdentity {};
        std::shared_ptr<const BaseCircuitIdentity> baseCircuit_;
    };

    /// Copy live numeric settings into a setup created from this engine's
    /// original circuit. Build on a worker; installation keeps live DSP state.
    /// planOnly snapshots an unadjusted transfer and installs just its solver plan.
    bool captureLiveTransferSetup(LiveTransferSetup& setup, bool planOnly = false) const noexcept;
    /// `readNodes`: what the caller reads beside the output; a junction state step carries them, the other output-only routes do not.
    /// `twin`: a prepared engine of the same circuit, rate and knobs, whose routes this one takes instead of deriving them again.
    void prepareRoutes(size_t inputSource, int outputNode, unsigned routes, bool allowOutputOnly = false,
                       double requestedPeak = 1.2, bool allowPad = false, std::span<const int> readNodes = {}, bool quickLamp = false,
                       const Engine* lampSource = nullptr, const Engine* twin = nullptr);
    /// An instrument's junction route: its sources all drive it, so `note`, their volts sample after sample over
    /// `noteSamples`, stands in for the input's test signal. False, with nothing to play, where the circuit keeps the regular solve.
    bool prepareNoteRoutes(std::span<const double> note, int outputNode);
    static constexpr int noteSamples = 1024;
    bool canInstallLiveTransferSetup(const LiveTransferSetup& setup) const noexcept;
    bool installLiveTransferSetup(LiveTransferSetup& setup) noexcept;

private:
    long long mixedAffineRevision_ = 0;
    bool gridCurrent_;
    void qualifyBipolarControlMotion(size_t inputSource, int outputNode);
    void qualifyBipolarPreviewRange(size_t inputSource, int outputNode, double peak, bool allowPad);
    void resetBipolarPreviewHistory() noexcept;
    void copyBipolarPreviewFrom(const Engine& source);
    struct BipolarPreview;
    std::shared_ptr<BipolarPreview> bipolarPreview_;
    int mixedAffineBlock() const noexcept;
    /// This circuit's part values and positions into a copy of it; false when it is another circuit.
    bool copyLiveValues(Circuit& to) const noexcept;
    bool canPrepareMixedAffineReduction(size_t inputSource) const noexcept;
    void compileMixedAffinePlans(std::span<const unsigned> masks);
    std::vector<std::pair<unsigned, int>> measureAffineSlopes(size_t inputSource, double peakVolts,
                                                            double tol = kDefaultTolerance,
                                                            long long* evaluations = nullptr);
};

}  // namespace wdf
