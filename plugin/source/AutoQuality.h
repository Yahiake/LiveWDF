#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>

namespace livewdf {

// Which blocks on Auto play Full in Preview. All Lite is the mandatory part that always fits; a Full is admitted one
// block at a time while the callback stays under the bound with that block's worst cost added (Buttazzo's elastic
// tasks), down at once on cuts or callbacks near the deadline, up slowly after a shadow trial (Valve adaptive quality),
// and a block just abandoned waits longer each time (dash.js switch history). Times are in callbacks.
template <size_t N>
class AutoQuality {
public:
    enum class State : uint8_t { lite, trial, full }; // a trial runs the Full unheard while the Lite plays
    struct Tick {
        float level = 0;    // peak input this callback
        float liteCost = 0; // share of the budget the Lite took, 0 when it did not run
        float fullCost = 0; // the same for the Full
        bool cut = false;
    };
    static constexpr float kUnscored = std::numeric_limits<float>::infinity(); // ranks as the least faithful
    static constexpr int kWindow = 64, kCalmWindows = 3, kLockWindows = 2, kLoudSeconds = 60;
    static constexpr float kCalm = .70f, kBound = .85f, kPanic = .90f, kLoud = .5f, kSilence = 1e-3f;
    static constexpr double kFirstWait = 2, kMaxWait = 60, kCleanSeconds = 60, kCutSpan = 1;

    explicit AutoQuality(double callbacksPerSecond) : rate_(callbacksPerSecond) {}

    // A block was loaded (switch, preset, option): it starts on Lite. The worst Full it showed only goes up, and
    // survives only a reload under the same key (circuit, oversampling, rate, block size). liteError: higher = less faithful.
    void reload(size_t i, bool onAuto, uint64_t key, float liteError, float tableLite, float tableFull) {
        auto& b = blocks_[i];
        trial_ &= b.state != State::trial;
        const bool same = key == b.key;
        b = Block{.on = onAuto, .key = key, .error = liteError, .tableLite = tableLite, .tableFull = tableFull,
                  .worst = same ? b.worst : 0.f, .measured = same && b.measured, .readyAt = now_};
    }
    State state(size_t i) const { return blocks_[i].state; }

    void callback(float load, const std::array<Tick, N>& ticks) {
        ++now_;
        if (const auto second = static_cast<int64_t>(static_cast<double>(now_) / rate_); second != second_) {
            second_ = second;
            for (auto& b : blocks_)
                b.loud[static_cast<size_t>(second_ % kLoudSeconds)] = 0;
        }
        bool anyCut = false;
        for (size_t i = 0; i < N; ++i) {
            auto& b = blocks_[i];
            const auto& t = ticks[i];
            anyCut |= t.cut;
            auto& loud = b.loud[static_cast<size_t>(second_ % kLoudSeconds)];
            loud = std::max(loud, t.level);
            if (!b.on)
                continue;
            if (t.liteCost > 0 && b.tableLite > 0)
                b.windowRatio = std::max(b.windowRatio, t.liteCost / b.tableLite);
            if (b.state == State::lite)
                continue;
            b.worst = std::max(b.worst, t.fullCost);
            b.measured = true;
            if (b.state == State::trial) {
                if (t.cut || load > kBound) {
                    demote(b);
                    continue;
                }
                b.loudSeen |= t.level > kSilence && t.level >= kLoud * *std::ranges::max_element(b.loud);
                if (++b.trialLength >= kWindow && b.loudSeen) {
                    b.state = State::full;
                    b.clean = 0;
                    trial_ = false;
                    promoteAfter_ = now_ + kLockWindows * kWindow;
                }
            } else if (t.cut) {
                if (static_cast<double>(now_ - b.lastCut) <= kCutSpan * rate_)
                    demote(b);
                else
                    b.lastCut = now_, b.clean = 0;
            } else if (static_cast<double>(++b.clean) >= kCleanSeconds * rate_) {
                b.wait = kFirstWait;
            }
        }
        // Two callbacks near the deadline in one window without a cut to show for it: shed Full, most faithful Lite
        // first, one per callback, until a fresh window stays under the bound. The old history no longer says anything.
        if (load > kPanic && !anyCut && ++over_ >= 2) {
            shedding_ = true;
            demoteMostFaithful();
            windowLength_ = 0, peak_ = 0, over_ = 0, calmWindows_ = 0;
            return;
        }
        if (shedding_ && load > kBound)
            demoteMostFaithful();
        peak_ = std::max(peak_, load);
        if (++windowLength_ == kWindow)
            closeWindow();
        if (!shedding_)
            promote();
    }

private:
    struct Block {
        bool on = false;
        uint64_t key = ~uint64_t{0};
        float error = kUnscored, tableLite = 0, tableFull = 0, worst = 0, windowRatio = 0;
        bool measured = false, loudSeen = false;
        State state = State::lite;
        int64_t readyAt = 0, lastCut = std::numeric_limits<int32_t>::min(), clean = 0;
        int trialLength = 0;
        double wait = kFirstWait;
        std::array<float, kLoudSeconds> loud{}; // peak input per second
    };

    void demote(Block& b) {
        trial_ &= b.state != State::trial;
        b.state = State::lite;
        b.readyAt = now_ + static_cast<int64_t>(b.wait * rate_);
        b.wait = std::min(2 * b.wait, kMaxWait);
    }
    void demoteMostFaithful() {
        Block* pick = nullptr;
        for (auto& b : blocks_)
            if (b.on && b.state == State::full && (pick == nullptr || b.error < pick->error))
                pick = &b;
        if (pick != nullptr)
            demote(*pick);
    }
    void closeWindow() {
        shedding_ &= peak_ >= kBound;
        calmWindows_ = peak_ < kCalm ? calmWindows_ + 1 : 0;
        lastPeak_ = peak_;
        // This machine against the cost table, from what played: seeds the Full of blocks not measured yet.
        ratio_ = 0;
        for (auto& b : blocks_) {
            if (b.measured && b.tableFull > 0)
                ratio_ = std::max(ratio_, b.worst / b.tableFull);
            ratio_ = std::max(ratio_, b.windowRatio);
            b.windowRatio = 0;
        }
        windowLength_ = 0, peak_ = 0, over_ = 0;
    }
    void promote() {
        if (trial_ || now_ < promoteAfter_ || calmWindows_ < kCalmWindows)
            return;
        Block* pick = nullptr;
        for (auto& b : blocks_) {
            const float cost = b.measured ? b.worst : b.tableFull * (ratio_ > 0 ? ratio_ : 1.f);
            if (b.on && b.state == State::lite && now_ >= b.readyAt && lastPeak_ + cost < kBound
                && (pick == nullptr || b.error > pick->error))
                pick = &b;
        }
        if (pick == nullptr)
            return;
        pick->state = State::trial;
        pick->trialLength = 0;
        pick->loudSeen = false;
        trial_ = true;
    }

    double rate_;
    std::array<Block, N> blocks_{};
    int64_t now_ = 0, second_ = -1, promoteAfter_ = 0;
    int windowLength_ = 0, over_ = 0, calmWindows_ = 0;
    float peak_ = 0, lastPeak_ = 0, ratio_ = 0;
    bool trial_ = false, shedding_ = false;
};

} // namespace livewdf
