#include "../source/AutoQuality.h"

using Law = livewdf::AutoQuality<2>;
using State = Law::State;

int main() {
    constexpr double rate = 375; // 128 samples at 48 kHz
    const auto play = [](Law& law, int callbacks, float level, auto&& each) {
        for (int i = 0; i < callbacks; ++i) {
            std::array<Law::Tick, 2> ticks{};
            ticks[0].level = ticks[1].level = level;
            for (size_t b = 0; b < 2; ++b)
                ticks[b].fullCost = law.state(b) == State::lite ? 0.f : .2f;
            each(ticks);
            law.callback(.3f, ticks);
        }
    };

    // Loud once, then quiet or silent: the trial starts but never ends in Full.
    Law quiet(rate);
    quiet.reload(0, true, 1, Law::kUnscored, .05f, .2f);
    play(quiet, 100, .5f, [](auto&) {});
    bool quietStays = quiet.state(0) != State::full;
    play(quiet, 30 * 375, .05f, [](auto&) {});
    quietStays &= quiet.state(0) == State::trial;
    Law silent(rate);
    silent.reload(0, true, 1, Law::kUnscored, .05f, .2f);
    play(silent, 30 * 375, 0.f, [](auto&) {});
    quietStays &= silent.state(0) == State::trial;

    // Room for both: the less faithful one (block 1) trials first, for at least a window, and only then plays Full.
    Law room(rate);
    room.reload(0, true, 1, 3.f, .05f, .2f);
    room.reload(1, true, 2, 20.f, .05f, .2f);
    int trialCallbacks = 0, firstFull = -1;
    play(room, 2000, .5f, [&](auto&) {
        trialCallbacks += room.state(1) == State::trial;
        if (firstFull < 0 && (room.state(0) == State::full || room.state(1) == State::full))
            firstFull = room.state(1) == State::full ? 1 : 0;
    });
    const bool leastFaithfulFirst = firstFull == 1 && trialCallbacks >= Law::kWindow
        && room.state(0) == State::full && room.state(1) == State::full;

    // Two cuts within a second demote; the next trial comes 2 s later, and after it fails the wait is 4 s.
    Law cuts(rate);
    cuts.reload(0, true, 1, Law::kUnscored, .05f, .2f);
    play(cuts, 1000, .5f, [](auto&) {});
    bool waitDoubles = cuts.state(0) == State::full;
    play(cuts, 2, .5f, [](auto& ticks) { ticks[0].cut = true; });
    waitDoubles &= cuts.state(0) == State::lite;
    const auto untilTrial = [&] {
        int n = 0;
        while (cuts.state(0) != State::trial && n < 100 * 375)
            play(cuts, 1, .5f, [](auto&) {}), ++n;
        return n;
    };
    const int first = untilTrial();
    play(cuts, 1, .5f, [](auto& ticks) { ticks[0].cut = true; });
    const int second = untilTrial();
    waitDoubles &= first >= 2 * 375 && first < 3 * 375 && second >= 4 * 375 && second < 5 * 375;

    return quietStays && leastFaithfulFirst && waitDoubles ? 0 : 1;
}
