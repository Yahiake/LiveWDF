#include "../source/ChainSlots.h"

// Pipelined blocks are not measured, so the heavy chain must come back by retrying the audio thread.
int main() {
    livewdf::chain::LitePlan plan;
    const auto serialBlocks = [&](float share, int blocks, int spikeEvery = 0) {
        int serial = 0;
        for (int i = 0; i < blocks; ++i)
            if (!plan.helpers(0b101)) {
                plan.played(spikeEvery && i % spikeEvery == 0 ? .9f : share);
                ++serial;
            }
        return serial;
    };
    const bool fits = serialBlocks(.35f, 10000, 300) == 10000;
    const bool heavyMoves = serialBlocks(1.2f, 4000) <= 6;
    const bool comesBack = serialBlocks(.35f, 8000) >= 4000 && serialBlocks(.35f, 10000, 300) == 10000;
    return fits && heavyMoves && comesBack ? 0 : 1;
}
