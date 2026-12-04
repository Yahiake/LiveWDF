#include "../source/ChainSlots.h"

// `alone` is the chain's share of a block on the audio thread, `helpers` its busy sum on the helpers, which reads higher.
int main() {
    livewdf::chain::LitePlan plan;
    const auto serialBlocks = [&](float alone, float helpers, int blocks, int spikeEvery = 0) {
        int serial = 0;
        for (int i = 0; i < blocks; ++i) {
            const bool onHelpers = plan.helpers(0b101);
            plan.played(onHelpers ? helpers : spikeEvery && i % spikeEvery == 0 ? 3.f : alone, onHelpers, 16);
            serial += !onHelpers;
        }
        return serial;
    };
    const bool spikesStay = serialBlocks(.35f, .6f, 10000, 300) == 10000;
    const bool heavyMovesOnce = serialBlocks(1.2f, 1.f, 4000) == 22 && serialBlocks(1.2f, 1.f, 100000) == 0;
    const bool measuredBack = serialBlocks(.35f, .4f, 400) > 200 && serialBlocks(.35f, .6f, 10000, 300) == 10000;
    plan.helpers(0b111);
    const bool newChainSerial = serialBlocks(.35f, .6f, 1) == 1;
    return spikesStay && heavyMovesOnce && measuredBack && newChainSerial ? 0 : 1;
}
