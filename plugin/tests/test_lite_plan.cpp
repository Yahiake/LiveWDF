#include "../source/ChainSlots.h"

// `alone` is the chain's share of a block on the audio thread, `helpers` its busy sum on the helpers, which reads higher.
int main() {
    livewdf::chain::LitePlan plan;
    unsigned chain = 0b101;
    const auto serialBlocks = [&](float alone, float helpers, int blocks, int spikeEvery = 0, int spikeLength = 1, float spike = 3.f) {
        int serial = 0;
        for (int i = 0; i < blocks; ++i) {
            const bool onHelpers = plan.helpers(chain);
            plan.played(onHelpers ? helpers : spikeEvery && i % spikeEvery < spikeLength ? spike : alone, onHelpers, 128.f / 48000.f);
            serial += !onHelpers;
        }
        return serial;
    };
    const bool spikesStay = serialBlocks(.35f, .6f, 10000, 300) == 10000;
    // Late blocks move the chain 4 blocks past the warm-up, and once more on its one retry 2000 blocks later.
    const bool heavyMovesOnce = serialBlocks(1.2f, 1.f, 4000) == 24 && serialBlocks(1.2f, 1.f, 100000) == 0;
    chain = 0b111;
    const bool measuredBack = serialBlocks(1.2f, .4f, 30) < 30 && serialBlocks(.35f, .4f, 10000, 300) > 9900;
    chain = 0b11;
    const bool flapsOnce = serialBlocks(.8f, .3f, 20000) < 1000 && serialBlocks(.8f, .3f, 10000) == 0;
    // A chain whose table says it is over a block but which fits when played starts serial and stays so through a stretch.
    chain = 0b1001;
    const bool startsSerial = serialBlocks(.45f, .6f, 2000, 1000) == 2000;
    // Six blocks at 86 % or two late ones are a slow stretch of the chip, a second at 100 % a chain that does not fit.
    const bool stretchStays = serialBlocks(.45f, .6f, 4000, 500, 6, .86f) == 4000 && serialBlocks(.45f, .6f, 4000, 500, 2, 1.5f) == 4000
        && serialBlocks(1.f, .6f, 375) < 375;
    return spikesStay && heavyMovesOnce && measuredBack && flapsOnce && startsSerial && stretchStays ? 0 : 1;
}
