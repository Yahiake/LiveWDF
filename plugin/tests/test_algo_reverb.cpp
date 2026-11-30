#include "../source/AlgoReverb.h"

#include <cmath>
#include <iostream>
#include <vector>

// The tail falls 60 dB in the decay time it is set to, measured as twice the -5 to -35 dB fall of the
// backward-integrated energy, and never goes non-finite or subnormal on the way.
int main() {
    constexpr double rate = 48000.0;
    constexpr float decay = 2.0f;
    constexpr int frames = 6 * 48000, block = 256;
    livewdf::AlgoReverb reverb(rate, livewdf::ReverbTopology::hall());
    reverb.setControls({.decaySeconds = decay, .highDecayRatio = 1.0f, .lowCutHz = 10.0f, .highCutHz = 20000.0f});
    juce::AudioBuffer<float> audio(2, frames);
    audio.clear();
    audio.setSample(0, 0, 1.0f);
    audio.setSample(1, 0, 1.0f);
    for (int start = 0; start < frames; start += block)
        reverb.process(juce::dsp::AudioBlock<float>(audio).getSubBlock(static_cast<size_t>(start), block));

    std::vector<double> remaining(frames + 1, 0.0);
    for (int i = frames - 1; i >= 0; --i) {
        const float l = audio.getSample(0, i), r = audio.getSample(1, i);
        if (!std::isfinite(l) || !std::isfinite(r) || std::fpclassify(l) == FP_SUBNORMAL || std::fpclassify(r) == FP_SUBNORMAL) {
            std::cerr << "bad sample at " << i << '\n';
            return 1;
        }
        remaining[static_cast<size_t>(i)] = remaining[static_cast<size_t>(i) + 1] + double(l) * l + double(r) * r;
    }
    const auto fallsTo = [&](double db) {
        int i = 0;
        while (i < frames && 10.0 * std::log10(remaining[static_cast<size_t>(i)] / remaining[0]) > db)
            ++i;
        return i / rate;
    };
    const double measured = 2.0 * (fallsTo(-35.0) - fallsTo(-5.0));
    std::cout << "T60 " << measured << " s for " << decay << " s\n";
    return std::abs(measured - decay) <= 0.2 * decay ? 0 : 1;
}
