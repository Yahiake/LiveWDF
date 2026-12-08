#include "SuperSimplePowerAmp.h"
#include "lite_export.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <vector>

// A shipped Lite exported for the GP-50 plays through the C player in float within -84 dB of the desktop player.
int main() {
    std::ifstream file(LITE_PROFILE);
    std::stringstream json;
    json << file.rdbuf();
    constexpr double rate = 44100.;
    livewdf::SuperSimplePowerAmp desktop;
    const auto blob = livewdf::exportLite(json.str(), rate);
    alignas(8) static unsigned char memory[1 << 16];
    lite_player* device = blob.empty() || lite_player_size(blob.data(), blob.size()) > sizeof memory ? nullptr
        : lite_player_load(memory, blob.data(), blob.size());
    if (!desktop.load(json.str(), rate) || device == nullptr)
        return 1;
    desktop.setKnob(0, .7f);
    lite_player_set_knob(device, 0, .7f);
    std::vector<float> expected(64 * 689), played;
    for (size_t i = 0; i < expected.size(); ++i)
        expected[i] = .3f * std::exp(-3.f * static_cast<float>(i % 11025) / 11025.f)
            * std::sin(static_cast<float>(i) * (.01f + .002f * static_cast<float>(i / 11025)));
    played = expected;
    for (size_t at = 0; at < expected.size(); at += 64) {
        desktop.process(expected.data() + at, 64);
        lite_player_process(device, played.data() + at, 64);
    }
    double error = 0., power = 0.;
    for (size_t i = 0; i < expected.size(); ++i) {
        error += (played[i] - expected[i]) * (played[i] - expected[i]);
        power += expected[i] * expected[i];
    }
    std::printf("GP-50 Lite player vs desktop: %.1f dB\n", 10. * std::log10(error / power));
    return 10. * std::log10(error / power) < -84. ? 0 : 1;
}
