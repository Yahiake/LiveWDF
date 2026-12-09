#include "LitePlayer.h"
#include "lite_export.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <vector>

// The control CPU's C player (embedded/lite_player.c) plays a device blob as lite_host's C++ player does: a drive,
// a preamp, a power amp, an EQ and a knob-FIR Lite, knobs moved while playing, within -100 dB.
int main() {
    using Device = livewdf::LitePlayer<float, livewdf::deviceLiteLimits>;
    int failures = 0;
    for (const char* name : {"klon-centaur", "engl-e530-lead-hi-gain-preamp", "marshall-jcm800-2203",
                             "soundcraft-series-600-mono-input", "dallas-rangemaster-treble-booster"}) {
        std::ifstream file(std::string(LITE_PROFILES) + "/" + name + ".json");
        std::stringstream json;
        json << file.rdbuf();
        const auto blob = livewdf::exportLite(json.str(), 44100.);
        alignas(8) static unsigned char cpp[1 << 16], c[1 << 16];
        const size_t bytes = blob.size() - sizeof(lite_player_blob_header);
        lite_player* port = blob.empty() || bytes > sizeof c ? nullptr : lite_player_load(c, blob.data(), blob.size());
        if (port == nullptr) {
            std::printf("%s: not loaded\n", name);
            ++failures;
            continue;
        }
        std::memcpy(cpp, blob.data() + sizeof(lite_player_blob_header), bytes);
        auto& reference = *reinterpret_cast<Device*>(cpp);
        reference.reset();
        lite_player_reset(port);
        std::vector<float> expected(64 * 689), played;
        for (size_t i = 0; i < expected.size(); ++i)
            expected[i] = .3f * std::exp(-3.f * static_cast<float>(i % 11025) / 11025.f)
                * std::sin(static_cast<float>(i) * (.01f + .002f * static_cast<float>(i / 11025)));
        played = expected;
        for (size_t at = 0; at < expected.size(); at += 64) {
            if (at % (64 * 100) == 0)
                for (int knob = 0; knob < reference.knobCount_; ++knob) {
                    const float position = static_cast<float>((at / 6400 * 7 + static_cast<size_t>(knob) * 3) % 11) / 10.f;
                    reference.setKnob(knob, position);
                    lite_player_set_knob(port, knob, position);
                }
            reference.process(expected.data() + at, 64);
            lite_player_process(port, played.data() + at, 64);
        }
        double error = 0., power = 0.;
        for (size_t i = 0; i < expected.size(); ++i) {
            error += (played[i] - expected[i]) * (played[i] - expected[i]);
            power += expected[i] * expected[i];
        }
        const double db = 10. * std::log10(error / power + 1e-30);
        std::printf("%s: C player vs C++ player %.1f dB\n", name, db);
        failures += db < -100. ? 0 : 1;
    }
    return failures;
}
