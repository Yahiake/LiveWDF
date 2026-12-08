// The voice Lite executor's two cross-module rules: MIDI into a module without a declared lag is delayed by the largest
// oscillator lag, and a summing input takes its source resistance from the wired output's declared rout.
#include "../source/VoiceLite.h"

#include <array>
#include <cmath>
#include <cstdio>

namespace {

// VoiceLiteUtil.h Mixer with every knob at 0.5 (unlabelled knobs) and no output curve
double mix(const std::array<double, 4>& in, const std::array<double, 4>& rs, double rm, double rload) {
    double num = 0., den = 1. / rload;
    for (size_t i = 0; i < 4; ++i) {
        const double ra = rs[i] + 25e3 * .5, rb = 25e3 * .5, rth = ra * rb / (ra + rb) + rm;
        num += .5 * in[i] * rb / (ra + rb) / rth;
        den += .5 / rth;
    }
    return num / den;
}

} // namespace

int main() {
    const char* profile = R"({"kind": "voice", "fingerprint": "test", "tables": {}, "out": "sum.out",
      "modules": [
        {"id": "osc", "type": "mixer", "lag": 3, "rout": {"out": 1000.0},
         "params": {"rs": [1, 1, 1, 1], "rm": [1, 1, 1, 1], "rload": 1e9}, "knobs": {}},
        {"id": "sum", "type": "mixer", "params": {"rs": [7, 500, 1, 1], "rm": [1000, 1000, 1000, 1000], "rload": 1e9}, "knobs": {}}],
      "wires": [{"from": "midi.gate", "to": "osc.in1"}, {"from": "osc.out", "to": "sum.in1"}, {"from": "midi.gate", "to": "sum.in2"}]})";
    livewdf::voicelite::Voice voice;
    if (!voice.load(profile, 48000.)) {
        std::puts("load failed");
        return 1;
    }
    std::array<float, 16> gate{};
    for (size_t i = 4; i < gate.size(); ++i)
        gate[i] = 5.f;
    const float* midi[6] = {nullptr, gate.data(), nullptr, nullptr, nullptr, nullptr};
    std::array<double, 16> out{};
    voice.process(midi, out.data(), 16);
    for (size_t n = 0; n < out.size(); ++n) {
        const double osc = mix({gate[n], 0., 0., 0.}, {1., 1., 1., 1.}, 1., 1e9);
        const double expected = mix({osc, n >= 3 ? gate[n - 3] : 0., 0., 0.}, {1000., 500., 1., 1.}, 1000., 1e9);
        if (std::abs(out[n] - expected) > 1e-12 * (1. + std::abs(expected))) {
            std::printf("sample %zu: %.17g, expected %.17g\n", n, out[n], expected);
            return 1;
        }
    }
    return 0;
}
