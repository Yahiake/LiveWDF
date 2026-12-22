// The voice Lite executor's two cross-module rules: MIDI into a module without a declared lag is delayed by the largest
// oscillator lag, and a summing input takes its source resistance from the wired output's declared rout. And the ladder
// form of the shared four-pole loop stays finite and bounded for any cutoff, feedback and level: the one-step solve with
// last sample's tanh gains must not blow up past self-oscillation or far past the input pair's range.
#include "../source/VoiceLiteFilters.h"

#include "../source/VoiceLite.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <random>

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

bool ladderBounded() {
    std::mt19937 rng(20261208);
    std::uniform_real_distribution<double> u(0., 1.);
    for (int trial = 0; trial < 200; ++trial) {
        livewdf::voicelite::filters::Tpt4 loop{true, 2, 1., 1., std::tan(std::numbers::pi * 2.5 / 48000.), {}, {}, 0.};
        const double g = std::tan(std::numbers::pi * 20. * std::pow(1080., u(rng)) / 48000.), k = 10. * u(rng);
        const double level = std::pow(10., 4. * u(rng) - 2.), f = 20. * std::pow(1000., u(rng));
        for (int n = 0; n < 96000; ++n) {
            const double y = loop.step(level * (2. * std::fmod(f * n / 48000., 1.) - 1.), g, k);
            if (!std::isfinite(y) || std::abs(y) > 4. * (1. + level)) {
                std::printf("trial %d g %g k %g level %g f %g: y %g at sample %d\n", trial, g, k, level, f, y, n);
                return false;
            }
        }
    }
    return true;
}

// The kit's bass drum: silent until its trigger, then a hit that an accent makes louder and that dies away.
bool drumRings(const char* path) {
    std::ifstream file(path);
    const std::string profile{std::istreambuf_iterator<char>(file), {}};
    double peaks[2]{};
    for (int accent = 0; accent < 2; ++accent) {
        livewdf::voicelite::Voice voice;
        if (!voice.load(profile, 48000.))
            return false;
        std::vector<float> trigger(48000), loud(48000);
        for (size_t n = 480; n < 576; ++n)
            trigger[n] = 5.f, loud[n] = 5.f * static_cast<float>(accent);
        const float* midi[7] = {nullptr, nullptr, trigger.data(), nullptr, nullptr, nullptr, loud.data()};
        std::vector<double> out(48000);
        voice.process(midi, out.data(), 48000);
        const auto top = [&](size_t from, size_t to) {
            const auto [low, high] = std::minmax_element(out.begin() + static_cast<std::ptrdiff_t>(from), out.begin() + static_cast<std::ptrdiff_t>(to));
            return *high - *low;
        };
        peaks[accent] = top(480, 9600);
        if (top(0, 480) > 1e-9 || peaks[accent] < .1 || top(43200, 48000) > .01 * peaks[accent])
            return false;
    }
    return peaks[1] > 1.5 * peaks[0];
}

bool squareEdgesKeepTheirShare() {
    const std::string profile = R"({"kind":"voice","fingerprint":"","tables":{},"out":"metal.out",
      "modules":[{"id":"metal","type":"square-bank","params":{"periods_s":[0.3],"weights":[1],"high":1,"low":-1},"knobs":{}}],"wires":[]})";
    livewdf::voicelite::Voice voice;
    if (!voice.load(profile, 8.))
        return false;
    const float* midi[7]{};
    std::array<double, 3> out{};
    voice.process(midi, out.data(), static_cast<int>(out.size()));
    return std::abs(out[0] - 1.) < 1e-12 && std::abs(out[1] + .6) < 1e-12 && std::abs(out[2] - .2) < 1e-12;
}

} // namespace

int main(int argc, char** argv) {
    if (!ladderBounded())
        return std::puts("ladder bounded contract failed"), 1;
    if (!drumRings(argv[1]))
        return std::puts("drum ring contract failed"), 1;
    if (!squareEdgesKeepTheirShare())
        return std::puts("square edge contract failed"), 1;
    for (int i = 2; i < argc; ++i) {
        std::ifstream file(argv[i]);
        const std::string json{std::istreambuf_iterator<char>(file), {}};
        livewdf::voicelite::Voice voice;
        std::array<double, 128> out{};
        const float* midi[7]{};
        if (!voice.load(json, 48000.) || (voice.process(midi, out.data(), static_cast<int>(out.size())),
                                         !std::ranges::all_of(out, [](double x) { return std::isfinite(x); })))
            return std::printf("factory drum profile failed: %s\n", argv[i]), 1;
    }
    const std::string profile = R"({"kind": "voice", "fingerprint": "test", "tables": {}, "out": "sum.out",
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
