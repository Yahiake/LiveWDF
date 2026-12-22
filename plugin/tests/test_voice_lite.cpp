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
        const float* midi[livewdf::voicelite::Voice::midiNames.size()] = {nullptr, nullptr, trigger.data(), nullptr, nullptr, nullptr, loud.data()};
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

// The TB-303 plays in tune, and a note slid to from an octave below lags by what the pitch loses on its 22 ms way up
// (100K into 0.22 uF): the integral of 2 - 2^(1 - exp(-t / 22 ms)) at 110 Hz, 2.85 cycles.
bool bassSlides(const char* path) {
    std::ifstream file(path);
    wdf::json::Value profile;
    std::string error;
    if (!wdf::json::Value::parse({std::istreambuf_iterator<char>(file), {}}, profile, error))
        return false;
    profile["out"] = wdf::json::Value("vco.wave");
    livewdf::voicelite::Voice voice;
    if (!voice.load(profile, 48000.))
        return false;
    constexpr size_t slideAt = 48000, total = 96000;
    std::vector<float> pitch(total, 2.75f), slide(total);
    for (size_t n = slideAt; n < total; ++n)
        pitch[n] = 3.75f, slide[n] = 6.f;
    const float* midi[livewdf::voicelite::Voice::midiNames.size()] = {pitch.data(), nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, slide.data()};
    std::vector<double> out(total);
    voice.process(midi, out.data(), static_cast<int>(total));
    const auto cycles = [&](size_t from, size_t to) {
        double first = 0., last = 0.;
        int count = -1;
        for (size_t n = from; n < to; ++n)
            if (out[n - 1] < 8. && out[n] >= 8.) {
                last = static_cast<double>(n) - (out[n] - 8.) / (out[n] - out[n - 1]);
                first = ++count == 0 ? last : first;
            }
        return std::pair{count / (last - first) * 48000., last};
    };
    const auto [low, before] = cycles(24000, slideAt);
    const auto [high, after] = cycles(72000, total);
    double played = 0.;
    for (size_t n = static_cast<size_t>(before) + 2; n <= static_cast<size_t>(after) + 1; ++n)
        played += out[n - 1] < 8. && out[n] >= 8.;
    const double lost = (static_cast<double>(slideAt) - before) / 48000. * low + (after - static_cast<double>(slideAt)) / 48000. * high - played;
    const double cents[] = {1200. * std::log2(low / 110.), 1200. * std::log2(high / 220.)};
    std::printf("TB-303: %.1f and %.1f cents, slide loses %.2f cycles\n", cents[0], cents[1], lost);
    return std::abs(cents[0]) < 5. && std::abs(cents[1]) < 5. && std::abs(lost - 2.85) < .1;
}

} // namespace

int main(int, char** argv) {
    if (!ladderBounded() || !drumRings(argv[1]) || !bassSlides(argv[2]))
        return 1;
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
    const float* midi[livewdf::voicelite::Voice::midiNames.size()] = {nullptr, gate.data(), nullptr, nullptr, nullptr, nullptr};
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
