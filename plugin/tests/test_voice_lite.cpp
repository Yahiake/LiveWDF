// The voice Lite executor's two cross-module rules: MIDI into a module without a declared lag is delayed by the largest
// oscillator lag, and a summing input takes its source resistance from the wired output's declared rout. And the ladder
// form of the shared four-pole loop stays finite and bounded for any cutoff, feedback and level: the one-step solve with
// last sample's tanh gains must not blow up past self-oscillation or far past the input pair's range.
#include "../source/VoiceLiteFilters.h"

#include "../source/VoiceLite.h"
#include "../source/VoiceLiteWhistle.h"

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

// A slid TB-303 note is still on its way up one time constant (100K into 0.22 uF) after the key: 0.63 octave of the one asked.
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
    constexpr size_t key = 4800, total = 9600;
    std::vector<float> pitch(total, 2.75f), slide(total, 6.f);
    std::fill(pitch.begin() + key, pitch.end(), 3.75f);
    std::array<const float*, livewdf::voicelite::Voice::midiNames.size()> midi{pitch.data()};
    midi.back() = slide.data();
    std::vector<double> out(total);
    voice.process(midi.data(), out.data(), static_cast<int>(total));
    double last = 0., octaves = 0., asked = 1.;
    for (size_t n = key; n < total && last < key + 1056.; ++n)
        if (out[n - 1] < 8. && out[n] >= 8.) {
            const double at = static_cast<double>(n) - (out[n] - 8.) / (out[n] - out[n - 1]);
            octaves = std::log2(48000. / (at - last) / 110.), asked = -std::expm1(-((at + last) / 2. - key) / 1056.);
            last = at;
        }
    std::printf("TB-303 slide: %.2f of %.2f octave\n", octaves, asked);
    return std::abs(octaves - asked) < .03;
}

// The MS-20's middle C: silent before the key, at pitch while it is held, gone after it.
bool semiModularPlays(const char* path) {
    std::ifstream file(path);
    livewdf::voicelite::Voice voice;
    if (!voice.load(std::string{std::istreambuf_iterator<char>(file), {}}, 48000.))
        return false;
    voice.setKnob("VCO MIXER VCO2 LEVEL", 0.);
    constexpr size_t key = 4800, up = 52800, total = 72000;
    std::vector<float> pitch(total, 3.54f), gate(total);
    std::fill(gate.begin() + key, gate.begin() + up, 5.f);
    const float* midi[livewdf::voicelite::Voice::midiNames.size()] = {pitch.data(), gate.data()};
    std::vector<double> out(total);
    voice.process(midi, out.data(), static_cast<int>(total));
    const auto top = [&](size_t from, size_t to) {
        const auto [low, high] = std::minmax_element(out.begin() + static_cast<std::ptrdiff_t>(from), out.begin() + static_cast<std::ptrdiff_t>(to));
        return *high - *low;
    };
    std::vector<double> resets;
    for (size_t n = key + 4800; n < up; ++n)
        if (out[n - 1] < 0. && out[n] >= 0.)
            resets.push_back(static_cast<double>(n) - out[n] / (out[n] - out[n - 1]));
    const double hz = resets.size() < 2 ? 0. : 48000. * static_cast<double>(resets.size() - 1) / (resets.back() - resets.front());
    std::printf("MS-20 middle C: %.2f Hz, %.4f V before, %.4f V held, %.4f V after\n", hz, top(0, key), top(up - 4800, up), top(total - 4800, total));
    return std::abs(1200. * std::log2(hz / 261.63)) < 5. && top(0, key) < 1e-3 && top(up - 4800, up) > .1 && top(total - 4800, total) < 1e-3;
}

// The MS-20's VCA opens at once on modern keys; on its own keys it waits as long wherever in a block the key falls.
bool keysAnswer(const char* path) {
    std::ifstream file(path);
    wdf::json::Value profile;
    std::string error;
    if (!wdf::json::Value::parse({std::istreambuf_iterator<char>(file), {}}, profile, error))
        return false;
    profile["out"] = wdf::json::Value("mod.gain");
    constexpr size_t total = 43200, window = 4800;
    constexpr std::pair<size_t, size_t> keys[] = {{4800, 4800}, {14407, 1}, {24000, 240}, {33613, 4800}}; // and the samples up before each
    std::vector<float> gate(total, 5.f);
    for (const auto [at, up] : keys)
        std::fill_n(gate.begin() + static_cast<std::ptrdiff_t>(at - up), up, 0.f);
    const float* midi[livewdf::voicelite::Voice::midiNames.size()] = {nullptr, gate.data()};
    std::array<std::array<size_t, 4>, 2> waits{};
    for (size_t modern = 0; modern < 2; ++modern) {
        livewdf::voicelite::Voice voice;
        if (!voice.load(profile, 48000.))
            return false;
        voice.setKnob("Keys", static_cast<double>(modern)), voice.setKnob("EG2 SUSTAIN LEVEL", 0.);
        std::vector<double> gain(total);
        voice.process(midi, gain.data(), static_cast<int>(total));
        for (size_t k = 0; k < 4; ++k)
            while (waits[modern][k] < window && gain[keys[k].first + waits[modern][k]] < 1e-7)
                ++waits[modern][k];
        const auto& w = waits[modern];
        std::printf("MS-20 %s keys: %zu samples from rest, %zu struck again, %zu after 5 ms up, %zu after 100 ms up\n", modern ? "modern" : "real", w[0], w[1], w[2], w[3]);
    }
    return std::ranges::max(waits[1]) < 48 && waits[0][0] > 480 && waits[0][0] < window && waits[0][0] == waits[0][3];
}

// Voices played side by side sound as each does alone.
bool lanesMatch(const char* path, double most) {
    using livewdf::voicelite::Voice;
    std::ifstream file(path);
    const std::string profile{std::istreambuf_iterator<char>(file), {}};
    const std::vector<float> gate(24000, 5.f), velocity(24000, .8f);
    std::array<std::vector<float>, 2> pitch;
    std::array<std::vector<double>, 2> together, alone;
    std::array<Voice, 2> chord, single;
    std::vector<Voice::Part> parts;
    for (size_t v = 0; v < 2; ++v) {
        if (!chord[v].load(profile, 48000.) || !single[v].load(profile, 48000.))
            return false;
        for (auto* voice : {&chord[v], &single[v]})
            voice->setKnob("Sawtooth", 1.), voice->setKnob("VCA mode", 1.);
        pitch[v].assign(24000, .25f * static_cast<float>(v)), together[v].resize(24000), alone[v].resize(24000);
        parts.push_back({&chord[v], {pitch[v].data(), gate.data(), nullptr, velocity.data()}, together[v].data(), nullptr, 0.});
        single[v].process(parts[v].midi.data(), alone[v].data(), 24000);
    }
    Voice::play(parts, 24000);
    double off = 0., level = 0.;
    for (size_t v = 0; v < 2; ++v)
        for (size_t n = 0; n < 24000; ++n)
            off += std::pow(together[v][n] - alone[v][n], 2.), level += std::pow(alone[v][n] - alone[v].back(), 2.);
    return level > 0. && off < most * level; // a compiler may fuse the two forms' multiplies differently
}

// Every throw of every SH-101 switch sounds, and no two throws of a switch sound the same.
bool switchesDiffer(const char* path) {
    std::ifstream file(path);
    const std::string profile{std::istreambuf_iterator<char>(file), {}};
    constexpr size_t total = 48000, apart = 12000, bound = 24000, up = 40000;
    // The first note is at the volts a voice starts from, so nothing glides; the second is detached, the third bound.
    std::vector<float> pitch(total), gate(total, 12.f);
    std::fill(pitch.begin() + apart, pitch.end(), 1.f);
    std::fill(pitch.begin() + bound, pitch.end(), .5f);
    std::fill(gate.begin() + apart - 1200, gate.begin() + apart, 0.f);
    std::fill(gate.begin() + up, gate.end(), 0.f);
    const float* midi[livewdf::voicelite::Voice::midiNames.size()] = {pitch.data(), gate.data()};
    constexpr std::pair<const char*, int> switches[] = {{"Waveform", 4}, {"Range", 4}, {"Pulse Width source", 3}, {"Sub Osc wave", 3},
        {"VCA", 2}, {"Trigger", 3}, {"Portamento mode", 3}, {"Transpose", 3}};
    for (const auto& [name, throws] : switches) {
        std::vector<std::vector<double>> takes;
        for (int at = 0; at < throws; ++at) {
            livewdf::voicelite::Voice voice;
            if (!voice.load(profile, 48000.))
                return false;
            for (const auto& [knob, value] : {std::pair{"VCO Mod", .4}, {"Pulse", .7}, {"Pulse Width", .5}, {"Sub Osc", .7}, {"Portamento", .5}, {"Sustain", .2}})
                voice.setKnob(knob, value);
            voice.setKnob(name, at / (throws - 1.));
            voice.process(midi, takes.emplace_back(total).data(), static_cast<int>(total));
            const auto difference = [&](const std::vector<double>& other) {
                double sum = 0.;
                for (size_t n = 0; n < total; ++n)
                    sum += std::pow(takes.back()[n] - other[n], 2.);
                return std::sqrt(sum / total);
            };
            if (difference(std::vector<double>(total)) < .1 || std::any_of(takes.begin(), takes.end() - 1, [&](const auto& take) { return difference(take) < .05; })) {
                std::printf("SH-101 %s position %d is silent or the same as another\n", name, at);
                return false;
            }
        }
    }
    return true;
}

// A filter whistles at its circuit's pitch, whatever the sample rate.
bool whistlesInTune() {
    wdf::json::Value block;
    std::string error;
    wdf::json::Value::parse(R"({"type": "ota4-fast", "params": {"hz": 1000, "vs": 6.5, "k_vs": 0.6, "k_limit": 2.5, "resKnots": [0, 1], "k": [0, 5]}})", block, error);
    block["params"]["whistle"] = livewdf::voicelite::fast::whistles(block);
    std::array<double, 2> hz{};
    for (const int at : {0, 1}) {
        const double rate = 48000. * (at + 1), in[] = {0., 2.}, knob[] = {1.};
        const auto filter = livewdf::voicelite::registry().at("ota4-fast").make();
        if (!filter->load(block, rate))
            return false;
        filter->setKnobs(knob);
        std::vector<double> rises;
        for (double n = 0., was = 0., now = 0.; n < rate; ++n, was = now)
            if (filter->step(in, knob, &now); n > rate / 2. && was < 0. && now >= 0.)
                rises.push_back(n - now / (now - was));
        hz[static_cast<size_t>(at)] = rises.size() < 2 ? 0. : rate * static_cast<double>(rises.size() - 1) / (rises.back() - rises.front());
    }
    std::printf("whistle: %.2f Hz at 48 kHz, %.2f Hz at 96 kHz\n", hz[0], hz[1]);
    return hz[0] > 0. && std::abs(1200. * std::log2(hz[0] / hz[1])) < 1.;
}

} // namespace

int main(int, char** argv) {
    if (!ladderBounded() || !whistlesInTune() || !drumRings(argv[1]) || !bassSlides(argv[2]) || !semiModularPlays(argv[3]) || !keysAnswer(argv[3]) || !switchesDiffer(argv[4]) || !lanesMatch(argv[5], 1e-20) || !lanesMatch(argv[6], 1e-8))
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
    const float* midi[livewdf::voicelite::Voice::midiNames.size()] = {nullptr, gate.data()};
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
