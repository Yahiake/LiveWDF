// Prepare Lite for a synth voice: the numbers of the document's voice Lite refitted on Full renders of notes played through the
// plugin, its modules and wires kept. The loss is a multi-resolution log-spectrum distance (DDSP, Engel et al. 2020;
// research/voice-lite-fit.md): an oscillator runs free, so its phase never matches Full's and a waveform loss would punish a right
// timbre. Pitch is not fitted, spectral losses give no usable gradient for it (Turian and Henry 2020): the oscillator keeps its tuning.
#include "FactorySchematics.h"
#include "LiteFitCore.h"
#include "LitePool.h"
#include "VoiceLite.h"
#include "format/Document.h"
#include "format/MidiCv.h"

#include <juce_audio_basics/juce_audio_basics.h>
#include <juce_dsp/juce_dsp.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>

namespace livewdf::litefit {
namespace {
using wdf::json::Value;
constexpr int rate = 48000, length = 28800, noteOn = 960, block = 128, orders[] = {11, 9, 7};  // STFT sizes 2048, 512, 128, hop n/4
constexpr double step = 1e-3, floorRatio = 1e-6;  // the dB floor, 60 dB under the case's loudest Full bin

// the numbers the fit moves, each by an offset: a log one scales the value (an array as a whole), the others add to it
struct Free {
    const char *type, *name;
    bool log;
};
constexpr Free freeNumbers[] = {{"adsr", "attack_s", true}, {"adsr", "release_s", true}, {"adsr", "attack_target", false},
                                {"ladder4", "a", false},    {"ladder4", "gamma", false},    {"ladder4", "gin", true},
                                {"ladder4", "gout", true},  {"ladder4", "fh", true},        {"ladder4", "k", true}};

struct Note {
    int key;
    double velocity, gate;  // gate in seconds
    std::vector<double> knobs;
};

void move(Value& v, double offset, bool log) {
    if (v.type == wdf::json::Type::Array)
        for (auto& x : v.arrVal)
            move(x, offset, log);
    else if (v.type == wdf::json::Type::Number)
        v.numVal = log ? v.numVal * std::exp(offset) : v.numVal + offset;
}

using Floors = std::array<double, std::size(orders)>;
// dB of |X|^2 + floor per frame and bin at every resolution, one after the other; `measure` sets each floor under its loudest bin
std::vector<float> spectra(const float* x, Floors& floor, bool measure) {
    std::vector<float> out;
    for (size_t r = 0; r < floor.size(); ++r) {
        const int order = orders[r];
        const auto first = out.size();
        const int n = 1 << order;
        juce::dsp::FFT fft(order);
        juce::dsp::WindowingFunction<float> hann(static_cast<size_t>(n), juce::dsp::WindowingFunction<float>::hann, false);
        std::vector<float> frame(static_cast<size_t>(2 * n));
        for (int at = 0; at + n <= length; at += n / 4) {
            std::fill(std::copy_n(x + at, n, frame.begin()), frame.end(), 0.f);
            hann.multiplyWithWindowingTable(frame.data(), static_cast<size_t>(n));
            fft.performFrequencyOnlyForwardTransform(frame.data(), true);
            for (int k = 0; k <= n / 2; ++k)
                out.push_back(frame[static_cast<size_t>(k)] * frame[static_cast<size_t>(k)]);
        }
        if (measure)
            floor[r] = floorRatio * *std::max_element(out.begin() + static_cast<std::ptrdiff_t>(first), out.end()) + 1e-20;
        for (auto v = out.begin() + static_cast<std::ptrdiff_t>(first); v != out.end(); ++v)
            *v = static_cast<float>(10 * std::log10(*v + floor[r]));
    }
    return out;
}

// the Lite's output over the document's full scale, MIDI through the plugin's MidiCv as the bench's --voice-lite plays it
void play(voicelite::Voice& voice, wdf::MidiCv cv, const Note& note, const std::vector<std::string>& labels, double fullScale, float* out) {
    for (size_t j = 0; j < labels.size(); ++j)
        voice.setKnob(labels[j], note.knobs[j]);
    voice.reset();
    std::vector<double> volts(block);
    std::vector<float> velocity(block);
    const int noteOff = noteOn + static_cast<int>(note.gate * rate);
    for (int start = 0; start < length; start += block) {
        for (const auto [at, on] : {std::pair{noteOn, true}, std::pair{noteOff, false}})
            if (at >= start && at < start + block) {
                const std::uint8_t bytes[] = {static_cast<std::uint8_t>(on ? 0x90 : 0x80), static_cast<std::uint8_t>(note.key),
                                              static_cast<std::uint8_t>(std::lround(note.velocity * 127))};
                cv.play(at - start, bytes, 3);
            }
        cv.finish(block);
        const float* midi[6]{};
        for (const auto& port : cv.ports()) {
            midi[static_cast<size_t>(port.kind)] = port.buffer.data();
            if (port.kind == wdf::MidiCv::Kind::velocity)
                for (size_t n = 0; n < velocity.size(); ++n)
                    velocity[n] = port.buffer[n] / static_cast<float>(port.volts);
        }
        midi[static_cast<size_t>(wdf::MidiCv::Kind::velocity)] = velocity.data();
        voice.process(midi, volts.data(), block);
        for (int n = 0; n < block; ++n)
            out[start + n] = static_cast<float>(volts[static_cast<size_t>(n)] / fullScale);
    }
}
}  // namespace

Result prepareVoiceLite(const wdf::LiveWDFDocument& document, const wdf::ProfileSection& section, int threads, bool callTimers,
                        const std::atomic<bool>& cancel, const std::function<void(const std::string&, double)>& report,
                        const std::function<void(const std::string&)>& say) {
    const auto began = std::chrono::steady_clock::now();
    const auto log = [&](const std::string& line) { if (say) say(line); };
    Result result;
    FactorySchematics::ensureInstalled();
    Value shipped;
    std::string error;
    const auto text = !section.modelInline.empty() ? section.modelInline
                    : FactorySchematics::folder().getChildFile("power-profiles").getChildFile(section.modelFile).loadFileAsString().toStdString();
    if (!Value::parse(text, shipped, error) || shipped["kind"].asString() != "voice") {
        result.outcome = Result::Outcome::notCovered;
        result.message = "a voice refits the modules of its voice Lite, and this document has none";
        return result;
    }
    // the fitted numbers, the Lite's knobs and the document's parts that turn them
    std::vector<std::pair<size_t, const Free*>> numbers;
    std::vector<std::string> labels;
    for (size_t m = 0; m < shipped["modules"].arrVal.size(); ++m) {
        const auto& module = shipped["modules"].arrVal[m];
        for (const auto& free : freeNumbers)
            if (module["type"].asString() == free.type && module["params"].objVal.contains(free.name))
                numbers.emplace_back(m, &free);
        for (const auto& [name, label] : module["knobs"].objVal)
            if (std::ranges::find(labels, label.asString()) == labels.end())
                labels.push_back(label.asString());
    }
    wdf::LiveWDFDocument full = document;
    full.profileSections.clear();
    std::vector<std::string> ids;
    std::vector<size_t> columns;
    std::vector<double> defaults(labels.size(), .5);
    for (const auto& part : full.components)
        if (const auto label = part.properties.find("label"); part.values.contains("pos") && label != part.properties.end())
            if (const auto j = static_cast<size_t>(std::ranges::find(labels, label->second) - labels.begin()); j < labels.size())
                ids.push_back(part.id), columns.push_back(j), defaults[j] = part.values.at("pos");
    // training notes across the keyboard, knobs spread by an additive recurrence, some soft, some short; two held out at the defaults
    std::vector<Note> notes;
    constexpr double spread[] = {.41421356, .73205081, .23606798, .64575131, .31662479};
    for (int i = 0; i < 14; ++i) {
        Note note{36 + 12 * (i % 5), i % 3 == 2 ? .5 : 1., i % 4 == 3 ? .03 : .3, {}};
        for (size_t j = 0; j < labels.size(); ++j)
            note.knobs.push_back(.1 + .8 * std::fmod(.5 + i * spread[j % std::size(spread)], 1.));
        notes.push_back(note);
    }
    const size_t trained = notes.size();
    notes.push_back({55, .8, .3, defaults});
    notes.push_back({67, .8, .3, defaults});

    // Full: rendered through the plugin, or read back from LIVEWDF_LITE_POOL (fit experiments)
    std::vector<float> target(notes.size() * length), silence(length), lite(target.size());
    const char* cached = std::getenv("LIVEWDF_LITE_POOL");
    std::ifstream in(cached ? cached : "", std::ios::binary);
    if (!(cached && in.read(reinterpret_cast<char*>(target.data()), static_cast<std::streamsize>(target.size() * sizeof(float))))) {
        std::vector<juce::MidiBuffer> midi(notes.size());
        std::vector<RenderJob> jobs;
        for (size_t i = 0; i < notes.size(); ++i) {
            const auto velocity = static_cast<juce::uint8>(std::lround(notes[i].velocity * 127));
            midi[i].addEvent(juce::MidiMessage::noteOn(1, notes[i].key, velocity), noteOn);
            midi[i].addEvent(juce::MidiMessage::noteOff(1, notes[i].key), noteOn + static_cast<int>(notes[i].gate * rate));
            std::vector<double> row;
            for (const size_t j : columns)
                row.push_back(notes[i].knobs[j]);
            jobs.push_back({&full, row, silence.data(), target.data() + i * length, &midi[i]});
        }
        report("rendering the notes", 0);
        if (!renderJobs(jobs, ids, length, threads, callTimers, cancel)) {
            result.outcome = cancel ? Result::Outcome::cancelled : Result::Outcome::failed;
            result.message = "the voice did not render";
            return result;
        }
        if (cached)
            std::ofstream(cached, std::ios::binary).write(reinterpret_cast<const char*>(target.data()), static_cast<std::streamsize>(target.size() * sizeof(float)));
    }
    log("voice notes: " + std::to_string(notes.size()) + " in " + std::to_string(std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count()) + " s");
    std::vector<Floors> floors(notes.size());
    std::vector<std::vector<float>> targetDb(notes.size());
    for (size_t i = 0; i < notes.size(); ++i)
        targetDb[i] = spectra(target.data() + i * length, floors[i], true);

    const auto profile = [&](const Vec& x) {
        Value p = shipped;
        for (size_t d = 0; d < numbers.size(); ++d)
            move(p["modules"].arrVal[numbers[d].first]["params"][numbers[d].second->name], x[d], numbers[d].second->log);
        return p;
    };
    const wdf::MidiCv cv(document, document.toCircuit().src, rate);
    const double fullScale = document.outputFullScaleVolts();
    // mean squared dB difference over the notes [from, to) at every point; renders of the first point kept in `lite`
    const auto losses = [&](const std::vector<Vec>& points, size_t from, size_t to) {
        std::vector<Value> profiles;
        for (const auto& x : points)
            profiles.push_back(profile(x));
        const size_t count = to - from;
        std::vector<double> each(points.size() * count);
        parallel(threads, each.size(), &cancel, [&](size_t, size_t job) {
            const size_t i = from + job % count;
            voicelite::Voice voice;
            if (!voice.load(profiles[job / count], rate))
                return each[job] = 1e30, true;
            std::vector<float> own(length);
            float* out = job / count == 0 ? lite.data() + i * length : own.data();
            play(voice, cv, notes[i], labels, fullScale, out);
            const auto p = spectra(out, floors[i], false);
            double sum = 0;
            for (size_t b = 0; b < p.size(); ++b) {
                const double e = p[b] - targetDb[i][b];
                sum += e * e;
            }
            each[job] = std::isfinite(sum) ? sum / static_cast<double>(p.size() * count) : 1e30;
            return true;
        });
        Vec loss(points.size());
        for (size_t job = 0; job < each.size(); ++job)
            loss[job / count] += each[job];
        return loss;
    };
    const Objective objective = [&](const Vec& x, Vec& g) {
        std::vector<Vec> points{x};
        for (size_t d = 0; d < x.size(); ++d)
            (points.emplace_back(x))[d] += step;
        const Vec loss = losses(points, 0, trained);
        g.resize(x.size());
        for (size_t d = 0; d < x.size(); ++d)
            g[d] = loss[d + 1] < 1e30 ? (loss[d + 1] - loss[0]) / step : 0;
        return loss[0];
    };
    const Vec start(numbers.size(), 0.);
    const double startTrain = losses({start}, 0, trained)[0], startHeld = losses({start}, trained, notes.size())[0];
    const int iterations = setting(Kind::voice).iterations;
    const Vec fitted = lbfgs(objective, start, iterations, [&](int it, double, int) { report("fitting the voice", (it + 1.) / iterations); });
    if (cancel)
        return result.outcome = Result::Outcome::cancelled, result;
    const double train = losses({fitted}, 0, trained)[0], held = losses({fitted}, trained, notes.size())[0];
    if (cached)
        std::ofstream(std::string(cached) + "-lite.f32", std::ios::binary).write(reinterpret_cast<const char*>(lite.data()), static_cast<std::streamsize>(lite.size() * sizeof(float)));
    std::string moved;
    for (size_t d = 0; d < numbers.size(); ++d)
        moved += std::string(" ") + shipped["modules"].arrVal[numbers[d].first]["id"].asString() + "." + numbers[d].second->name + " " + std::to_string(fitted[d]);
    log("voice fit: rms dB of the spectra " + std::to_string(std::sqrt(startTrain)) + " at the start, " + std::to_string(std::sqrt(train)) +
        " fitted; held-out notes " + std::to_string(std::sqrt(startHeld)) + " -> " + std::to_string(std::sqrt(held)) + "; " +
        std::to_string(std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count()) + " s; offsets" + moved);
    result.profileJson = profile(fitted).serialize();
    result.outcome = Result::Outcome::ok;
    report("done", 1);
    return result;
}

}  // namespace livewdf::litefit
