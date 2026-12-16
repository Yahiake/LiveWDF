// Prepare Lite for a bucket-brigade device: BbdLite's structure from the circuit (LiteFitModulation.cpp), or the document's own Lite
// when it ships one (as a voice refits its own). Measured on Full and kept: the clock cut's map onto Full's clock net, which with the
// chips' exact model sets the delay time, and each chip's resting input. Fitted on renders of BbdLite::process: the sections' filter
// poles (log2 Hz), knob curves, compander and clip numbers. The loss is the voice's multi-resolution log spectra plus, on a
// delay, each repeat's level: the clock is modulated, so the repeats are not phase-stable and a waveform term would punish a right one.
#include "BbdLite.h"
#include "FactorySchematics.h"
#include "LiteFitCore.h"
#include "LitePool.h"
#include "format/Document.h"
#include "format/Json.h"

#include <cmath>
#include <map>
#include <numbers>
#include <numeric>
#include <optional>
#include <random>

namespace livewdf::litefit {
namespace {
using J = wdf::json::Value;
constexpr int rate = 48000, burstAt = 480, burst = 480;
constexpr size_t length = 32768, quiet = 4800, bursts = 7;
constexpr double step = 1e-3;
// the cases' Delay (the clock's pot), Regen (the loop's) and every other pot, -1 at the default: bursts for the delay time, the
// repeats' levels and tone at three Delay settings, two more Regen settings at a short delay and the others low and high; then
// the owner's take at default, trained on, and held out at default, a long delay and a high Regen
constexpr double settings[][3] = {{.1, -1, -1}, {.5, -1, -1}, {.9, -1, -1}, {.15, .5, -1}, {.15, .8, -1}, {.3, -1, .1}, {.3, -1, .9},
                                  {-1, -1, -1}, {.9, -1, -1}, {-1, .8, -1}};

// mixed()'s inverse: a biquad's lowpass, bandpass and highpass weights, log2 pole Hz and log Q, when its poles are a complex pair
std::optional<std::array<double, 5>> unmixed(const J& b) {
    const double alpha = (1 - b[4].asDouble()) / (1 + b[4].asDouble()), a0 = 1 + alpha, cw = -b[3].asDouble() * a0 / 2, sw = std::sqrt(1 - cw * cw);
    if (!(alpha > 0 && std::abs(cw) < 1))
        return {};
    const double b0 = b[0].asDouble() * a0, b1 = b[1].asDouble() * a0, b2 = b[2].asDouble() * a0;
    return std::array{(b0 + b1 + b2) / 2 / (1 - cw), (b0 - b2) / sw, (b0 + b2 - b1) / 2 / (1 + cw), std::log2(std::acos(cw) * rate / (2 * std::numbers::pi)),
                      std::log(sw / (2 * alpha))};
}

// the lag of the burst's strongest echo in y
int echo(const float* in, const float* y) {
    double best = 0;
    int lag = 0;
    for (int d = burst + 48; static_cast<size_t>(burstAt + d + burst) <= length; ++d)
        if (const double s = std::abs(std::inner_product(in + burstAt, in + burstAt + burst, y + burstAt + d, 0.)); s > best)
            best = s, lag = d;
    return lag;
}

// the energy of the dry burst and of each repeat that fits in the piece, at Full's lag
std::vector<double> repeats(const float* y, int lag) {
    std::vector<double> out;
    for (int k = 0; k < 4 && static_cast<size_t>(burstAt + k * lag + burst + 600) <= length; ++k)
        out.push_back(std::inner_product(y + burstAt + k * lag - 120, y + burstAt + k * lag + burst + 600, y + burstAt + k * lag - 120, 0.));
    return out;
}
}  // namespace

Result prepareDelayLite(const wdf::LiveWDFDocument& document, const wdf::ProfileSection& section, const std::vector<float>& take, int threads,
                        bool callTimers, const std::atomic<bool>& cancel, const std::function<void(const std::string&, double)>& report,
                        const std::function<void(const std::string&)>& say) {
    Result result;
    J base;
    std::string error;
    FactorySchematics::ensureInstalled();
    const auto text = !section.modelInline.empty() ? section.modelInline : section.modelFile.empty() ? std::string()
                    : FactorySchematics::folder().getChildFile("power-profiles").getChildFile(section.modelFile).loadFileAsString().toStdString();
    if (take.size() < 2 * length)
        return result.message = "the training signal is missing", result;
    if ((!J::parse(text, base, error) || base["kind"].asString() != "bbd-lite")
        && !J::parse(deriveBbdLite(document), base, error))
        return result.message = "no bucket-brigade chain in the circuit", result;

    // the user pots: the clock's (in the cut), the loop's (a knob in a section that ends anywhere but the output) and the rest
    wdf::LiveWDFDocument full = document;
    full.profileSections.clear();
    std::vector<std::string> lfo, pots, cutPots;
    std::vector<double> defaults;
    std::vector<size_t> cutColumns;
    for (const auto& part : base["lfo"]["parts"].arrVal)
        lfo.push_back(part.asString());
    for (const auto& part : full.components)
        if (const auto internal = part.properties.find("internal"); part.values.contains("pos") && (internal == part.properties.end() || internal->second != "true")) {
            if (std::ranges::find(lfo, part.id) != lfo.end())
                cutPots.push_back(part.id), cutColumns.push_back(pots.size());
            pots.push_back(part.id), defaults.push_back(part.values.at("pos"));
        }
    auto& steps = base["steps"].arrVal;
    // a section's output: the net the step after it moves the sum to
    const auto moved = [&](size_t s) {
        for (size_t t = s + 1; t < steps.size(); ++t)
            if (steps[t]["chip"].asInt(-1) < 0 && steps[t]["in"].asInt() == steps[s]["out"].asInt())
                return steps[t]["out"].asInt();
        return -1;
    };
    // the loop's knob: its section's output reaches a chip's input through the sections after it (a chorus's level knob does not)
    const auto feedsChip = [&](int net) {
        std::vector<int> todo{net}, seen;
        while (!todo.empty()) {
            const int at = todo.back();
            todo.pop_back();
            if (std::ranges::any_of(base["chips"].arrVal, [&](const J& chip) { return chip["in"].asInt() == at; }))
                return true;
            for (size_t s = 0; at >= 0 && std::ranges::find(seen, at) == seen.end() && s < steps.size(); ++s)
                if (steps[s]["chip"].asInt(-1) < 0 && steps[s]["in"].asInt() == at)
                    todo.push_back(moved(s));
            seen.push_back(at);
        }
        return false;
    };
    std::string loopKnob;
    for (size_t s = 0; s < steps.size(); ++s)
        for (const auto& layer : steps[s]["layers"].arrVal)
            if (layer["knob"].isString() && feedsChip(moved(s)))
                loopKnob = layer["knob"].asString();
    std::vector<float> noise(length), silence(length);
    std::minstd_rand random(1);
    for (int t = 0; t < burst; ++t)
        noise[static_cast<size_t>(burstAt + t)] = static_cast<float>(.25 * (2. * random() / std::minstd_rand::max() - 1) * (1 - std::cos(2 * std::numbers::pi * t / burst)));
    std::vector<std::vector<double>> knobs;
    for (size_t i = 0; i < bursts + 4; ++i) {
        const auto& at = settings[i <= bursts ? i : i - 1];
        knobs.push_back(defaults);
        for (size_t j = 0; j < pots.size(); ++j)
            if (const double v = at[std::ranges::find(cutColumns, j) != cutColumns.end() ? 0 : pots[j] == loopKnob ? 1 : 2]; v >= 0)
                knobs.back()[j] = v;
    }
    const size_t n = knobs.size(), trained = bursts + 1;
    const auto input = [&](size_t i) { return i < bursts ? noise.data() : take.data() + static_cast<size_t>(static_cast<double>(i - bursts + 2) / 10 * static_cast<double>(take.size() - length)); };
    const auto from = [&](size_t i) { return i < bursts ? 0 : static_cast<size_t>(leadIn); };

    // Full at every case and the cut's clock with it; on silence Full's clock net at the three Delay settings and each chip's input
    auto cut = full;
    std::erase_if(cut.components, [&](const auto& p) { return p.type != "in" && p.type != "out" && std::ranges::find(lfo, p.id) == lfo.end(); });
    std::vector<wdf::LiveWDFDocument> probes{probeAt(full, base["lfo"]["output"].asString()), probeAt(cut, base["lfo"]["output"].asString())};
    for (const auto& chip : base["chips"].arrVal)
        probes.push_back(probeAt(full, chip["part"].asString() + ":in"));
    const size_t chips = probes.size() - 2;
    std::vector<float> target(n * length), clocks(n * length), calibration((3 + chips) * quiet);
    std::vector<RenderJob> jobs, clockJobs, quietJobs;
    for (size_t i = 0; i < n; ++i) {
        jobs.push_back({&full, knobs[i], input(i), target.data() + i * length});
        // a tremolo's cut ends on Full's own control net: its clock is Full's, in phase with the target
        clockJobs.push_back({&probes[chips > 0 ? 1 : 0], {}, silence.data(), clocks.data() + i * length});
        for (const size_t j : cutColumns)
            clockJobs.back().row.push_back(knobs[i][j]);
    }
    for (size_t k = 0; k < 3 + chips; ++k)
        quietJobs.push_back({&probes[k < 3 ? 0 : k - 1], k < 3 ? knobs[k] : defaults, silence.data(), calibration.data() + k * quiet});
    report("rendering the delay", 0);
    if (!renderJobs(jobs, pots, length, threads, callTimers, cancel) || !renderJobs(clockJobs, cutPots, length, threads, callTimers, cancel)
        || !renderJobs(quietJobs, pots, quiet, threads, callTimers, cancel))
        return result.outcome = cancel ? Result::Outcome::cancelled : Result::Outcome::failed, result.message = "the delay did not render", result;
    // the cut's clock onto Full's net by least squares, Full = gain (cut - common); each chip's resting input where its feed ends
    double sc = 0, sf = 0, scc = 0, scf = 0;
    for (size_t k = 0; k < 3; ++k)
        for (size_t t = 0; t < quiet; ++t) {
            const double c = clocks[k * length + t], f = calibration[k * quiet + t];
            sc += c, sf += f, scc += c * c, scf += c * f;
        }
    const double samples = 3. * quiet, spread = scc - sc * sc / samples, gain = spread > 1e-12 * samples ? (scf - sc * sf / samples) / spread : 1.;
    base["clock_gain"] = gain;
    base["common_volts"] = (gain * sc - sf) / samples / gain;
    for (size_t s = 1; s < steps.size(); ++s)
        if (const int k = steps[s]["chip"].asInt(-1); k >= 0) {
            const float* v = calibration.data() + (3 + static_cast<size_t>(k)) * quiet;
            const double rest = std::accumulate(v, v + quiet, 0.) / quiet;
            base["chips"].arrVal[static_cast<size_t>(k)]["rest_input"] = rest;
            steps[s - 1]["layers"].arrVal.back()["gain"].arrVal[1] = rest;
        }
    // a tremolo's gain over its control, measured as the dynamics gain law is: Full with the oscillator gone and the control held at
    // volts across the cases' range, which grows by an eighth each side as their cut pots run .1 to .9, not 0 to 1
    for (auto& s : steps)
        for (auto& layer : s["layers"].arrVal)
            if (layer.objVal.contains("control_gain")) {
                std::vector<double> volts;
                for (const float c : clocks)
                    volts.push_back((c - base["common_volts"].asDouble()) * gain);
                std::ranges::sort(volts);
                const double span = volts[volts.size() - 1 - volts.size() / 200] - volts[volts.size() / 200], low = volts[volts.size() / 200] - span / 8;
                std::vector<std::string> gone;
                for (const auto& part : full.components)
                    if (std::ranges::find(lfo, part.id) != lfo.end() && part.type != "rail" && part.type != "gnd")
                        gone.push_back(part.id);
                const auto [part, pin] = pinOf(full, base["lfo"]["output"].asString());
                const auto law = gainLaw([&](double v) {
                    wdf::LiveWDFDocument held;
                    full.makeDynamicsLightDocument(gone, part, pin, v, "LIGHT_CONTROL", held, error);
                    return held;
                }, low, 1.25 * span, 9, threads, callTimers, cancel);
                if (law.empty())
                    return result.outcome = cancel ? Result::Outcome::cancelled : Result::Outcome::failed, result.message = "the gain law did not render", result;
                layer["lo"] = low, layer["hi"] = low + 1.25 * span, layer["control_gain"].arrVal.clear();
                for (const double db : law)
                    layer["control_gain"].arrVal.push_back(std::pow(10, db / 20) * document.outputFullScaleVolts() / (.02 / std::numbers::sqrt2));
            }

    // the fitted numbers, each by an offset: a log one scales the value, the others add to it; a biquad moves in its pole-pair form
    struct Free { size_t step, layer; std::string key; size_t item; bool log; };
    std::vector<Free> free;
    std::map<std::pair<size_t, size_t>, std::array<double, 5>> forms;
    for (size_t s = 0; s < steps.size(); ++s)
        for (size_t l = 0; l < steps[s]["layers"].arrVal.size(); ++l) {
            const auto& layer = steps[s]["layers"].arrVal[l];
            if (const auto form = layer["biquad"].isArray() ? unmixed(layer["biquad"]) : std::nullopt; form && std::exp2((*form)[3]) >= 100 && std::exp2((*form)[3]) < 20000)
                forms[{s, l}] = *form, free.push_back({s, l, "biquad", 3, false});
            const std::string table = layer["knob"].isString() ? "curve" : "control_gain";
            for (size_t i = 0; i < layer[table].arrVal.size(); ++i)
                free.push_back({s, l, table, i, true});
            if (layer["compander"].isObject())
                free.insert(free.end(), {{s, l, "k", 0, true}, {s, l, "e0", 0, true}, {s, l, "gamma", 0, false}});
            if (layer["clip"].isArray())
                free.push_back({s, l, "clip", 0, true});
        }
    const auto profile = [&](const Vec& x) {
        J p = base;
        auto moved = forms;
        for (size_t d = 0; d < free.size(); ++d) {
            const auto& f = free[d];
            auto& v = p["steps"].arrVal[f.step]["layers"].arrVal[f.layer][f.key];
            auto& number = f.key == "biquad" ? moved[{f.step, f.layer}][f.item] : (v.isArray() ? v.arrVal[f.item] : v).numVal;
            number = f.log ? number * std::exp(x[d]) : number + x[d];
        }
        for (const auto& [at, form] : moved)
            p["steps"].arrVal[at.first]["layers"].arrVal[at.second]["biquad"] = mixed(form.data());
        return p.serialize();
    };

    // the loss per case: mean squared dB of the spectra after the lead-in, plus of each repeat's level on a delay's bursts
    std::vector<Floors> floors(n);
    std::vector<std::vector<float>> targetDb(n);
    std::vector<std::vector<double>> fullRepeats(n);
    std::vector<int> lags(n);
    const bool trainRepeats = document.category != "Modulation" && !loopKnob.empty();
    for (size_t i = 0; i < n; ++i) {
        targetDb[i] = spectra(target.data() + i * length + from(i), static_cast<int>(length - from(i)), floors[i], true);
        if (trainRepeats && i < bursts && (lags[i] = echo(noise.data(), target.data() + i * length)) > 0)
            fullRepeats[i] = repeats(target.data() + i * length, lags[i]);
    }
    const wdf::Circuit circuit = full.toCircuit();
    const double fullScale = document.outputFullScaleVolts();
    const auto losses = [&](const std::vector<Vec>& points, size_t first, size_t end) {
        std::vector<std::string> profiles;
        for (const auto& x : points)
            profiles.push_back(profile(x));
        return casesLoss(threads, cancel, points.size(), first, end, [&](size_t point, size_t i) {
            BbdLite model;
            if (!model.load(profiles[point], circuit, rate))
                return 1e30;
            std::vector<std::atomic<float>> positions(pots.size());
            for (size_t j = 0; j < pots.size(); ++j)
                positions[j] = static_cast<float>(knobs[i][j]), model.bindKnob(pots[j], &positions[j]);
            std::vector<float> y(length);
            for (size_t t = 0; t < length; ++t)
                y[t] = static_cast<float>(model.process(input(i)[t], clocks[i * length + t]) / fullScale);
            double loss = spectralLoss(targetDb[i], y.data() + from(i), static_cast<int>(length - from(i)), floors[i]);
            const auto e = fullRepeats[i].empty() ? std::vector<double>() : repeats(y.data(), lags[i]);
            for (size_t k = 0; k < e.size(); ++k)
                loss += std::pow(10 * std::log10((e[k] + 1e-6 * fullRepeats[i][0]) / (fullRepeats[i][k] + 1e-6 * fullRepeats[i][0])), 2) / static_cast<double>(e.size());
            return std::isfinite(loss) ? loss / static_cast<double>(end - first) : 1e30;
        });
    };
    const Vec start(free.size(), 0.);
    const double startTrain = losses({start}, 0, trained)[0], startHeld = losses({start}, trained, n)[0];
    const int iterations = setting(Kind::delay).iterations;
    const Vec fitted = lbfgs(forwardDifferences([&](const std::vector<Vec>& points) { return losses(points, 0, trained); }, step), start, iterations,
                             [&](int it, double, int) { report("fitting the delay", (it + 1.) / iterations); });
    if (cancel)
        return result.outcome = Result::Outcome::cancelled, result;
    const double train = losses({fitted}, 0, trained)[0], held = losses({fitted}, trained, n)[0];
    if (say)
        say("delay fit: " + std::to_string(free.size()) + " numbers, " + std::to_string(trained) + " cases trained, " + std::to_string(n - trained) +
            " held out; clock gain " + std::to_string(gain) + "; mean squared dB " + std::to_string(startTrain) + " at the start, " + std::to_string(train) +
            " fitted; held out " + std::to_string(startHeld) + " -> " + std::to_string(held) + "; loop knob " + loopKnob);
    result.profileJson = profile(fitted);
    result.outcome = Result::Outcome::ok;
    report("done", 1);
    return result;
}

}  // namespace livewdf::litefit
