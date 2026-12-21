// Prepare Lite in the app: the section's kind found as fit-tools/autolite.py finds it, its pool rendered by processors of the
// app's own (tools/lite_pool/POOL-SPEC.md: device pools from the input, preamp pools to the preamp tap, power pools from the
// preamp output), then LiteFit's recipe for the kind.
#include "LitePool.h"

#include "LiteFitCore.h"

#include "ChainSlots.h"
#include "FactoryImpulseData.h"
#include "FactorySchematics.h"
#include "NumpyRandom.h"
#include "PluginProcessor.h"
#include "format/Document.h"
#include "format/PartLibrary.h"
#include "spice/Circuit.h"

#include <juce_audio_formats/juce_audio_formats.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <thread>

namespace livewdf::litefit {
namespace {

// The Lite's fixed shape by circuit (owner, 2026-12-10): a preamp, or an amp sheet's drive section, by its card's category (Amps / Clean, Pedals / Fuzz),
// a drive without one by whether an op-amp makes its gain, a preamp without one crunch
std::string category(const wdf::LiveWDFDocument& document, Kind kind) {
    const auto card = juce::String(document.category).toLowerCase();
    if (kind == Kind::preamp || (kind == Kind::drive && card.startsWith("amps /")))
        return card.contains("clean") ? "clean" : card.contains("high gain") ? "high gain" : "crunch";
    if (kind != Kind::drive)
        return kind == Kind::power ? "power" : kind == Kind::eq ? "eq" : "";
    for (const char* name : {"fuzz", "distortion", "overdrive"})
        if (card.contains(name))
            return name;
    return std::ranges::any_of(document.components, [](const auto& c) { return c.type == "opamp" || c.type == "idealopamp"; }) ? "overdrive" : "fuzz";
}
constexpr int piece = 32768, listLength = 16384, probe = leadIn + 48000, block = 128, poolPieces = 1600, dynamicsPieces = 256;
constexpr double shares[] = {.5, .2, .3}, cornerSpread = .08, defaultSpread = .12, levelLow[] = {.02, .15};
constexpr double levelDb = -40, noEffectDb = -100, silentDb = -100, quietDb = -60, poolShare = .15;
constexpr std::uint32_t knobSeed = 1, levelSeed = 2, startSeed = 3;

struct Control {
    std::string name;
    std::vector<std::string> members;
    double defaultValue = 0, effect = 0;
    bool isSwitch = false, level = false, power = false;
};

std::string property(const wdf::SchematicComponent& part, const char* key) {
    const auto found = part.properties.find(key);
    return found == part.properties.end() ? std::string() : found->second;
}

// gen_pool.py controls(doc): every player knob and switch, grouped by label, trimmers skipped
std::vector<Control> controls(const wdf::LiveWDFDocument& doc) {
    std::vector<Control> groups;
    for (const auto& part : doc.components) {
        const bool knob = part.values.contains("pos") && property(part, "internal") != "true";
        if (!knob && part.type != "switch_res")
            continue;
        const auto name = property(part, "label").empty() ? part.id : property(part, "label");
        auto group = std::ranges::find(groups, name, &Control::name);
        if (group == groups.end())
            group = groups.insert(groups.end(), {name, {}, knob ? part.values.at("pos") : std::stod(property(part, "select").empty() ? "0" : property(part, "select")), 0,
                                                 !knob, false, property(part, "powerAmp") == "1"});
        group->members.push_back(part.id);
    }
    return groups;
}
// experiment (keep-grown): LIVEWDF_LITE_POOL_FROM's kept pool, extended by the rows this generator adds past it
const Pool* olderPool = nullptr;
}  // namespace

// One processor rendering pieces of one section, each from its settled state at the piece's knobs.
struct PoolWorker {
    LiveWDFPluginProcessor processor{false};
    wdf::LiveWDFDocument doc;
    juce::AudioBuffer<float> wet{2, block};
    juce::MidiBuffer midi;
    bool callTimers = true;
    const wdf::LiveWDFDocument* loaded = nullptr;

    void set(const char* id, float value) {
        auto* p = processor.getAPVTS().getParameter(id);
        p->setValueNotifyingHost(p->convertTo0to1(value));
    }
    // Preview, every device on Full, the section's part of an amp alone (power_amp 0 preamp, 1 power amp, 2 both), unit levels
    bool load(const wdf::LiveWDFDocument& circuit, float section) {
        processor.ownAffineWorker_ = processor.fixedPlanScreen_ = true;
        processor.setNonRealtime(false);
        processor.timedFallback_ = false;
        set("power_amp", section);
        for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
            set(id, 0);
        set("export_4x", 0);
        set("accurate_export", 1);
        set("oversampling", 0);
        set("solve_quality", 1);
        processor.setPlayConfigDetails(2, 2, 48000, block);
        processor.prepareToPlay(48000, block);
        if (!processor.loadCircuitDocument(circuit))
            return false;
        set("input_trim", 0);
        set("output_master", 0);
        set("mix", 100);
        set("match_output", 1);
        set("chain_input", 0);
        doc = processor.getDocumentSnapshot();
        return settle(processor);
    }
    // the bench's waitForBenchmarkPlan: pump the capture and the worker until the plan is installed
    // an instrument has no input for Preview to compile against, so it plays the solver at once as the bench's instrument audit does
    bool settle(LiveWDFPluginProcessor& p) {
        p.dynamicsCircuit_ = false;  // the gain-reduction meter's calibration simulates a second engine per load
        if (p.dsp_.load() != LiveWDFPluginProcessor::Dsp::none || doc.instrument)
            return true;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        while (std::chrono::steady_clock::now() < deadline) {
            if (callTimers)
                p.timerCallback();
            if (p.pendingSettledTransfer_.load(std::memory_order_acquire)) {
                wet.setSize(2, block, false, false, true);
                wet.clear();
                p.processBlock(wet, midi);
            }
            if (p.previewPrepared_)
                return !p.loopSplit_ || settle(*p.slots_[chain::ampSlot]);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        return false;
    }
    bool render(const std::vector<std::string>& ids, const std::vector<double>& row, const float* in, float* out, int samples, const std::atomic<bool>& cancel,
                const juce::MidiBuffer* notes = nullptr) {
        auto piece = doc;  // from the loaded knobs, so a knob an earlier row set and this one leaves out (a dead one) is back at its default
        for (size_t k = 0; k < ids.size(); ++k)
            std::ranges::find(piece.components, ids[k], &wdf::SchematicComponent::id)->values["pos"] = row[k];
        if (!processor.loadCircuitDocument(piece) || !settle(processor))
            return false;
        for (int at = 0; at < samples && !cancel; at += block) {
            const int frames = std::min(block, samples - at);
            wet.setSize(2, frames, false, false, true);
            for (int c = 0; c < 2; ++c)
                wet.copyFrom(c, 0, in + at, frames);
            midi.clear();
            if (notes)
                midi.addEvents(*notes, at, frames, -at);
            processor.processBlock(wet, midi);
            std::copy_n(wet.getReadPointer(0), frames, out + at);
        }
        return !cancel;
    }
};

bool renderJobs(const std::vector<RenderJob>& jobs, const std::vector<std::string>& ids, int samples, int threads, bool callTimers,
                const std::atomic<bool>& cancel) {
    std::vector<std::unique_ptr<PoolWorker>> workers(static_cast<size_t>(threads));
    return parallel(threads, jobs.size(), &cancel, [&](size_t t, size_t i) {
        auto& worker = workers[t];
        if (!worker || worker->loaded != jobs[i].document) {
            (worker = std::make_unique<PoolWorker>())->callTimers = callTimers;
            if (!worker->load(*(worker->loaded = jobs[i].document), 2.f))
                return false;
        }
        return worker->render(ids, jobs[i].row, jobs[i].in, jobs[i].out, jobs[i].samples ? jobs[i].samples : samples, cancel, jobs[i].midi);
    });
}

wdf::LiveWDFDocument reload(const wdf::LiveWDFDocument& drawing) {
    wdf::LiveWDFDocument doc;
    std::string error;
    wdf::LiveWDFDocument::fromJson(drawing.toJson(), doc, error);
    return doc;
}

wdf::LiveWDFDocument probeAt(wdf::LiveWDFDocument doc, const std::pair<std::string, int>& pin) {
    const auto at = editor::pinAt(*std::ranges::find(doc.components, pin.first, &wdf::SchematicComponent::id), pin.second);
    auto& out = *std::ranges::find(doc.components, std::string("out"), &wdf::SchematicComponent::type);
    const auto frame = editor::pinFrame(std::string("out"))[0];
    out.visual = {static_cast<float>(at.x - frame.x), static_cast<float>(at.y - frame.y), 0, false};
    out.values = {{"fullScaleVolts", 1.}};
    out.properties.clear();
    return reload(doc);
}

std::pair<std::string, int> pinOf(const wdf::LiveWDFDocument& doc, const std::string& partPin) {
    const auto colon = partPin.find(':');
    const auto& part = *std::ranges::find(doc.components, partPin.substr(0, colon), &wdf::SchematicComponent::id);
    const auto& names = editor::partPins(part);
    return {part.id, static_cast<int>(std::ranges::find(names, partPin.substr(colon + 1)) - names.begin())};
}

wdf::LiveWDFDocument probeAt(const wdf::LiveWDFDocument& doc, const std::string& partPin) { return probeAt(doc, pinOf(doc, partPin)); }

bool renderPool(const wdf::LiveWDFDocument& document, Section section, const std::vector<float>& signal, int pieces, int threads, bool callTimers,
                const std::atomic<bool>& cancel, const std::function<void(double)>& done, PoolRender& result, std::string& error, const std::vector<ListPiece>& list,
                const std::vector<float>& take, const Setting& extra, bool targets) {
    wdf::LiveWDFDocument doc = document;
    doc.powerAmpProfile.clear();
    doc.profileSections.clear();
    auto all = controls(doc);
    FactorySchematics::ensureInstalled();
    const size_t n = static_cast<size_t>(pieces);
    const int renders = section == Section::power ? 2 : 1;
    std::atomic<size_t> finished{0};
    size_t jobs = static_cast<size_t>(renders) * ((targets ? n : 0) + 1 + 2 * all.size());
    std::vector<std::unique_ptr<PoolWorker>> workers(static_cast<size_t>(threads));
    // each worker takes the next piece until none is left; false if any failed or the fit was cancelled
    const auto onWorkers = [&](size_t count, const auto& job) {
        return parallel(threads, count, &cancel, [&](size_t t, size_t i) {
            const bool ok = job(workers[t], i);
            if (done)
                done(static_cast<double>(++finished) / static_cast<double>(jobs));
            return ok;
        });
    };
    const auto start = [&](float part) {
        return onWorkers(workers.size(), [&](auto& worker, size_t) {
            (worker = std::make_unique<PoolWorker>())->callTimers = callTimers;
            return worker->load(doc, part);
        });
    };
    // the knob schedule gen_pool writes holds six decimals, and the bench reads them back with JUCE
    const auto render = [&](const std::vector<std::vector<double>>& positions, const std::vector<float>& in, std::vector<float>& y, int samples) {
        std::vector<std::string> ids;
        std::vector<std::vector<double>> rows;
        for (const auto& values : positions) {
            rows.emplace_back();
            for (size_t j = 0; j < all.size(); ++j)
                for (const auto& member : all[j].members)
                    if (!all[j].isSwitch) {
                        char text[32];
                        std::snprintf(text, sizeof text, "%.6f", values[j]);
                        rows.back().push_back(juce::String(text).getDoubleValue());
                        if (rows.size() == 1)
                            ids.push_back(member);
                    }
        }
        y.assign(in.size(), 0.f);
        return onWorkers(rows.size(), [&](auto& worker, size_t i) {
            return worker->render(ids, rows[i], in.data() + i * static_cast<size_t>(samples), y.data() + i * static_cast<size_t>(samples), samples, cancel);
        });
    };
    if (!start(section == Section::preamp ? 0.f : 2.f)) {  // a power knob is probed through the whole amp
        error = cancel ? "" : "the circuit did not load";
        return false;
    }

    // gen_pool.py probe(): each knob at 0 and at 1 on the signal's loudest second, against the default, through the whole section
    std::vector<double> energy(signal.size() + 1);
    for (size_t i = 0; i < signal.size(); ++i)
        energy[i + 1] = energy[i] + static_cast<double>(signal[i]) * static_cast<double>(signal[i]);
    size_t loudest = 0;
    for (size_t i = 1; i + probe < energy.size(); ++i)
        if (energy[i + probe] - energy[i] > energy[loudest + probe] - energy[loudest])
            loudest = i;
    std::vector<double> defaults;
    std::vector<size_t> knobs;
    for (size_t j = 0; j < all.size(); ++j) {
        defaults.push_back(all[j].defaultValue);
        if (!all[j].isSwitch)
            knobs.push_back(j);
    }
    std::vector<std::vector<double>> probeRows{defaults};
    for (const auto j : knobs)
        for (const double v : {0., 1.})
            (probeRows.emplace_back(defaults))[j] = v;
    std::vector<float> probeIn, probeOut;
    for (size_t r = 0; r < probeRows.size(); ++r)
        probeIn.insert(probeIn.end(), signal.begin() + static_cast<std::ptrdiff_t>(loudest), signal.begin() + static_cast<std::ptrdiff_t>(loudest + probe));
    if (!render(probeRows, probeIn, probeOut, probe))
        return false;
    const auto db = [&](size_t row, const float* minus) {
        double sum = 0;
        for (int i = leadIn; i < probe; ++i) {
            const double v = static_cast<double>(probeOut[row * probe + static_cast<size_t>(i)]) - (minus ? static_cast<double>(minus[i]) : 0.);
            sum += v * v;
        }
        return 10 * std::log10(sum / (probe - leadIn) + 1e-30);
    };
    std::vector<std::string> dead;
    for (size_t k = 0; k < knobs.size(); ++k) {
        auto& c = all[knobs[k]];
        c.level = db(1 + 2 * k, nullptr) < db(0, nullptr) + levelDb;
        c.effect = std::max(db(1 + 2 * k, probeOut.data()), db(2 + 2 * k, probeOut.data())) - db(0, nullptr);
        if (c.effect < noEffectDb)
            dead.push_back(c.name);
    }
    std::erase_if(all, [&](const Control& c) { return !c.isSwitch && std::ranges::find(dead, c.name) != dead.end(); });
    for (const auto& name : dead)
        result.dead += (result.dead.empty() ? "" : ", ") + name;

    // gen_pool.py sample(): corners, around the default, anywhere; at most one level knob low
    const size_t k = all.size();
    const auto learns = [&](const Control& c) { return section == Section::device || section == Section::whole || c.power == (section == Section::power); };
    NumpyRandom rng(knobSeed), levelRng(levelSeed), startRng(startSeed);
    std::vector<int> kind(n);
    const double cdf[] = {shares[0], shares[0] + shares[1], shares[0] + shares[1] + shares[2]};
    for (auto& draw : kind) {
        const double u = rng.random();
        draw = static_cast<int>(std::ranges::count_if(cdf, [&](double c) { return c / cdf[2] <= u; }));
    }
    const auto draws = [&](auto&& draw) {
        std::vector<double> values(n * k);
        for (auto& v : values)
            v = draw();
        return values;
    };
    const auto cornerBits = draws([&] { return static_cast<double>(rng.integers(0, 2)); });
    const auto cornerJitter = draws([&] { return rng.normal(0, cornerSpread); });
    const auto aroundDefault = draws([&] { return rng.normal(0, defaultSpread); });
    const auto anywhere = draws([&] { return rng.uniform(0, 1); });
    std::vector<std::vector<double>> positions(n, std::vector<double>(k));
    const double logLow[] = {std::log(levelLow[0]), std::log(levelLow[1])};
    for (size_t i = 0; i < n; ++i) {
        std::vector<size_t> low;
        for (size_t j = 0; j < k; ++j) {
            const size_t at = i * k + j;
            const double v = kind[i] == 0 ? cornerBits[at] + cornerJitter[at] : kind[i] == 1 ? all[j].defaultValue + aroundDefault[at] : anywhere[at];
            positions[i][j] = std::clamp(v, 0., 1.);
            if (all[j].level && positions[i][j] < levelLow[1])
                low.push_back(j);
        }
        const auto keep = low.empty() ? k : low[static_cast<size_t>(levelRng.integers(0, std::ssize(low)))];
        for (const auto j : low)
            positions[i][j] = j == keep ? std::exp(levelRng.uniform(logLow[0], logLow[1]))
                : kind[i] == 0 ? 1 - std::abs(levelRng.normal(0, cornerSpread)) : levelRng.uniform(levelLow[1], 1);
        for (size_t j = 0; j < k; ++j)
            if (all[j].isSwitch)
                positions[i][j] = all[j].defaultValue;
    }
    std::vector<float> x;
    int length = piece;
    if (list.empty()) {
        result.starts.resize(n);
        x.reserve(n * piece);
        for (auto& at : result.starts) {
            at = startRng.integers(0, std::ssize(signal) - piece);
            x.insert(x.end(), signal.begin() + at, signal.begin() + at + piece);
        }
    } else {  // only the listed pieces, each from its own start in its own signal at its row of the knob table
        length = listLength;
        std::vector<std::vector<double>> listed;
        std::vector<size_t> turned;
        std::vector<double> rest, top;
        for (size_t j = 0; j < k; ++j) {
            rest.push_back(all[j].defaultValue);
            top.push_back(all[j].isSwitch ? all[j].defaultValue : 1);
            if (!all[j].isSwitch && learns(all[j]))
                turned.push_back(j);
        }
        const auto add = [&](const ListPiece& p, std::vector<double> row) {
            const auto& from = p.source ? take : signal;
            x.insert(x.end(), from.begin() + p.start, from.begin() + p.start + length);
            listed.push_back(std::move(row));
            result.starts.push_back(p.start);
        };
        for (const auto& p : list) {
            const auto& from = p.source ? take : signal;
            if (p.start < 0 || p.start + length > std::ssize(from) || p.row < -2 || p.row >= std::ssize(positions)) {
                error = "the training list does not fit its signals";
                return false;
            }
            add(p, p.row == -1 ? rest : p.row == -2 ? top : positions[static_cast<size_t>(p.row)]);
        }
        for (size_t c = 0; extra.corners && c < size_t{1} << turned.size(); ++c) {
            auto row = rest;
            for (size_t b = 0; b < turned.size(); ++b)
                row[turned[b]] = static_cast<double>(c >> b & 1);
            add(list[c % list.size()], row);
        }
        const auto ends = [&](auto at) {  // each knob alone at an end, then all of them there
            for (const size_t j : turned)
                for (int w = 0; w < extra.edges; ++w) {
                    auto row = rest;
                    row[j] = at(j, true);
                    add(list[static_cast<size_t>(w) % list.size()], row);
                }
            for (int w = 0; !turned.empty() && w < extra.edges; ++w) {
                auto row = rest;
                for (const size_t j : turned)
                    row[j] = at(j, false);
                add(list[static_cast<size_t>(w) % list.size()], row);
            }
        };
        ends([](size_t, bool) { return 1.; });
        for (size_t a = 0; extra.corners && a < turned.size(); ++a)
            for (size_t b = a + 1; b < turned.size(); ++b) {
                auto row = rest;
                row[turned[a]] = row[turned[b]] = 1;
                add(list[listed.size() % list.size()], row);
            }
        // last, so an older pool is a prefix; a level knob alone at rule 9's floor, at rest when all go low
        ends([&](size_t j, bool alone) { return !all[j].level ? 0. : alone ? levelLow[0] : rest[j]; });
        if (olderPool) {  // experiment (keep-grown): render only the rows past a kept pool, which must hold this list's first rows
            const size_t n0 = static_cast<size_t>(olderPool->pieces()), width = olderPool->knobs.size();
            for (size_t i = 0, c = 0; i < n0; ++i, c = 0)
                for (size_t j = 0; j < k; ++j)
                    if (learns(all[j]) && (i >= listed.size() || static_cast<float>(listed[i][j]) != olderPool->positions[i * width + c++] ||
                                           !std::equal(x.begin() + static_cast<std::ptrdiff_t>(i) * length, x.begin() + static_cast<std::ptrdiff_t>(i + 1) * length,
                                                       olderPool->input.begin() + static_cast<std::ptrdiff_t>(i) * length))) {
                        error = "the kept pool is not this list's first rows";
                        return false;
                    }
            listed.erase(listed.begin(), listed.begin() + static_cast<std::ptrdiff_t>(n0));
            x.erase(x.begin(), x.begin() + static_cast<std::ptrdiff_t>(n0) * length);
            result.starts.erase(result.starts.begin(), result.starts.begin() + static_cast<std::ptrdiff_t>(n0));
        }
        jobs = static_cast<size_t>(renders) * (listed.size() + 1 + 2 * all.size());
        positions = std::move(listed);
    }
    std::vector<float> y;
    if ((section == Section::power && !start(0.f)) || (targets && !render(positions, x, y, length)))
        return false;
    if (section == Section::power) {  // the preamp's output, from the input at the same knobs, into the power amp alone
        x = std::move(y);
        // gen_pool -nonsilent drops pieces the preamp leaves below -100 dB; a listed piece below -60 dB (a level knob down) teaches the
        // power amp nothing, and the rest take turns from 10 dB bands of their level, so the first pieces span quiet to loud playing
        const size_t L = static_cast<size_t>(length);
        std::vector<std::vector<size_t>> bands(7);  // six 10 dB bands down to -60 dB, then the extra rows
        for (size_t i = 0; i < positions.size(); ++i) {
            double sum = 0;
            for (size_t t = leadIn; t < L; ++t)
                sum += static_cast<double>(x[i * L + t]) * x[i * L + t];
            const double db = 10 * std::log10(sum / static_cast<double>(L - leadIn) + 1e-30);
            if (db >= (i < list.size() ? quietDb : silentDb))
                bands[i < list.size() ? std::min<size_t>(5, static_cast<size_t>(-std::min(db, 0.) / 10)) : 6].push_back(i);
        }
        std::vector<size_t> order;
        for (size_t r = 0; r < positions.size(); ++r)
            for (size_t b = 0; b < 6; ++b)
                if (r < bands[b].size())
                    order.push_back(bands[b][r]);
        order.insert(order.end(), bands[6].begin(), bands[6].end());
        const auto pick = [&]<typename T>(std::vector<T>& v, size_t width) {
            std::vector<T> kept;
            for (const size_t i : order)
                kept.insert(kept.end(), v.begin() + static_cast<std::ptrdiff_t>(i * width), v.begin() + static_cast<std::ptrdiff_t>((i + 1) * width));
            v = std::move(kept);
        };
        pick(x, L), pick(positions, 1), pick(result.starts, 1);
        if (!start(1.f) || !render(positions, x, y, length))
            return false;
    }
    if (!std::ranges::all_of(y, [](float v) { return std::isfinite(v); })) {
        error = "the circuit's output is not finite";
        return false;
    }
    // a preamp pool learns the knobs before the tap, a power pool the power amp's own (the rest stay in its pieces), a whole pool all
    std::vector<size_t> columns;
    for (size_t j = 0; j < k; ++j)
        if (learns(all[j])) {
            columns.push_back(j);
            result.pool.knobs.push_back({all[j].name, all[j].defaultValue, all[j].effect, all[j].level, all[j].isSwitch});
            result.members.push_back(all[j].members);
        }
    for (const auto& row : positions)
        for (const size_t j : columns)
            result.pool.positions.push_back(static_cast<float>(row[j]));
    result.pool.length = length;
    result.pool.input = std::move(x);
    result.pool.target = std::move(y);
    result.pool.fullScaleVolts = section == Section::device ? 0 : doc.outputFullScaleVolts();
    return true;
}

static std::string resource(std::string_view name) {
    for (int i = 0; i < FactoryImpulseData::namedResourceListSize; ++i)
        if (FactoryImpulseData::originalFilenames[i] == name) {
            int size = 0;
            const auto* data = FactoryImpulseData::getNamedResource(FactoryImpulseData::namedResourceList[i], size);
            return std::string(data, static_cast<size_t>(size));
        }
    return std::string();
}

static std::vector<float> flac(std::string_view name) {
    const auto data = resource(name);
    std::vector<float> samples;
    std::unique_ptr<juce::AudioFormatReader> reader(juce::FlacAudioFormat().createReaderFor(new juce::MemoryInputStream(data.data(), data.size(), false), true));
    if (reader && reader->sampleRate == 48000) {
        samples.resize(static_cast<size_t>(reader->lengthInSamples));
        float* channel = samples.data();
        reader->read(&channel, 1, 0, static_cast<int>(samples.size()));
    }
    return samples;
}

std::vector<ListPiece> bestPieces(Kind kind, int count) {
    static const char* name[] = {"drive", "eq", "preamp", "power", "dynamics", "modulation", "voice", "delay"};
    const char* file = std::getenv("LIVEWDF_LITE_LIST");
    std::string text = file ? juce::File(file).loadFileAsString().toStdString() : resource(std::string("lite-order-") + name[static_cast<int>(kind)] + ".txt");
    if (text.empty())  // a kind without its own order yet trains on the amp preamps' order
        text = resource("lite-order-preamp.txt");
    std::istringstream lines(text);
    std::vector<ListPiece> best;
    for (ListPiece p; std::ssize(best) < count && lines >> p.source >> p.start >> p.row;)
        best.push_back(p);
    return best;
}

bool renderAtKnobs(const wdf::LiveWDFDocument& document, const std::string& type, std::vector<ListPiece> list, std::vector<float> take,
                   bool callTimers, const std::atomic<bool>& cancel, Pool& pool) {
    static const std::map<std::string, std::pair<Kind, Section>> parts{{"drive", {Kind::drive, Section::device}}, {"eq", {Kind::eq, Section::device}},
        {"preamp", {Kind::preamp, Section::preamp}}, {"power-amp", {Kind::power, Section::power}}, {"amp", {Kind::preamp, Section::whole}}};
    const auto part = parts.find(type);
    if (part == parts.end())
        return false;
    if (list.empty())
        list = bestPieces(part->second.first, 8);
    for (auto& piece : list)
        piece.row = -1;
    PoolRender rendered;
    std::string error;
    const bool ok = renderPool(document, part->second.second, flac("nam-v3-training-signal.flac"), 1, 1, callTimers, cancel, {}, rendered, error, list,
                               take.empty() ? flac("livewdf-take-143950-di.flac") : take);
    pool = std::move(rendered.pool);
    return ok;
}

Result prepareLite(const wdf::LiveWDFDocument& document, const wdf::ProfileSection& section, int threads, const std::atomic<bool>& cancel,
                   const std::function<void(const Progress&)>& progress) {
    return prepareLite(document, section, threads, cancel, progress, false, {});
}

Result prepareLite(const wdf::LiveWDFDocument& document, const wdf::ProfileSection& section, int threads, const std::atomic<bool>& cancel,
                   const std::function<void(const Progress&)>& progress, bool callTimers, const std::function<void(const std::string&)>& log) {
    const auto began = std::chrono::steady_clock::now();
    const auto report = [&](const std::string& stage, double fraction) {
        const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
        if (progress)
            progress({stage, fraction, fraction > .01 ? seconds * (1 - fraction) / fraction : -1});
    };
    Result result;
    result.outcome = Result::Outcome::notCovered;
    // autolite.parts and device_type: a declared section's type; a whole device by its parts, else by its chain slot
    static const std::map<std::string, Kind> covered{{"drive", Kind::drive}, {"preamp", Kind::preamp}, {"power-amp", Kind::power}, {"dynamics", Kind::dynamics}, {"modulation", Kind::modulation}, {"bucket-brigade", Kind::delay}, {"eq", Kind::eq}};
    std::string type = section.type;
    if (type.empty()) {
        std::map<std::string, int> parts;
        bool lfo = false;
        for (const auto& c : document.components) {
            parts[c.type]++;
            const auto freq = c.values.find("freq");
            lfo = lfo || ((c.type == "src" || c.type == "isrc") && property(c, "mode") == "AC" && property(c, "powerAmp") != "1" &&
                          !(freq != c.values.end() && freq->second >= 45 && freq->second <= 65));
        }
        const auto any = [&](std::initializer_list<const char*> names) { return std::ranges::any_of(names, [&](const char* t) { return parts.contains(t); }); };
        type = parts.contains("bbd") ? "bucket-brigade" : any({"rmsdet", "dbx209"}) ? "dynamics" : lfo ? "modulation"
             : any({"vca", "that2180", "dbx200", "ne570", "ca3080", "photores", "triode", "pentode", "jfet", "mosfet", "bjt"}) ? ""
             : parts.contains("diode") ? "drive" : "eq";
        static const std::map<std::string, std::string> slotKind{{"compressor", "dynamics"}, {"gate", "dynamics"}, {"overdrive", "drive"},
            {"distortion", "drive"}, {"wah", "drive"}, {"eq", "eq"}, {"modulation", "modulation"}, {"delay", "delay"}, {"amp", "amp"}};
        for (const auto& slot : chain::circuitSlots)
            for (const auto& option : slot.options)
                if (type.empty() && option.name == document.name)
                    type = slotKind.at(slot.id);
    }
    static const std::map<std::string, std::string> notAutomatic{
        {"delay", "digital and tape delays have no Lite"},
        {"amp", "an amp is prepared per section, its preamp and its power amp"}};
    if (type == "voice")
        return prepareVoiceLite(document, section, threads, callTimers, cancel, [&](const std::string& stage, double f) { report(stage, f); }, log);
    if (type == "modulation" && (std::ranges::any_of(document.components, [](const auto& c) { return c.type == "bbd"; }) || tremolo(document)))
        type = "bucket-brigade";
    // a declared amp section is the whole amp, input to speaker, fitted as a preamp is at its own shape
    const bool whole = section.type == "amp";
    const auto kind = covered.find(whole ? "preamp" : type);
    if (kind == covered.end()) {
        result.message = notAutomatic.contains(type) ? notAutomatic.at(type) : "the parts do not say what kind of device this is";
        return result;
    }
    FactorySchematics::ensureInstalled();
    result.outcome = Result::Outcome::failed;
    wdf::LiveWDFDocument doc = document;
    for (auto& part : doc.components)  // the switch throws the section is fitted at
        if (const auto throwAt = section.when.find(property(part, "label")); part.type == "switch_res" && throwAt != section.when.end())
            part.properties["select"] = std::to_string(throwAt->second);

    if (kind->second == Kind::delay)
        return prepareDelayLite(doc, section, flac("livewdf-take-143950-di.flac"), threads, callTimers, cancel, report, log);
    std::vector<float> signal = flac("nam-v3-training-signal.flac"), take;
    if (signal.empty()) {
        result.message = "the training signal is missing";
        return result;
    }
    // dynamics and modulation keep their long random pieces: a detector or an LFO needs seconds of lead-in
    const std::string shape = whole ? "whole" : category(document, kind->second);
    const Setting plan = setting(kind->second, shape);
    const auto list = kind->second == Kind::dynamics || kind->second == Kind::modulation ? std::vector<ListPiece>{} : bestPieces(kind->second, plan.pool);
    if (std::ranges::any_of(list, &ListPiece::source))
        take = flac("livewdf-take-143950-di.flac");
    PoolRender rendered;
    const Section part = whole ? Section::whole : kind->second == Kind::power ? Section::power : kind->second == Kind::preamp ? Section::preamp : Section::device;
    // fit experiments: LIVEWDF_LITE_POOL=<file> renders the pool once into the file and reads it back on later runs
    const char* cached = std::getenv("LIVEWDF_LITE_POOL");
    Pool& pool = rendered.pool;
    const auto io = [&](auto& stream, auto&& raw) {
        int sizes[] = {static_cast<int>(pool.knobs.size()), pool.length, pool.pieces()};
        raw(sizes, sizeof sizes);
        pool.knobs.resize(static_cast<size_t>(sizes[0]));
        pool.length = sizes[1];
        for (auto& k : pool.knobs) {
            int n = static_cast<int>(k.name.size());
            raw(&n, sizeof n);
            k.name.resize(static_cast<size_t>(n));
            raw(k.name.data(), static_cast<size_t>(n));
            raw(&k.defaultValue, sizeof k.defaultValue); raw(&k.effect, sizeof k.effect); raw(&k.level, sizeof k.level); raw(&k.isSwitch, sizeof k.isSwitch);
        }
        raw(&pool.fullScaleVolts, sizeof pool.fullScaleVolts);
        for (auto* v : {&pool.positions, &pool.input, &pool.target}) {
            v->resize(static_cast<size_t>(sizes[2]) * (v == &pool.positions ? static_cast<size_t>(sizes[0]) : static_cast<size_t>(sizes[1])));
            raw(v->data(), v->size() * sizeof(float));
        }
        return stream.good();
    };
    const char* older = std::getenv("LIVEWDF_LITE_POOL_FROM");
    if (std::ifstream in(cached ? cached : "", std::ios::binary); cached && in && io(in, [&](void* p, size_t n) { in.read(static_cast<char*>(p), static_cast<std::streamsize>(n)); })) {
    } else if (std::ifstream from(older ? older : "", std::ios::binary); cached && older && from && part != Section::power) {  // the kept pool plus only the new rows
        io(from, [&](void* p, size_t n) { from.read(static_cast<char*>(p), static_cast<std::streamsize>(n)); });
        Pool kept = std::move(pool);
        PoolRender more;
        olderPool = &kept;
        const bool ok = renderPool(doc, part, signal, poolPieces, threads, callTimers, cancel, {}, more, result.message, list, take, plan);
        olderPool = nullptr;
        if (!ok || more.pool.knobs.size() != kept.knobs.size()) {
            result.message = "extending the kept pool: " + result.message;
            return result;
        }
        for (const auto v : {&Pool::input, &Pool::target, &Pool::positions})
            (kept.*v).insert((kept.*v).end(), (more.pool.*v).begin(), (more.pool.*v).end());
        pool = std::move(kept);
        std::ofstream out(cached, std::ios::binary);
        io(out, [&](void* p, size_t n) { out.write(static_cast<const char*>(p), static_cast<std::streamsize>(n)); });
        if (log)
            log("pool extended: " + std::to_string(more.pool.pieces()) + " new rows after " + older);
    } else if (!renderPool(doc, part, signal, kind->second == Kind::dynamics || kind->second == Kind::modulation ? dynamicsPieces : poolPieces, threads, callTimers, cancel, [&](double f) { report("rendering the pool", poolShare * f); }, rendered,
                           result.message, list, take, plan, kind->second != Kind::dynamics)) {
        result.outcome = cancel ? Result::Outcome::cancelled : Result::Outcome::failed;
        return result;
    } else if (cached) {
        std::ofstream out(cached, std::ios::binary);
        io(out, [&](void* p, size_t n) { out.write(static_cast<const char*>(p), static_cast<std::streamsize>(n)); });
    }
    for (auto& k : pool.knobs)  // each knob's pot taper from the document (not in the pool cache)
        for (const auto& c : controls(doc))
            for (const auto& part : doc.components)
                if (c.name == k.name && part.id == c.members.front() && (part.type == "pot" || part.type == "varres")) {
                    k.taper = static_cast<int>(wdf::potTaperNamed(property(part, "taper")));
                    k.taperMid = part.values.contains("taperMid") ? part.values.at("taperMid") : 0;
                }
    // the fold growth reads its pull on, rendered on every fit: the loudest pieces of the order past the list, and recordings outside the
    // eight scoring clips (fit experiments: LIVEWDF_LITE_FOLD=<raw 48 kHz floats>, the whole file in pieces), each at default knobs and
    // at every knob at 1
    if (!plan.start.empty()) {
        auto unseen = bestPieces(kind->second, 2 * plan.pool);
        unseen.erase(unseen.begin(), unseen.begin() + std::min(std::ssize(unseen), std::ssize(list)));
        const auto energy = [&](const ListPiece& p) { return std::inner_product(signal.begin() + p.start, signal.begin() + p.start + listLength, signal.begin() + p.start, 0.0); };
        std::ranges::sort(unseen, std::greater{}, energy);
        unseen.resize(std::min<size_t>(unseen.size(), 8));
        std::vector<float> recordings;
        juce::MemoryBlock data;
        if (const char* file = std::getenv("LIVEWDF_LITE_FOLD"); file && *file && juce::File(file).loadFileAsData(data))
            recordings.assign(static_cast<const float*>(data.getData()), static_cast<const float*>(data.getData()) + data.getSize() / sizeof(float));
        std::vector<ListPiece> fold;
        for (const int row : {-1, -2}) {
            for (const auto& p : unseen)
                fold.push_back({0, row, p.start});
            for (std::int64_t at = 0; at + listLength <= std::ssize(recordings); at += listLength)
                fold.push_back({1, row, at});
        }
        PoolRender held;
        if (!renderPool(doc, part, signal, 1, threads, callTimers, cancel, {}, held, result.message, fold, recordings, Setting{})) {
            result.outcome = cancel ? Result::Outcome::cancelled : Result::Outcome::failed;
            return result;
        }
        if (held.pool.knobs.size() != pool.knobs.size()) {
            result.message = "the fold's knobs are not the pool's";
            return result;
        }
        for (const auto v : {&Pool::input, &Pool::target, &Pool::positions})
            (pool.*v).insert((pool.*v).end(), (held.pool.*v).begin(), (held.pool.*v).end());
        pool.fold = held.pool.pieces();
    }
    signal = {};
    if (log)
        log("pool: " + std::to_string(rendered.pool.pieces()) + " pieces in " +
            std::to_string(std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count()) + " s, fold " + std::to_string(pool.fold) + ", no effect: " + rendered.dead);
    if (kind->second == Kind::modulation)
        return prepareModulationLite(doc, rendered.pool, threads, callTimers, cancel,
                                     [&](const std::string& stage, double f) { report(stage, poolShare + (1 - poolShare) * f); }, log);
    if (kind->second == Kind::dynamics)
        return prepareDynamicsLite(doc, section, rendered.pool, threads, callTimers, cancel,
                                   [&](const std::string& stage, double f) { report(stage, poolShare + (1 - poolShare) * f); }, log);
    // the start's type prior: never this device's own Lites (or their variants), so the start is what a user's own circuit gets
    std::vector<std::string> own{document.powerAmpProfile};
    for (const auto& s : document.profileSections)
        own.push_back(s.modelFile);
    for (auto& stem : own)
        if (stem = stem.substr(0, stem.rfind('.')); stem.ends_with("-preamp"))
            stem.resize(stem.size() - 7);
    for (const auto& file : FactorySchematics::folder().getChildFile("power-profiles").findChildFiles(juce::File::findFiles, false, "*.json"))
        if (const auto name = file.getFileName().toStdString(); name.ends_with("-preamp.json") == (part == Section::preamp) &&
            std::ranges::none_of(own, [&](const std::string& stem) { return !stem.empty() && (name.starts_with(stem + "-") || name.starts_with(stem + ".")); }))
            pool.priors.push_back(file.loadFileAsString().toStdString());
    rendered.pool.category = shape;
    return fit(kind->second, std::move(rendered.pool), threads, cancel,
               [&](const Progress& p) { report(p.stage, poolShare + (1 - poolShare) * p.fraction); }, log);
}

}
