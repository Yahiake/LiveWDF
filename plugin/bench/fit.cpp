#include "Bench.h"

namespace {

bool reloadAtKnobs(livewdf::LiveWDFPluginProcessor& processor, wdf::LiveWDFDocument doc, const std::vector<std::string>& ids,
                   const std::vector<double>& row) {
    for (size_t k = 0; k < ids.size(); ++k) {
        const auto part = std::ranges::find(doc.components, ids[k], &wdf::SchematicComponent::id);
        if (part == doc.components.end())
            return false;
        part->values["pos"] = row[k];
    }
    return processor.loadCircuitDocument(doc);
}

// Calibration uses mono native float32 streams at 48 kHz. Keep the host's
// bypass as the digital reference, including the final short callback.
int renderCalibration(const juce::File& file, const char* inPath, const char* outPath,
                      bool livePreview, bool preampOnly, bool powerAmpOnly,
                      bool chainInput, bool chainOutput, bool powerAmpProfile,
                      const juce::String& cabinet, const juce::String& reverb, int channel,
                      const std::vector<std::pair<int, juce::File>>& slots, const std::string& order, const std::string& taps,
                      const std::vector<std::pair<std::string, float>>& settings,
                      const std::vector<std::tuple<long long, std::string, float>>& moves, long long resetEvery,
                      const std::vector<std::string>& knobIds, const std::vector<std::vector<double>>& knobRows,
                      int blockSize, const std::function<bool(long long)>& forcedFallback, bool forceAbort,
                      std::optional<livewdf::LiteAdapt::Layers> adapt, bool likeApp, bool paced, const wdf::Unit& unit) {
    std::ifstream source(inPath, std::ios::binary);
    std::ofstream dest(outPath, std::ios::binary);
    if (!source || !dest)
        return 1;

    livewdf::LiveWDFPluginProcessor processor;
    const auto set = [&](const char* id, float value) { setParameter(processor, id, value); };
    processor.adaptLayers_ = adapt.value_or(processor.adaptLayers_);
    processor.fixedPlanScreen_ = resetEvery > 0 || !likeApp;
    processor.setUnits(unit, unit);
    prepareCalibrationProcessor(processor, livePreview, preampOnly ? 0.f : powerAmpOnly ? 1.f : 2.f, powerAmpProfile, blockSize);
    if (!order.empty()) {
        livewdf::chain::Order places{};
        std::istringstream list(order);
        for (auto& unit : places)
            if (!(list >> unit) || (list.peek() == ',' && !list.ignore()))
                return 1;
        processor.setChainOrder(places);
    }
    // Every order place's output as its own float32 stream, for tools/chain_levels.py.
    std::map<int, std::ofstream> tapStreams;
    if (!taps.empty())
        processor.unitTap_ = [&](int place, const juce::AudioBuffer<float>& buffer) {
            auto& stream = tapStreams.try_emplace(place, taps + std::to_string(place) + ".f32", std::ios::binary).first->second;
            stream.write(reinterpret_cast<const char*>(buffer.getReadPointer(0)), buffer.getNumSamples() * static_cast<std::streamsize>(sizeof(float)));
        };
    if (!processor.loadCircuitFromFile(file)) {
        std::fprintf(stderr, "%s\n", processor.lastError().c_str());
        return 1;
    }
    for (const auto& [index, slotFile] : slots)
        if (!processor.slot(index).loadCircuitFromFile(slotFile))
            return 1;
    if (preampOnly && processor.getCurrentDocument().preampTap() == nullptr) {
        std::fprintf(stderr, "No preamp output in %s\n", file.getFileName().toRawUTF8());
        return 1;
    }
    if (cabinet.isNotEmpty()) {
        const juce::File user(juce::File::isAbsolutePath(cabinet) ? cabinet : juce::String());
        if (user.existsAsFile() ? !processor.loadOutputImpulse(false, user) : !processor.selectFactoryOutputImpulse(false, cabinet)) {
            std::fprintf(stderr, "Unknown factory cabinet %s\n", cabinet.toRawUTF8());
            return 1;
        }
        set("cab_enabled", 1);
    }
    if (reverb.isNotEmpty() && !processor.selectFactoryOutputImpulse(true, reverb))
        return 1;
    setCalibrationLevels(processor, chainInput, chainOutput);
    for (const auto& [id, value] : settings)
        set(id.c_str(), value);
    // Keep bypass calls from draining the wet processor's effect history.
    livewdf::LiveWDFPluginProcessor bypassProcessor;
    bypassProcessor.setPlayConfigDetails(2, 2, calibrationRate, blockSize);
    juce::MidiBuffer midi;
    juce::AudioBuffer<float> wet(2, blockSize), bypass(2, blockSize);
    std::vector<float> in(static_cast<size_t>(blockSize));
    std::optional<livewdf::LikeApp> ticking;
    if (likeApp && !ticking.emplace(processor, calibrationRate, paced).ok)
        return 1;
    // Install the worker's plan before the take instead of pacing it at real time, so its wall-clock arrival never decides what plays.
    if (livePreview && !waitForBenchmarkPlan(processor, wet, midi, true))
        return 1;
    for (const auto& [index, slotFile] : slots)
        if (livePreview && !waitForBenchmarkPlan(processor.slot(index), wet, midi, true))
            return 1;
    long long position = 0;
    auto generation = livewdf::LikeApp::generation(processor);
    const auto tickFrames = static_cast<long long>(calibrationRate / 10);
    const auto began = std::chrono::steady_clock::now();
    if (forcedFallback)
        processor.forcedFallback_ = [&](int s) { return forcedFallback(position - wet.getNumSamples() + s); };
    if (forceAbort)
        processor.forcedAbort_ = std::exchange(processor.forcedFallback_, [](int) { return false; });
    const auto settle = [&](long long piece) {
        // Only a cabinet or a slot keeps history outside the circuit, and re-preparing the output effects costs most of a reset.
        if (cabinet.isNotEmpty() || !slots.empty())
            processor.prepareToPlay(calibrationRate, blockSize);
        if (!knobIds.empty() && (piece >= std::ssize(knobRows) || knobRows[piece].size() != knobIds.size()))
            return false;
        if (!reloadAtKnobs(processor, processor.getDocumentSnapshot(), knobIds, knobIds.empty() ? std::vector<double>{} : knobRows[piece]))
            return false;
        for (const auto& [id, value] : settings)
            set(id.c_str(), value);
        return !livePreview || waitForBenchmarkPlan(processor, wet, midi, true);
    };
    const auto nextFrames = [&] { return resetEvery > 0 ? std::min<long long>(blockSize, resetEvery - position % resetEvery) : blockSize; };
    while (source.read(reinterpret_cast<char*>(in.data()), nextFrames() * static_cast<std::streamsize>(sizeof(float))) || source.gcount() > 0) {
        if (source.gcount() % sizeof(float) != 0) return 1;
        const auto frames = static_cast<int>(source.gcount() / sizeof(float));
        // Reloading builds the engines from their saved DC start, so each piece plays as if rendered alone.
        if (resetEvery > 0 && position % resetEvery == 0 && (position > 0 || !knobIds.empty()) && !settle(position / resetEvery))
            return 1;
        position += frames;
        wet.setSize(2, frames, false, false, true);
        for (int c = 0; c < 2; ++c) wet.copyFrom(c, 0, in.data(), frames);
        bypass.makeCopyOf(wet, true);
        bypassProcessor.processBlockBypassed(bypass, midi);
        if (!std::equal(in.data(), in.data() + frames, bypass.getReadPointer(0))) {
            std::fprintf(stderr, "1x host bypass differs from source\n");
            return 1;
        }
        for (const auto& [at, id, value] : moves)
            if (at >= position - frames && at < position) {
                set(id.c_str(), value);
                // Live, what follows a knob (an EQ Lite's derivation) lands within a few ticks; give it the ticks it has live.
                for (int wait = 0; livePreview && !likeApp && wait < 5; ++wait)
                    livewdf::LikeApp::tick(processor);
            }
        // The timer ticks at audio time and its jobs finish within the tick, so what it starts lands at the same block every run.
        if (livePreview && !likeApp && position / tickFrames != (position - frames) / tickFrames)
            livewdf::LikeApp::tick(processor);
        // --paced (with --like-app): blocks at the audio rate; a block over its period and each circuit swap go to stderr.
        const auto blockStart = std::chrono::steady_clock::now();
        processor.processBlock(wet, midi);
        if (paced) {
            const auto took = std::chrono::duration<double>(std::chrono::steady_clock::now() - blockStart).count();
            if (took > frames / calibrationRate)
                std::fprintf(stderr, "late %lld %.0f us\n", position - frames, took * 1e6);
            if (const auto now = livewdf::LikeApp::generation(processor); std::exchange(generation, now) != now)
                std::fprintf(stderr, "swap %lld\n", position - frames);
            std::this_thread::sleep_until(began + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(position / calibrationRate)));
        }
        if (ticking) {
            ticking->rendered = position;
            ticking->sync();
        }
        dest.write(reinterpret_cast<const char*>(wet.getReadPointer(channel)), frames * sizeof(float));
    }
    dest.close();
    long long capped = processor.cappedSamples();
    for (const auto& [index, slotFile] : slots)
        capped += processor.slot(index).cappedSamples();
    std::fprintf(stderr, "work cap: %lld samples\n", capped);
    if (forcedFallback) {
        const auto [aborts, rejects, recoveries, helperCuts, liteChain] = processor.engineWork();
        std::fprintf(stderr, "power amp profile covered %lld spans, aborted %lld samples, rejects %lld, recoveries %lld, helper cuts %lld, preamp Lite blocks %lld\n",
                     processor.profileFallbacks(), aborts, rejects, recoveries, helperCuts, liteChain);
    }
    if (!processor.lastError().empty() || processor.eqGyratorRatio() > 0.)
        std::fprintf(stderr, "%s EQ gyrator ratio %.3f\n", processor.lastError().c_str(), processor.eqGyratorRatio());
    return source.eof() && !source.bad() && dest ? 0 : 1;
}

// ==============================================================================
// --prepare-pool: a device's Lite training pool rendered in this process by tools/lite_pool/POOL-SPEC.md, the same
// files `gen_pool.py device` writes and piece for piece the same pool from the same seeds: its probe, knob draws and
// starts (NumpyRandom), each piece reloaded at its knobs as --reset-every with a knob schedule does, on N processors.

void writeNpy(const juce::File& file, const char* descr, const std::vector<size_t>& shape, const void* data, size_t bytes) {
    std::string dims;
    for (const auto n : shape)
        dims += std::to_string(n) + (shape.size() == 1 ? "," : dims.empty() ? ", " : "");
    std::string header = "{'descr': '" + std::string(descr) + "', 'fortran_order': False, 'shape': (" + dims + "), }";
    header.append(21 - std::to_string(shape[0]).size(), ' ');
    header.append(64 - (10 + header.size() + 1) % 64, ' ');
    header += '\n';
    std::ofstream stream(file.getFullPathName().toStdString(), std::ios::binary);
    const char length[2] = {static_cast<char>(header.size() & 0xff), static_cast<char>(header.size() >> 8)};
    stream.write("\x93NUMPY\x01\x00", 8).write(length, 2).write(header.data(), std::ssize(header));
    stream.write(static_cast<const char*>(data), static_cast<std::streamsize>(bytes));
}

std::string pythonFloat(double value) {
    char text[64];
    const std::string scientific(text, std::to_chars(text, text + sizeof text, value, std::chars_format::scientific).ptr);
    if (const int exponent = std::stoi(scientific.substr(scientific.find('e') + 1)); exponent < -4 || exponent >= 16)
        return scientific;
    const std::string fixed(text, std::to_chars(text, text + sizeof text, value, std::chars_format::fixed).ptr);
    return fixed.find('.') == std::string::npos ? fixed + ".0" : fixed;
}

int preparePool(const juce::File& file, const juce::File& out, int threads, int pieces, const juce::File& signalFile, const std::string& command) {
    const auto began = std::chrono::steady_clock::now();
    wdf::LiveWDFDocument doc;
    std::string error;
    if (!wdf::LiveWDFDocument::loadFromFile(file.getFullPathName().toStdString(), doc, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    auto stream = signalFile.createInputStream();
    std::unique_ptr<juce::AudioFormatReader> reader(stream ? juce::WavAudioFormat().createReaderFor(stream.release(), true) : nullptr);
    if (!reader || !out.createDirectory()) {
        std::fprintf(stderr, "cannot read %s or create %s\n", signalFile.getFullPathName().toRawUTF8(), out.getFullPathName().toRawUTF8());
        return 1;
    }
    std::vector<float> signal(static_cast<size_t>(reader->lengthInSamples));
    float* channel = signal.data();
    reader->read(&channel, 1, 0, static_cast<int>(signal.size()));
    livewdf::litefit::PoolRender pool;
    const std::atomic<bool> cancel{false};
    if (!livewdf::litefit::renderPool(doc, livewdf::litefit::Section::device, signal, pieces, threads, true, cancel, {}, pool, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    const size_t n = static_cast<size_t>(pool.pool.pieces()), k = pool.pool.knobs.size();
    const auto write = [&](const char* name, const std::vector<float>& samples) {
        out.getChildFile(name).replaceWithData(samples.data(), samples.size() * sizeof(float));
    };
    write("input.f32", pool.pool.input);
    write("target.f32", pool.pool.target);
    writeNpy(out.getChildFile("starts.npy"), "<i8", {n}, pool.starts.data(), n * sizeof(std::int64_t));
    writeNpy(out.getChildFile("positions.npy"), "<f4", {n, k}, pool.pool.positions.data(), pool.pool.positions.size() * sizeof(float));
    std::string json = "[";
    for (size_t j = 0; j < k; ++j) {
        const auto& c = pool.pool.knobs[j];
        json += std::string(j ? ",\n" : "\n") + " {\n  \"name\": \"" + c.name + "\",\n  \"members\": [";
        for (const auto& member : pool.members[j])
            json += std::string(&member == pool.members[j].data() ? "\n" : ",\n") + "   \"" + member + "\"";
        json += "\n  ],\n  \"default\": " + pythonFloat(c.defaultValue) + (c.isSwitch ? ",\n  \"switch\": true" : c.level ? ",\n  \"level\": true" : ",\n  \"level\": false") + "\n }";
    }
    out.getChildFile("controls.json").replaceWithText(json + "\n]");
    const auto timing = juce::String::formatted("Wall seconds on %d threads: %.1f\n", threads,
                                                std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count());
    out.getChildFile("README.txt").replaceWithText(juce::String::formatted("device pool of %s, %zu x %d samples. Rules: tools/lite_pool/POOL-SPEC.md.\n",
                                                                           file.getFullPathName().toRawUTF8(), n, pool.pool.length)
        + "Rendered in process by LiveWDF_PluginBench --prepare-pool (the pieces, knobs and starts of gen_pool.py device for the same seeds)\n"
        + "Command: " + command + "\nNo effect in this section: " + (pool.dead.empty() ? std::string("none") : pool.dead) + "\n"
        + "DC starts: the workers share this process's start cache, read and written under $HOME/.config/LiveWDF\n" + timing);
    std::printf("%s%s %zu pieces, %zu controls\n", timing.toRawUTF8(), out.getFullPathName().toRawUTF8(), n, k);
    return 0;
}

int prepare(const juce::File& file, int argc, char** argv) {
    int threads = 1, pieces = 1600;
    std::string only;  // --prepare-lite: this section alone
    wdf::Unit unit;
    auto signal = juce::File::getSpecialLocation(juce::File::userHomeDirectory).getChildFile("Documents/livewdf-power-profile-data/training-signals/T3K-sweep-v3.wav");
    std::string command = argv[0];
    for (int i = 1; i < argc; ++i)
        command += std::string(" ") + argv[i];
    for (int i = 4; i < argc; ++i) {
        const std::string flag(argv[i]);
        if (flag == "--threads" && i + 1 < argc) threads = std::max(1, std::stoi(argv[++i]));
        else if (flag == "--pieces" && i + 1 < argc) pieces = std::stoi(argv[++i]);
        else if (flag == "--signal" && i + 1 < argc) signal = juce::File(argv[++i]);
        else if (flag == "--section" && i + 1 < argc) only = argv[++i];
        else if (flag == "--unit" && i + 1 < argc) unit = wdf::Unit::parse(argv[++i]);
        else return 1;
    }
    if (std::string(argv[2]) == "--prepare-pool")
        return preparePool(file, juce::File(argv[3]), threads, pieces, signal, command);
    // every section of the document (the whole device when it declares none), each into its own file when there are several
    wdf::LiveWDFDocument doc;
    std::string error;
    if (!wdf::LiveWDFDocument::loadFromFile(file.getFullPathName().toStdString(), doc, error))
        return 1;
    doc = wdf::withUnit(doc, unit);
    auto sections = doc.sections();
    if (sections.empty())
        sections.emplace_back();
    std::erase_if(sections, [&](const auto& section) { return !only.empty() && section.id != only; });
    const juce::File out(argv[3]);
    int failed = 0;
    for (const auto& section : sections) {
        const std::atomic<bool> cancel{false};
        const auto result = livewdf::litefit::prepareLite(doc, section, threads, cancel, {}, true,
                                                          [](const std::string& line) { std::printf("%s\n", line.c_str()); });
        const auto target = sections.size() == 1 ? out : out.getSiblingFile(out.getFileNameWithoutExtension() + "-" + section.id + out.getFileExtension());
        std::printf("section %s (%s): %s%s, held-out mel %.2f %%\n", section.id.c_str(), section.type.c_str(),
                    result.outcome == livewdf::litefit::Result::Outcome::ok ? "fitted to " : "not fitted: ",
                    result.outcome == livewdf::litefit::Result::Outcome::ok ? target.getFullPathName().toRawUTF8() : result.message.c_str(), result.heldOutMel);
        failed |= result.outcome != livewdf::litefit::Result::Outcome::ok || !target.replaceWithText(result.profileJson);
    }
    return failed;
}

int calibrationRender(const juce::File& file, int argc, char** argv) {
    bool livePreview = false;
    bool preampOnly = false;
    bool powerAmpOnly = false;
    bool chainInput = false;
    bool chainOutput = false;
    bool powerAmpProfile = false;
    juce::String cabinet, reverb;
    int channel = 0;
    std::vector<std::pair<int, juce::File>> slots;
    std::string order, taps;
    std::vector<std::pair<std::string, float>> settings;
    std::vector<std::tuple<long long, std::string, float>> moves;
    long long resetEvery = 0;
    std::vector<std::string> knobIds;
    std::vector<std::vector<double>> knobRows;
    int blockSize = 128;
    std::function<bool(long long)> forcedFallback;
    bool forceAbort = false;
    std::optional<livewdf::LiteAdapt::Layers> adapt;
    bool likeApp = false, paced = false;
    wdf::Unit unit;
    bool calibrate = false;
    for (int i = 5; i < argc; ++i) {
        const std::string flag(argv[i]);
        if (flag == "--unit" && i + 1 < argc) unit = wdf::Unit::parse(argv[++i]);
        else if (flag == "--calibrate") calibrate = true;
        else if (flag == "--live-preview") livePreview = true;
        else if (flag == "--preamp-only") preampOnly = true;
        else if (flag == "--power-amp-only") powerAmpOnly = true;
        else if (flag == "--chain-input") chainInput = true;
        else if (flag == "--chain-output") chainOutput = true;
        else if (flag == "--power-profile" && i + 1 < argc) {
            const std::string value(argv[++i]);
            if (value == "on") powerAmpProfile = true;
            else if (value == "off") powerAmpProfile = false;
            else return 1;
        }
        else if (flag == "--cabinet" && i + 1 < argc) cabinet = argv[++i];
        else if (flag == "--reverb" && i + 1 < argc) reverb = argv[++i];
        else if (flag == "--channel" && i + 1 < argc) channel = std::clamp(std::stoi(argv[++i]), 0, 1);
        else if (flag == "--order" && i + 1 < argc) order = argv[++i];
        else if (flag == "--taps" && i + 1 < argc) taps = argv[++i];
        else if (flag == "--reset-every" && i + 1 < argc) resetEvery = std::stoll(argv[++i]);
        else if (flag == "--block" && i + 1 < argc) blockSize = std::stoi(argv[++i]);
        else if (flag == "--rate" && i + 1 < argc) calibrationRate = std::stod(argv[++i]);
        else if (flag == "--force-fallback" && i + 1 < argc) {
            long long period = 0, offset = 0;
            std::sscanf(argv[++i], "%lld,%lld", &period, &offset);
            forcedFallback = [period, offset](long long at) { return period > 0 && at >= offset && (at - offset) % period == 0; };
        }
        else if (flag == "--as-abort") forceAbort = true;
        else if (flag == "--no-adapt") adapt = livewdf::LiteAdapt::Layers::none;
        else if (flag == "--like-app") likeApp = true;
        else if (flag == "--paced") paced = true;
        else if (flag == "--adapt-all") adapt = livewdf::LiteAdapt::Layers::all;
        else if (flag == "--force-fallback-at" && i + 1 < argc) {
            std::set<long long> at;
            std::ifstream list(argv[++i]);
            for (long long n; list >> n;)
                at.insert(n);
            forcedFallback = [at](long long n) { return at.contains(n); };
        }
        else if (flag == "--knob-schedule" && i + 1 < argc) {
            juce::StringArray lines;
            juce::File::getCurrentWorkingDirectory().getChildFile(argv[++i]).readLines(lines);
            lines.removeEmptyStrings();
            if (lines.isEmpty()) return 1;
            for (const auto& id : juce::StringArray::fromTokens(lines[0], ",", ""))
                knobIds.push_back(id.trim().toStdString());
            for (int row = 1; row < lines.size(); ++row)
                for (auto& values = knobRows.emplace_back(); const auto& cell : juce::StringArray::fromTokens(lines[row], ",", ""))
                    values.push_back(cell.getDoubleValue());
        }
        else if (flag == "--set" && i + 2 < argc) {
            const std::string id = argv[++i];
            settings.emplace_back(id, std::stof(argv[++i]));
        }
        else if (flag == "--set-at" && i + 3 < argc) {
            const long long at = std::stoll(argv[++i]);
            const std::string id = argv[++i];
            moves.emplace_back(at, id, std::stof(argv[++i]));
        }
        else if (flag == "--slot" && i + 2 < argc) {
            const int index = std::stoi(argv[++i]);
            slots.emplace_back(index, juce::File(argv[++i]));
        }
        else return 1;
    }
    if (calibrate) {
        wdf::LiveWDFDocument doc;
        std::string error;
        if (!wdf::LiveWDFDocument::loadFromFile(file.getFullPathName().toStdString(), doc, error))
            return 1;
        const auto start = std::chrono::steady_clock::now();
        unit = wdf::calibrated(doc, unit, kSampleRate);
        std::printf("calibrated in %.2f s: %s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), unit.toJson().c_str());
        for (const auto& part : doc.components)
            if (const auto spec = part.properties.find("calibrate"); spec != part.properties.end())
                std::printf("  %s: %s reads %.3f V\n", part.id.c_str(), spec->second.c_str(),
                            wdf::testPointVolts(doc, unit, spec->second.substr(spec->second.find(" at ") + 4), kSampleRate));
    }
    return renderCalibration(file, argv[3], argv[4], livePreview,
                             preampOnly, powerAmpOnly, chainInput, chainOutput,
                             powerAmpProfile, cabinet, reverb, channel, slots, order, taps, settings, moves, resetEvery, knobIds, knobRows,
                             blockSize, forcedFallback, forceAbort, adapt, likeApp, paced, unit);
}

// --lite-score <profile.json> <pool>: a fitted Lite on the plugin's player against Full on every piece of a pool cached by
// LIVEWDF_LITE_POOL (fit-tools/lite_score.sh renders pieces the fit never saw), scored after the lead-in: the mean over pieces
// of the mel-band level error (40 bands, 2048-point frames, a band 60 dB under the piece's loudest counts at that floor) and the
// median of the waveform error-to-signal ratio, over the pieces Full plays above -100 dB (the pool's silence rule).
int liteScore(const juce::File&, int, char** argv) {
    std::ifstream in(argv[3], std::ios::binary);
    const auto raw = [&](void* p, size_t n) { in.read(static_cast<char*>(p), static_cast<std::streamsize>(n)); };
    int sizes[3] = {};
    raw(sizes, sizeof sizes);
    std::vector<std::string> names(static_cast<size_t>(std::clamp(sizes[0], 0, 64)));
    for (auto& name : names) {
        int n = 0;
        raw(&n, sizeof n);
        name.resize(static_cast<size_t>(std::clamp(n, 0, 256)));
        raw(name.data(), name.size());
        char skipped[2 * sizeof(double) + 2];  // default, effect, level, switch
        raw(skipped, sizeof skipped);
    }
    double volts = 0;
    raw(&volts, sizeof volts);
    const size_t K = names.size(), L = static_cast<size_t>(std::max(sizes[1], 0)), P = static_cast<size_t>(std::max(sizes[2], 0));
    std::vector<float> positions(P * K), input(P * L), target(P * L);
    for (auto* v : {&positions, &input, &target})
        raw(v->data(), v->size() * sizeof(float));
    constexpr int order = 11, n = 1 << order, hop = 512, bands = 40, leadIn = 8192;
    livewdf::SuperSimplePowerAmp lite;
    if (!in || L < leadIn + n || !lite.load(juce::File(argv[2]).loadFileAsString().toStdString())) {
        std::fprintf(stderr, "cannot read %s or play %s\n", argv[3], argv[2]);
        return 1;
    }
    if (volts > 0)
        lite.followFullScale(volts);
    juce::dsp::FFT fft(order);
    const auto mel = [](double hz) { return 2595 * std::log10(1 + hz / 700); };
    std::vector<int> band(n / 2, -1);
    for (int k = 0; k < n / 2; k++)
        if (const double hz = 48000.0 * k / n; hz >= 50 && hz < 16000)
            band[static_cast<size_t>(k)] = static_cast<int>(bands * (mel(hz) - mel(50)) / (mel(16000) - mel(50)));
    const auto spectrum = [&](const float* x, size_t frames) {
        std::vector<double> power(frames * bands);
        std::vector<float> buffer(2 * n);
        for (size_t f = 0; f < frames; f++) {
            for (int t = 0; t < n; t++)
                buffer[static_cast<size_t>(t)] = x[f * hop + static_cast<size_t>(t)] * static_cast<float>(.5 - .5 * std::cos(2 * juce::MathConstants<double>::pi * t / n));
            fft.performFrequencyOnlyForwardTransform(buffer.data());
            for (int k = 0; k < n / 2; k++)
                if (const int b = band[static_cast<size_t>(k)]; b >= 0)
                    power[f * bands + static_cast<size_t>(b)] += static_cast<double>(buffer[static_cast<size_t>(k)]) * buffer[static_cast<size_t>(k)];
        }
        return power;
    };
    // the ESR again after the one sign and integer lag (Full later by lag) that give the lowest median: an offset is not a miss
    constexpr int window = 128;
    double bandError = 0;
    std::vector<double> esr, playedEnergy, fullEnergy, cross;
    std::vector<float> out(L);
    for (size_t p = 0; p < P; p++) {
        lite.reset();
        for (size_t j = 0; j < K; j++)
            if (const int index = lite.knobIndex(names[j]); index >= 0)
                lite.setKnob(index, positions[p * K + j]);
        std::copy_n(input.data() + p * L, L, out.data());
        for (size_t at = 0; at < L; at += 128)
            lite.process(out.data() + at, static_cast<int>(std::min<size_t>(128, L - at)));
        const float *full = target.data() + p * L + leadIn, *played = out.data() + leadIn;
        double error = 0, energy = 0;
        for (size_t t = 0; t < L - leadIn; t++) {
            error += (static_cast<double>(played[t]) - full[t]) * (static_cast<double>(played[t]) - full[t]);
            energy += static_cast<double>(full[t]) * full[t];
        }
        if (energy < 1e-10 * static_cast<double>(L - leadIn))
            continue;
        esr.push_back(error / std::max(energy, 1e-20));
        double own = 0, edge = 0;
        for (size_t t = window; t < L - leadIn - window; t++) {
            own += static_cast<double>(played[t]) * played[t];
            edge += static_cast<double>(full[t]) * full[t];
        }
        playedEnergy.push_back(own);
        fullEnergy.push_back(std::max(edge, 1e-20));
        for (int lag = -window; lag <= window; lag++) {
            double sum = 0;
            for (size_t t = window; t < L - leadIn - window; t++)
                sum += static_cast<double>(full[t]) * played[static_cast<std::ptrdiff_t>(t) - lag];
            cross.push_back(sum);
        }
        const size_t frames = (L - leadIn - n) / hop + 1;
        const auto a = spectrum(full, frames), b = spectrum(played, frames);
        const double floor = *std::max_element(a.begin(), a.end()) * 1e-6 + 1e-30;
        double sum = 0;
        for (size_t i = 0; i < a.size(); i++)
            sum += std::fabs(10 * std::log10((b[i] + floor) / (a[i] + floor)));
        bandError += sum / static_cast<double>(a.size());
    }
    const size_t heard = esr.size(), lags = 2 * window + 1;
    double aligned = INFINITY, sign = 1;
    int lag = 0;
    std::vector<double> at(heard);
    for (size_t l = 0; l < lags; l++)
        for (const double s : {1.0, -1.0}) {
            for (size_t p = 0; p < heard; p++)
                at[p] = (playedEnergy[p] + fullEnergy[p] - 2 * s * cross[p * lags + l]) / fullEnergy[p];
            std::nth_element(at.begin(), at.begin() + static_cast<std::ptrdiff_t>(heard / 2), at.end());
            if (heard && at[heard / 2] < aligned)
                aligned = at[heard / 2], sign = s, lag = static_cast<int>(l) - window;
        }
    std::nth_element(esr.begin(), esr.begin() + static_cast<std::ptrdiff_t>(heard / 2), esr.end());
    std::printf("%zu of %zu pieces: mel-band error %.3f dB, median ESR %.4f, aligned ESR %.4f (sign %c, lag %d)\n", heard, P,
                bandError / static_cast<double>(std::max<size_t>(heard, 1)), heard ? esr[heard / 2] : 0.0, heard ? aligned : 0.0,
                sign < 0 ? '-' : '+', lag);
    return 0;
}

// Experiment (unit Lites): <outdir> gets the unit's Full on the training list and on two eval sets (held-out list pieces at their own knobs,
// the owner's take at -26 dBFS peak at the default knobs), the same eval sets of the Ideal unit, the shipped Lite as the player plays it on
// them, and per optimiser, pool size and slice the tuned Lite's output at each checkpoint; trace.csv the losses and seconds.
int unitTune(const juce::File& file, int argc, char** argv) {
    int threads = 1;
    std::string sectionId, rules = "norm,adam,adamlow,lbfgs", sizes = "32", litePath, assets = "plugin/assets/training";
    int slices = 2, heldFrom = 192, heldCount = 32, defaultCount = 16;
    wdf::Unit unit;
    std::vector<int> checkpoints{0, 10, 30, 100, 300, 1000};
    for (int i = 4; i < argc; ++i) {
        const std::string flag(argv[i]);
        if (flag == "--threads" && i + 1 < argc) threads = std::max(1, std::stoi(argv[++i]));
        else if (flag == "--section" && i + 1 < argc) sectionId = argv[++i];
        else if (flag == "--lite" && i + 1 < argc) litePath = argv[++i];
        else if (flag == "--unit" && i + 1 < argc) unit = wdf::Unit::parse(argv[++i]);
        else if (flag == "--rules" && i + 1 < argc) rules = argv[++i];
        else if (flag == "--sizes" && i + 1 < argc) sizes = argv[++i];
        else if (flag == "--slices" && i + 1 < argc) slices = std::stoi(argv[++i]);
        else if (flag == "--assets" && i + 1 < argc) assets = argv[++i];
        else if (flag == "--steps" && i + 1 < argc) {
            checkpoints.clear();
            std::istringstream list(argv[++i]);
            for (std::string item; std::getline(list, item, ',');)
                checkpoints.push_back(std::stoi(item));
        } else return 1;
    }
    const auto split = [](const std::string& text) {
        std::vector<std::string> out;
        std::istringstream list(text);
        for (std::string item; std::getline(list, item, ',');)
            out.push_back(item);
        return out;
    };
    wdf::LiveWDFDocument drawn;
    std::string error;
    if (!wdf::LiveWDFDocument::loadFromFile(file.getFullPathName().toStdString(), drawn, error))
        return std::fprintf(stderr, "%s\n", error.c_str()), 1;
    auto sections = drawn.sections();
    const auto section = std::ranges::find(sections, sectionId, &wdf::ProfileSection::id);
    if (section == sections.end())
        return std::fprintf(stderr, "no section %s\n", sectionId.c_str()), 1;
    for (auto& part : drawn.components)
        if (const auto throwAt = section->when.find(part.properties.contains("label") ? part.properties.at("label") : ""); part.type == "switch_res" && throwAt != section->when.end())
            part.properties["select"] = std::to_string(throwAt->second);
    using livewdf::litefit::Kind;
    using livewdf::litefit::Section;
    const Kind kind = section->type == "power-amp" ? Kind::power : section->type == "preamp" ? Kind::preamp : Kind::drive;
    const Section part = kind == Kind::power ? Section::power : kind == Kind::preamp ? Section::preamp : Section::device;
    const std::string shipped = juce::File(litePath).loadFileAsString().toStdString();
    const auto flac = [&](const char* name) {
        std::vector<float> samples;
        std::unique_ptr<juce::AudioFormatReader> reader(juce::FlacAudioFormat().createReaderFor(juce::File(assets).getChildFile(name).createInputStream().release(), true));
        if (reader) {
            samples.resize(static_cast<size_t>(reader->lengthInSamples));
            float* channel = samples.data();
            reader->read(&channel, 1, 0, static_cast<int>(samples.size()));
        }
        return samples;
    };
    const auto signal = flac("nam-v3-training-signal.flac"), take = flac("livewdf-take-143950-di.flac");
    auto quiet = take;  // the take at -26 dBFS peak
    const float peak = std::ranges::max(take, {}, [](float v) { return std::fabs(v); });
    for (auto& v : quiet)
        v *= std::pow(10.f, -26.f / 20) / std::fabs(peak);
    int largest = 0;
    for (const auto& n : split(sizes))
        largest = std::max(largest, std::stoi(n));
    const auto best = livewdf::litefit::bestPieces(kind, std::max(heldFrom + heldCount, largest * slices));
    const std::vector<livewdf::litefit::ListPiece> trainList(best.begin(), best.begin() + largest * slices),
        heldList(best.begin() + heldFrom, best.begin() + heldFrom + heldCount);
    std::vector<livewdf::litefit::ListPiece> defaultList;
    for (int i = 0; i < defaultCount; i++) {  // evenly over the take, each the loudest of its stretch
        const std::int64_t span = (static_cast<std::int64_t>(quiet.size()) - 16384) / defaultCount;
        std::int64_t at = i * span, top = at;
        double loudest = -1;
        for (std::int64_t s = at; s + 16384 <= at + span + 16384 && s + 16384 <= std::ssize(quiet); s += 4800) {
            double e = 0;
            for (std::int64_t t = s + 8192; t < s + 16384; t++)
                e += quiet[static_cast<size_t>(t)] * quiet[static_cast<size_t>(t)];
            if (e > loudest)
                loudest = e, top = s;
        }
        defaultList.push_back({1, -1, top});
    }
    const juce::File out(argv[3]);
    out.createDirectory();
    const std::atomic<bool> cancel{false};
    const auto render = [&](const wdf::LiveWDFDocument& doc, const std::vector<livewdf::litefit::ListPiece>& list, const std::vector<float>& from,
                            const char* name) {
        livewdf::litefit::PoolRender pool;
        const auto began = std::chrono::steady_clock::now();
        if (!livewdf::litefit::renderPool(doc, part, signal, 1600, threads, true, cancel, {}, pool, error, list, from))
            std::fprintf(stderr, "%s: %s\n", name, error.c_str()), std::exit(1);
        std::printf("render %s: %d pieces in %.2f s on %d threads\n", name, pool.pool.pieces(),
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count(), threads);
        return pool;
    };
    const auto docU = wdf::withUnit(drawn, unit);
    auto train = render(docU, trainList, take, "train");
    std::vector<std::pair<std::string, livewdf::litefit::PoolRender>> evals;
    evals.emplace_back("held", render(docU, heldList, take, "held"));
    evals.emplace_back("default", render(docU, defaultList, quiet, "default"));
    if (!unit.ideal()) {
        evals.emplace_back("held-ideal", render(drawn, heldList, take, "held-ideal"));
        evals.emplace_back("default-ideal", render(drawn, defaultList, quiet, "default-ideal"));
    }
    const auto scoredHalf = [](const std::vector<float>& v, int length) {
        std::vector<float> half;
        for (size_t at = 0; at < v.size(); at += static_cast<size_t>(length))
            half.insert(half.end(), v.begin() + static_cast<std::ptrdiff_t>(at + static_cast<size_t>(length / 2)), v.begin() + static_cast<std::ptrdiff_t>(at + static_cast<size_t>(length)));
        return half;
    };
    const auto write = [&](const std::string& name, const std::vector<float>& v) {
        out.getChildFile(name).replaceWithData(v.data(), v.size() * sizeof(float));
    };
    // the shipped Lite as the player plays it, knobs by name
    const juce::var lite = juce::JSON::parse(juce::String(shipped));
    for (auto& [name, eval] : evals) {
        const auto& pool = eval.pool;
        write(name + ".target.f32", scoredHalf(pool.target, pool.length));
        write(name + ".input.f32", scoredHalf(pool.input, pool.length));
        std::string starts;
        for (const auto s : eval.starts)
            starts += std::to_string(s) + "\n";
        out.getChildFile(name + ".starts.txt").replaceWithText(starts);
        std::vector<float> played(pool.input.size());
        for (int i = 0; i < pool.pieces(); i++) {
            livewdf::SuperSimplePowerAmp player;
            if (!player.load(shipped))
                return std::fprintf(stderr, "the player refused the Lite\n"), 1;
            for (int k = 0; lite["knobs"].isArray() && k < lite["knobs"].size(); k++) {
                const auto name = lite["knobs"][k]["name"].toString().toStdString();
                const auto j = static_cast<size_t>(std::ranges::find(pool.knobs, name, &livewdf::litefit::Knob::name) - pool.knobs.begin());
                player.setKnob(k, j < pool.knobs.size() ? pool.positions[static_cast<size_t>(i) * pool.knobs.size() + j]
                                                         : static_cast<float>(static_cast<double>(lite["knobs"][k]["default"])));
            }
            float* y = played.data() + static_cast<size_t>(i) * static_cast<size_t>(pool.length);
            std::copy_n(pool.input.data() + static_cast<size_t>(i) * static_cast<size_t>(pool.length), pool.length, y);
            for (int t = 0; t < pool.length; t += 128)
                player.process(y + t, std::min(128, pool.length - t));
        }
        write(name + ".player.f32", scoredHalf(played, pool.length));
    }
    std::ofstream trace(out.getChildFile("trace.csv").getFullPathName().toStdString());
    trace << "rule,size,slice,step,seconds,train_loss";
    for (const auto& [name, eval] : evals)
        trace << "," << name << "_loss";
    trace << "\n";
    for (const auto& size : split(sizes))
        for (int slice = 0; slice < slices; slice++)
            for (const auto& rule : split(rules)) {
                const int n = std::stoi(size);
                livewdf::litefit::Pool pool = train.pool;
                const size_t k = pool.knobs.size(), L = static_cast<size_t>(pool.length);
                const size_t from = static_cast<size_t>(slice * n);
                pool.input.assign(train.pool.input.begin() + static_cast<std::ptrdiff_t>(from * L), train.pool.input.begin() + static_cast<std::ptrdiff_t>((from + n) * L));
                pool.target.assign(train.pool.target.begin() + static_cast<std::ptrdiff_t>(from * L), train.pool.target.begin() + static_cast<std::ptrdiff_t>((from + n) * L));
                pool.positions.assign(train.pool.positions.begin() + static_cast<std::ptrdiff_t>(from * k), train.pool.positions.begin() + static_cast<std::ptrdiff_t>((from + n) * k));
                std::vector<livewdf::litefit::Pool> pools;
                for (const auto& [name, eval] : evals)
                    pools.push_back(eval.pool);
                livewdf::litefit::tuneTrace(kind, shipped, std::move(pool), pools, rule, checkpoints, threads,
                    [&](int step, double seconds, double loss, const std::vector<double>& evalLoss, const std::vector<std::vector<float>>& outputs) {
                        trace << rule << "," << n << "," << slice << "," << step << "," << seconds << "," << loss;
                        for (const double l : evalLoss)
                            trace << "," << l;
                        trace << "\n" << std::flush;
                        for (size_t e = 0; e < outputs.size(); e++)
                            write(rule + "-n" + size + "-s" + std::to_string(slice) + "-k" + std::to_string(step) + "." + evals[e].first + ".f32",
                                  scoredHalf(outputs[e], evals[e].second.pool.length));
                        std::printf("%s n%d s%d step %d: %.2f s, loss %.5g\n", rule.c_str(), n, slice, step, seconds, loss);
                    });
            }
    return 0;
}

const BenchCommand commands[] = {
    {"--lite-score", false, 4, 4, liteScore},
    {"--prepare-pool", true, 4, std::numeric_limits<int>::max(), prepare},
    {"--prepare-lite", true, 4, std::numeric_limits<int>::max(), prepare},
    {"--calibration-render", true, 5, std::numeric_limits<int>::max(), calibrationRender},
    {"--unit-tune", true, 4, std::numeric_limits<int>::max(), unitTune},
};

}  // namespace

std::span<const BenchCommand> fitCommands() { return commands; }
