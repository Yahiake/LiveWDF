#include "Bench.h"

namespace livewdf {

// --slot-costs: each circuit's busy time per block as publishLoads leaves it, the thread that played it and its Lite
// blocks; per helper the blocks the audio thread took over; the audio
struct SlotCosts {
    static constexpr size_t n = std::tuple_size_v<decltype(LiveWDFPluginProcessor::slots_)>;
    std::array<std::vector<double>, n> us;
    std::array<std::array<int, chain::circuitSlots.size() + 3>, n> rings{};
    std::array<int, n> lite{}, fitted{};
    std::vector<double> wait, output, slack;
    void add(LiveWDFPluginProcessor& p, double wallNs, double periodUs) {
        const auto& meter = p.cpuMeter();
        double own = 0;
        for (size_t u = 0; u < n; ++u) {
            if (u != static_cast<size_t>(chain::ampSlot) && !(p.slots_[u] && p.slotPlaying(static_cast<int>(u))))
                continue;
            auto& c = p.slot(static_cast<int>(u));
            us[u].push_back(c.liveLoad_.load() * periodUs);
            int ring = 0;
            for (int w = 1; w < meter.active.load(); ++w)
                ring = meter.thread[static_cast<size_t>(w)].budget.load() > 0.f && meter.thread[static_cast<size_t>(w)].units.load() >> u & 1 ? w : ring;
            ++rings[u][static_cast<size_t>(ring)];
            own += ring == 0 ? us[u].back() : 0.;
            lite[u] += u == static_cast<size_t>(chain::ampSlot) ? p.powerAmpProfileActive_
                                           : (c.dsp_.load() == LiveWDFPluginProcessor::Dsp::none && c.liteRequested(c.liteSwitch_))
                                               || c.modulationLanes_[0].mix > 0. || c.modulationLanes_[1].mix > 0.;
            fitted[u] += c.litePlaying();
        }
        wait.push_back(std::max(0., wallNs / 1e3 - own));
        const auto [outputUs, doneUs, keptUs] = p.outputTimes();
        output.push_back(outputUs);
        slack.push_back(periodUs - doneUs - keptUs);
    }
    void print(LiveWDFPluginProcessor& p, double periodUs) const {
        const auto spread = [periodUs](std::vector<double> v, const char* what) {
            std::sort(v.begin(), v.end());
            const auto at = [&](double q) { return v[static_cast<size_t>(q * static_cast<double>(v.size() - 1))]; };
            std::printf("%-12s p50 %5.0f  p99 %5.0f  p99.9 %5.0f  max %5.0f us, p99.9 %3.0f%%", what, at(.5), at(.99), at(.999), v.back(), 100. * at(.999) / periodUs);
        };
        for (size_t u = 0; u < n; ++u)
            if (!us[u].empty()) {
                spread(us[u], chain::circuitSlots[u].title);
                const auto ring = std::max_element(rings[u].begin(), rings[u].end()) - rings[u].begin();
                std::printf("  on %s %ld, Lite %d/%zu blocks", ring ? "helper" : "audio cpu", ring ? ring : static_cast<long>(Calibration::audioCpu()), lite[u], us[u].size());
                std::printf(", fitted Lite %d blocks\n", fitted[u]);
            }
        for (int w = 1; w < p.cpuMeter().active.load(); ++w)
            std::printf("helper %d: audio thread took over %d blocks\n", w, p.cpuMeter().thread[static_cast<size_t>(w)].misses.load());
        spread(wait, "audio wait");
        std::printf("\n");
        spread(output, "output");
        std::vector<double> low = slack;
        std::sort(low.begin(), low.end());
        std::printf("\nslack after the kept output time: p50 %.0f  p0.1 %.0f  min %.0f us", low[low.size() / 2], low[low.size() / 1000], low.front());
        std::printf("\nchain take-overs: %lld blocks of an unclaimed job, %lld of a claimed one\n", p.chainTakeovers()[0], p.chainTakeovers()[1]);
        const auto threads = p.chainPlans().first;
        std::printf("chain plan: pipelined blocks per thread count");
        for (size_t n = 2; n < threads.size(); ++n)
            std::printf(" %zu:%lld", n, threads[n]);
        std::printf("\n");
    }
};

}  // namespace livewdf

namespace {

struct CallbackCost {
    double wallNs, cpuNs;
    long long allocs, faults, preemptions;
};

CallbackCost measureBlock(livewdf::LiveWDFPluginProcessor& processor,
                          juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midi) {
    const auto u0 = threadUsage();
    const auto w0 = std::chrono::steady_clock::now();
    processor.processBlock(buffer, midi);
    const auto w1 = std::chrono::steady_clock::now();
    const auto u1 = threadUsage();
    return {std::chrono::duration<double, std::nano>(w1 - w0).count(),
            u1.cpuNs - u0.cpuNs, u1.allocs - u0.allocs, u1.faults - u0.faults,
            u1.preemptions - u0.preemptions};
}

struct DeadlineMisses {
    int wall = 0, cpu = 0, wallOnlyPreempted = 0;

    void count(const CallbackCost& cost, double budgetNs) {
        wall += cost.wallNs > budgetNs;
        cpu += cost.cpuNs > budgetNs;
        wallOnlyPreempted += cost.wallNs > budgetNs && cost.cpuNs <= budgetNs && cost.preemptions > 0;
    }

    void print(size_t blocks) const {
        std::printf("  missed wall %d/%zu", wall, blocks);
#ifdef __GLIBC__
        std::printf(", CPU %d/%zu, wall-only with involuntary switch %d", cpu, blocks, wallOnlyPreempted);
#endif
        std::printf("\n");
    }
};

}  // namespace

// Plays a WAV through processBlock() one callback at a time and reports the
// spread of callback cost against the block's real-time budget (--wav).
int runWav(const juce::File& file, const WavOptions& options) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(options.wav));
    if (reader == nullptr) {
        std::printf("cannot read %s\n", options.wav.getFullPathName().toRawUTF8());
        return 1;
    }
    if (options.blockSize <= 0 || reader->lengthInSamples < options.blockSize ||
        reader->lengthInSamples > std::numeric_limits<int>::max()) {
        std::fprintf(stderr, "WAV length and block size must allow at least one complete callback\n");
        return 1;
    }
    const double fs = reader->sampleRate;
    const int frames = static_cast<int>(reader->lengthInSamples);
    juce::AudioBuffer<float> input(std::min(2, static_cast<int>(reader->numChannels)), frames);
    reader->read(&input, 0, frames, 0, true, true);

    livewdf::LiveWDFPluginProcessor processor;
    processor.getAPVTS().getParameter("grid_current")->setValueNotifyingHost(1.f);
    std::printf("grid_current: ON\n");
    std::printf("quality=%s\n", selectMode(processor, options.mode));
    for (const auto* id : livewdf::LiveWDFPluginProcessor::liteSwitches)
        processor.getAPVTS().getParameter(id)->setValueNotifyingHost(options.powerProfile ? 1.f : 0.f);
    // Wall-clock limits only where callbacks come at the audio rate, so an unpaced render is repeatable.
    processor.paced_ = options.paced;
    processor.setUnits(options.unit, options.unit);
    processor.prepareToPlay(fs, options.blockSize);
    if (!processor.loadCircuitFromFile(file)) {
        std::printf("load failed: %s\n", processor.lastError().c_str());
        return 1;
    }
    // <slot>:<id> sets a parameter of that slot's own, such as its lite_block.
    for (const auto& [id, value] : options.settings) {
        if (!id.containsChar(':')) {
            setParameter(processor, id.toRawUTF8(), value);
            continue;
        }
        auto* parameter = processor.slot(id.getIntValue()).getAPVTS().getParameter(id.fromFirstOccurrenceOf(":", false, false));
        parameter->setValueNotifyingHost(parameter->convertTo0to1(value));
    }
    for (const auto& [index, slotFile] : options.slots)
        if (!processor.slot(index).loadCircuitFromFile(slotFile)) {
            std::printf("slot load failed: %s\n", processor.slot(index).lastError().c_str());
            return 1;
        }
    juce::AudioBuffer<float> buffer(2, options.blockSize);
    juce::MidiBuffer midi;
    // Before the first block: a worker settles once whether it may take jobs, by the priority of the first caller.
    std::optional<livewdf::LikeApp> ticking;
    if (options.likeApp && !ticking.emplace(processor, fs, options.paced).ok)
        return 1;
    // An instrument's CV sources are inputs the Preview plan does not take yet, so it plays without them.
    if (options.mode != BenchMode::Accurate && !processor.getCurrentDocument().instrument &&
        !waitForBenchmarkPlan(processor, buffer, midi, true))
        return 1;
    for (const auto& [index, slotFile] : options.slots)
        if (options.mode != BenchMode::Accurate &&
            !waitForBenchmarkPlan(processor.slot(index), buffer, midi, true))
            return 1;
    std::printf("thread plan:");
    for (const auto& thread : processor.chainThreads(-1, nullptr, !processor.liteRequested("lite_power_amp")))
        std::printf(" %s %.0f us %.0f%%", thread.title.toRawUTF8(), thread.us, 100. * thread.load(thread.us));
    std::printf("\n");
    const double budgetNs = options.blockSize / fs * 1.0e9;
    // One line per callback, cpu and wall microseconds and the waits so far, so stage costs can be summed
    // block by block later; the output's first channel goes beside it as raw float32.
    std::unique_ptr<juce::FileOutputStream> series, output;
    if (options.seriesPath.isNotEmpty()) {
        juce::File(options.seriesPath).deleteFile();
        juce::File(options.seriesPath + ".f32").deleteFile();
        series = std::make_unique<juce::FileOutputStream>(juce::File(options.seriesPath));
        output = std::make_unique<juce::FileOutputStream>(juce::File(options.seriesPath + ".f32"));
        *series << "cpu_us,wall_us,wtakeover,wspin,reverb_dropped\n";
    }
    DeadlineMisses missed;
    std::vector<double> wall, cpu;
    long long allocs = 0, allocBlocks = 0, faults = 0, faultBlocks = 0, late = 0, lateComputing = 0, lateDescheduled = 0;
    std::optional<livewdf::SlotCosts> costs;
    if (options.slotCosts)
        costs.emplace();
    const auto began = std::chrono::steady_clock::now();
    for (int start = 0; start <= frames - options.blockSize; start += options.blockSize) {
        // --paced: callbacks at the audio rate, as a host makes them, so a worker that falls behind shows.
        if (options.paced)
            std::this_thread::sleep_until(began + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(start / fs)));
        buffer.copyFrom(0, 0, input, 0, start, options.blockSize);
        buffer.copyFrom(1, 0, input, input.getNumChannels() - 1, start, options.blockSize);
        for (const auto& [at, id, value] : options.moves)
            if (at >= start && at < start + options.blockSize)
                setParameter(processor, id.toRawUTF8(), value);
        midi.clear();
        midi.addEvents(options.notes, start, options.blockSize, -start);
        const auto helperBefore = processor.helperJobTimes();
        const auto cost = measureBlock(processor, buffer, midi);
        if (ticking)
            ticking->rendered = start + options.blockSize;
        missed.count(cost, budgetNs);
        const auto helper = processor.helperJobTimes();
        // The audio thread computed past the period, or it waited on a helper that was off its core.
        if (cost.wallNs > budgetNs) {
            ++late;
            lateComputing += cost.cpuNs > budgetNs;
            lateDescheduled += cost.cpuNs <= budgetNs && (helper[0] - helperBefore[0]) - (helper[1] - helperBefore[1]) > 0.1 * budgetNs;
        }
        if (costs)
            costs->add(processor, cost.wallNs, budgetNs / 1e3);
        if (series)
            *series << juce::String(cost.cpuNs / 1e3, 1) << "," << juce::String(cost.wallNs / 1e3, 1);
        for (size_t site = 0; series && site < processor.waitNs_.size(); ++site)
            *series << "," << juce::String(processor.waitNs_[site].load(std::memory_order_relaxed));
        if (series)
            *series << "," << juce::String(livewdf::SplitReverb::droppedLateChunks()) << "\n";
        if (output)
            output->write(buffer.getReadPointer(options.rightChannel && buffer.getNumChannels() > 1 ? 1 : 0), static_cast<size_t>(options.blockSize) * sizeof(float));
        wall.push_back(100.0 * cost.wallNs / budgetNs);
        cpu.push_back(100.0 * cost.cpuNs / budgetNs);
        allocs += cost.allocs;
        allocBlocks += cost.allocs != 0;
        faults += cost.faults;
        faultBlocks += cost.faults != 0;
    }
    const auto spread = [](std::vector<double>& v) {
        std::sort(v.begin(), v.end());
        const auto at = [&](double q) { return v[static_cast<size_t>(q * static_cast<double>(v.size() - 1))]; };
        std::printf("p50 %.1f%%  p99 %.1f%%  p99.9 %.1f%%  max %.1f%%", at(0.5), at(0.99), at(0.999), v.back());
    };
    std::printf("%zu callbacks of %d at %.0f Hz, budget %.1f us\nwall ", wall.size(), options.blockSize, fs, budgetNs / 1e3);
    spread(wall);
#ifdef __GLIBC__
    std::printf("\ncpu  ");
    spread(cpu);
    std::printf("  allocs %lld in %lld callbacks, page faults %lld in %lld callbacks",
                allocs, allocBlocks, faults, faultBlocks);
#endif
    std::printf("\n");
    missed.print(wall.size());
    std::printf("latency: %d samples\n", processor.getLatencySamples());
    long long capped = processor.cappedSamples();
    for (const auto& [index, slotFile] : options.slots)
        capped += processor.slot(index).cappedSamples();
    std::printf("work cap: %lld samples\n", capped);
    const auto [rejects, recoveries, corrections, refusals] = processor.slot(livewdf::chain::ampSlot).engineWork();
    std::printf("rejects %lld, recoveries %lld, junction corrections %lld, refused %lld\nlate blocks %lld: waiting %lld (helper off its core %lld), computing %lld\n",
                rejects, recoveries, corrections, refusals, late, late - lateComputing, lateDescheduled, lateComputing);
    std::printf("circuit skipped for the control side's lock: %d times\n", processor.cpuMeter().locked.load());
    for (size_t i = 0; i < processor.cpuMeter().thread.size(); ++i) {
        const auto& thread = processor.cpuMeter().thread[i];
        juce::StringArray units;
        for (size_t unit = 0; unit < livewdf::chain::circuitSlots.size(); ++unit)
            if (thread.units.load() >> unit & 1)
                units.add(livewdf::chain::circuitSlots[unit].title);
        if (i == 0 || !units.isEmpty())
            std::printf("thread %s: peak %.0f%%\n", i == 0 ? "audio" : units.joinIntoString("+").toRawUTF8(), 100. * (i == 0 ? processor.cpuMeter().wholePeak.load() : thread.peak.load()));
    }
    if (costs)
        costs->print(processor, budgetNs / 1e3);
    juce::MemoryBlock rendered, expected;
    if (output && options.expectPath.isNotEmpty() && (output.reset(), !juce::File(options.seriesPath + ".f32").loadFileAsData(rendered)
                                              || !juce::File(options.expectPath).loadFileAsData(expected) || rendered != expected)) {
        std::printf("output differs from %s\n", options.expectPath.toRawUTF8());
        return 1;
    }
    return 0;
}
