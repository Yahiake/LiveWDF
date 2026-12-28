#include "Bench.h"

namespace {

struct CallbackCost {
    double wallNs, cpuNs;
    long long allocs, minor, major, voluntary, preemptions, waitNs;
    int cpu = -1;

    void write(juce::FileOutputStream& out) const {
        for (auto v : {voluntary, preemptions, minor, major, static_cast<long long>(cpu), waitNs})
            out << "," << juce::String(v);
    }
};

CallbackCost measure(auto&& run) {
    const auto waited = livewdf::CpuMeter::waitedNs();
    const auto u0 = threadUsage();
    const auto w0 = std::chrono::steady_clock::now();
    run();
    const auto w1 = std::chrono::steady_clock::now();
    const auto u1 = threadUsage();
    return {std::chrono::duration<double, std::nano>(w1 - w0).count(), u1.cpuNs - u0.cpuNs, u1.allocs - u0.allocs,
            u1.minor - u0.minor, u1.major - u0.major, u1.voluntary - u0.voluntary, u1.preemptions - u0.preemptions,
            livewdf::CpuMeter::waitedNs() - waited, u1.cpu};
}

}  // namespace

namespace livewdf {

// --slot-costs: each circuit's busy time per block as publishLoads leaves it, the thread that played it and its Lite
// blocks (the amp's: a profile span or its power Lite); per helper the blocks the audio thread took over; the audio
// thread's wait on helpers is its callback minus the circuits it played itself.
struct SlotCosts {
    static constexpr size_t n = std::tuple_size_v<decltype(LiveWDFPluginProcessor::slots_)>;
    std::array<std::vector<double>, n> us;
    std::array<std::array<int, chain::circuitSlots.size() + 3>, n> rings{};
    std::array<int, n> lite{}, fellBack{}, armed{}, fitted{};
    std::array<long long, n> slotSpans{}, firstCut{}, standInBefore{};
    std::vector<double> wait, output, slack;
    long long spans = 0;
    // After a preamp Lite the split power section is what solves and falls back, not the amp itself.
    static LiveWDFPluginProcessor& fallbackUnit(LiveWDFPluginProcessor& p, size_t u) {
        return u == static_cast<size_t>(chain::ampSlot) && p.loopSplit_ && p.preampLight_ ? *p.slots_[u] : p.slot(static_cast<int>(u));
    }
    static LiveWDFPluginProcessor* power(LiveWDFPluginProcessor& p) {
        return p.loopSplit_ ? p.slots_[chain::ampSlot].get() : nullptr;
    }
    // The amp worker always joins before the WAV bench reads its row.
    static inline CallbackCost ampJob{};
    static void measureAmp(LiveWDFPluginProcessor& p) {
        p.measureAmpJob_ = [](LiveWDFPluginProcessor::ChainJob& job) {
            ampJob = measure([&] { job.p->playChainJob(job); });
        };
    }
    static void section(juce::FileOutputStream& out, LiveWDFPluginProcessor& p) {
        long long rejects = 0, recoveries = 0;
        for (const auto* e : {p.leftEngine_.get(), p.rightEngine_.get()})
            if (e) {
                rejects += e->stateRejectCount();
                recoveries += e->recoveryCount();
            }
        const auto& t = p.pastCutoff();
        const auto jobs = p.helperJobTimes();
        for (auto v : {p.evaluations(), p.sampleCappedSamples(), rejects, recoveries, static_cast<long long>(t.serial),
                       t.engineNs, t.waitNs, t.wake, jobs[0], jobs[1]})
            out << "," << juce::String(v);
    }
    void add(LiveWDFPluginProcessor& p, double wallNs, double periodUs) {
        const auto& meter = p.cpuMeter();
        double own = 0;
        for (size_t u = 0; u < n; ++u) {
            if (u != static_cast<size_t>(chain::ampSlot) && !(p.slots_[u] && p.slotPlaying(static_cast<int>(u))))
                continue;
            auto& c = fallbackUnit(p, u);
            us[u].push_back(p.slot(static_cast<int>(u)).liveLoad_.load() * periodUs);
            int ring = 0;
            for (int w = 1; w < meter.active.load(); ++w)
                ring = meter.thread[static_cast<size_t>(w)].budget.load() > 0.f && meter.thread[static_cast<size_t>(w)].units.load() >> u & 1 ? w : ring;
            ++rings[u][static_cast<size_t>(ring)];
            own += ring == 0 ? us[u].back() : 0.;
            lite[u] += u == static_cast<size_t>(chain::ampSlot) ? p.powerAmpProfileActive_ || p.profileFallbacks_ > spans
                                           : (c.dsp_.load() == LiveWDFPluginProcessor::Dsp::none && c.liteRequested(c.liteSwitch_))
                                               || c.modulationLanes_[0].mix > 0. || c.modulationLanes_[1].mix > 0.;
            // profileFallbacks_ only counts fade-in onsets, so a held stand-in counts by its fade phase.
            fellBack[u] += std::exchange(slotSpans[u], c.profileFallbacks_) < c.profileFallbacks_ || c.fallbackPhase_ > 0.f;
            armed[u] += c.lastCutoff_ != std::chrono::steady_clock::time_point::max() && c.lastCutoff_ != std::chrono::steady_clock::time_point{};
            fitted[u] += c.litePlaying();
            firstCut[u] = us[u].size() == 1 ? c.cutSamples_ : firstCut[u];
            standInBefore[u] = us[u].size() == 1 ? c.standInSamples_ + c.cutSamples_ : standInBefore[u];
        }
        spans = p.profileFallbacks_;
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
                auto& c = fallbackUnit(p, u);
                const char* standIn = c.preampStandIn_ ? "preamp" : c.lfoEngine_ ? c.bbd_.loaded() ? "bbd" : "modulation" : c.powerAmpTapIndex_ >= 0 ? "power" : "none";
                const char* why = armed[u] > 0 ? "" : c.dsp_.load() != LiveWDFPluginProcessor::Dsp::none ? " (dsp device)"
                    : c.powerAmpProfileActive_ || c.litePlaying() ? " (plays Lite)"
                    : *standIn == 'n' ? c.currentOversamplingFactor_ != 1 ? " (no stand-in: oversampled)" : " (no stand-in loaded)"
                    : *c.apvts_.getRawParameterValue("stereo") > .5f ? " (stereo)" : c.host_ && c.hostBlock_ <= 0 ? " (outside host block)" : " (not Preview or deadline off)";
                std::printf(", fallback %d blocks, armed %d/%zu%s, stand-in %s, fitted Lite %d blocks, cut %lld samples (by the first block %lld), stand-in share %.3f%%\n", fellBack[u], armed[u], us[u].size(), why, standIn, fitted[u], c.cutSamples_, firstCut[u],
                            100. * static_cast<double>(c.standInSamples_ + c.cutSamples_ - standInBefore[u]) / static_cast<double>(std::max<size_t>(us[u].size() - 1, 1) * static_cast<size_t>(std::max(p.hostBlock_, 1))));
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
    processor.timedFallback_ = options.timedFallback && options.paced;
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
    // One line per callback, cpu and wall microseconds and the profile spans so far, so stage costs can be summed
    // block by block later; the output's first channel goes beside it as raw float32.
    std::unique_ptr<juce::FileOutputStream> series, output;
    if (options.seriesPath.isNotEmpty()) {
        juce::File(options.seriesPath).deleteFile();
        juce::File(options.seriesPath + ".f32").deleteFile();
        series = std::make_unique<juce::FileOutputStream>(juce::File(options.seriesPath));
        output = std::make_unique<juce::FileOutputStream>(juce::File(options.seriesPath + ".f32"));
        *series << "cpu_us,wall_us,spans,cut,standin,cover,wstandby,wtakeover,wspin,reverb_dropped,evals";
        for (auto name : {"pre", "power"})
            for (auto field : {"evals", "hits", "rejects", "dc", "serial", "engine_ns", "wait_ns", "wake_ns", "helper_ns", "helper_cpu_ns"})
                *series << "," << name << "_" << field;
        livewdf::SlotCosts::measureAmp(processor);
        *series << ",audio_nvcsw,audio_nivcsw,audio_minflt,audio_majflt,audio_cpu,audio_wait_ns"
                   ",stage_cpu_us,stage_wall_us,stage_nvcsw,stage_nivcsw,stage_minflt,stage_majflt,stage_cpu,stage_wait_ns\n";
    }
    DeadlineMisses missed;
    std::vector<double> wall, cpu;
    long long allocs = 0, allocBlocks = 0, faults = 0, faultBlocks = 0, abortBlocks = 0, late = 0, lateAborted = 0,
              lateComputing = 0, lateDescheduled = 0;
    std::vector<double> afterCutoff;
    // Late cut blocks split by where the time past the amp's cutoff went, us: total, the amp's own part, after the amp,
    // and of the amp's part solving, standby inline, hand-offs, Lite work, off its core; then wake-up, hand-off count.
    std::vector<std::array<double, 9>> lateSplit;
    std::optional<livewdf::SlotCosts> costs;
    if (options.slotCosts)
        costs.emplace();
    const auto began = std::chrono::steady_clock::now();
    int start = 0;
    if (options.forceFallbackEvery > 0 || !options.forceFallbackAt.empty())
        processor.forcedFallback_ = [&](int s) {
            return options.forceFallbackEvery > 0 ? (start + s) % options.forceFallbackEvery == 0 : options.forceFallbackAt.contains(start + s);
        };
    auto& solving = livewdf::SlotCosts::fallbackUnit(processor, livewdf::chain::ampSlot);
    for (; start <= frames - options.blockSize; start += options.blockSize) {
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
        const auto workBefore = solving.engineWork();
        const auto helperBefore = processor.helperJobTimes();
        auto& stage = livewdf::SlotCosts::ampJob;
        stage = {};
        const auto cost = measure([&] { processor.processBlock(buffer, midi); });
        const auto returned = std::chrono::steady_clock::now();
        if (ticking)
            ticking->rendered = start + options.blockSize;
        missed.count(cost, budgetNs);
        const auto work = solving.engineWork();
        const auto helper = processor.helperJobTimes();
        const bool aborted = work[0] > workBefore[0] || work[3] > workBefore[3];
        abortBlocks += aborted;
        if (aborted && solving.lastCutoff() != std::chrono::steady_clock::time_point::max())
            afterCutoff.push_back(std::chrono::duration<double, std::micro>(returned - solving.lastCutoff()).count());
        const auto& split = solving.pastCutoff();
        if (aborted && cost.wallNs > budgetNs && solving.lastCutoff() != std::chrono::steady_clock::time_point::max()) {
            const auto cut = solving.lastCutoff();
            const auto us = [](auto d) { return std::max(0., std::chrono::duration<double, std::micro>(d).count()); };
            lateSplit.push_back({us(returned - cut), us(split.ampDone - cut), us(returned - std::max(split.ampDone, cut)), split.solve / 1e3,
                                 split.standby / 1e3, split.handoff / 1e3, split.lite / 1e3, split.wake / 1e3,
                                 static_cast<double>(split.handoffs)});
        }
        // A late block without a cut: the audio thread computed past the period, or it waited on a helper that was off its core.
        if (cost.wallNs > budgetNs) {
            ++late;
            lateAborted += aborted;
            lateComputing += !aborted && cost.cpuNs > budgetNs;
            lateDescheduled += !aborted && cost.cpuNs <= budgetNs
                && (helper[0] - helperBefore[0]) - (helper[1] - helperBefore[1]) > 0.1 * budgetNs;
        }
        if (costs)
            costs->add(processor, cost.wallNs, budgetNs / 1e3);
        if (series)
            *series << juce::String(cost.cpuNs / 1e3, 1) << "," << juce::String(cost.wallNs / 1e3, 1) << ","
                    << juce::String(solving.profileFallbacks()) << "," << int(aborted) << ","
                    << juce::String(solving.standInLog()[0]) << "," << juce::String(solving.standInLog()[1]);
        for (size_t site = 0; series && site < processor.waitNs_.size(); ++site)
            *series << "," << juce::String(processor.waitNs_[site].load(std::memory_order_relaxed));
        if (series) {
            auto* power = livewdf::SlotCosts::power(processor);
            *series << "," << juce::String(livewdf::SplitReverb::droppedLateChunks()) << ","
                    << juce::String(processor.evaluations() + (power ? power->evaluations() : 0));
            livewdf::SlotCosts::section(*series, processor);
            if (power)
                livewdf::SlotCosts::section(*series, *power);
            else
                *series << ",0,0,0,0,0,0,0,0,0,0";
            cost.write(*series);
            *series << "," << juce::String(stage.cpuNs / 1e3, 1) << "," << juce::String(stage.wallNs / 1e3, 1);
            stage.write(*series);
            *series << "\n";
        }
        if (output)
            output->write(buffer.getReadPointer(options.rightChannel && buffer.getNumChannels() > 1 ? 1 : 0), static_cast<size_t>(options.blockSize) * sizeof(float));
        wall.push_back(100.0 * cost.wallNs / budgetNs);
        cpu.push_back(100.0 * cost.cpuNs / budgetNs);
        allocs += cost.allocs;
        allocBlocks += cost.allocs != 0;
        faults += cost.minor + cost.major;
        faultBlocks += cost.minor + cost.major != 0;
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
    std::printf("profile fallbacks: %lld\n", solving.profileFallbacks());
    std::printf("latency: %d samples\n", processor.getLatencySamples());
    long long capped = processor.cappedSamples();
    for (const auto& [index, slotFile] : options.slots) {
        std::printf("slot %d: profile fallbacks %lld, aborted %lld samples\n", index, processor.slot(index).profileFallbacks(),
                    processor.slot(index).engineWork()[0]);
        capped += processor.slot(index).cappedSamples();
    }
    std::printf("work cap: %lld samples\n", capped);
    auto* power = livewdf::SlotCosts::power(processor);
    std::printf("sample cap: %lld samples\n", processor.sampleCappedSamples() + (power ? power->sampleCappedSamples() : 0));
    const auto [aborts, rejects, recoveries, helperCuts, liteChain] = solving.engineWork();
    std::printf("deadline: aborted %lld samples in %lld blocks, rejects %lld, recoveries %lld, helper cuts %lld, preamp Lite blocks %lld\n"
                "late blocks %lld: after an abort %lld, waiting with no abort %lld (helper off its core %lld), computing %lld\n",
                aborts, abortBlocks, rejects, recoveries, helperCuts, liteChain, late, lateAborted,
                late - lateAborted - lateComputing, lateDescheduled, lateComputing);
    if (!afterCutoff.empty()) {
        std::ranges::sort(afterCutoff);
        const auto at = [&](double q) { return afterCutoff[static_cast<size_t>(q * static_cast<double>(afterCutoff.size() - 1))]; };
        std::printf("cutoff to return on %zu cut blocks: p50 %.0f us  p99.9 %.0f us  max %.0f us (period %.0f us)\n",
                    afterCutoff.size(), at(0.5), at(0.999), afterCutoff.back(), budgetNs / 1e3);
    }
    if (!lateSplit.empty()) {
        std::array<double, 9> sum{}, top{};
        for (const auto& row : lateSplit)
            for (size_t k = 0; k < row.size(); ++k)
                sum[k] += row[k], top[k] = std::max(top[k], row[k]);
        const char* names[] = {"past cutoff", "amp", "after amp", "solve", "standby", "hand-offs", "Lite", "wake", "hand-off count"};
        std::printf("late cut blocks %zu, mean / max us:", lateSplit.size());
        for (size_t k = 0; k < sum.size(); ++k)
            std::printf(" %s %.0f / %.0f%s", names[k], sum[k] / static_cast<double>(lateSplit.size()), top[k], k + 1 < sum.size() ? "," : "\n");
    }
    std::printf("standby still running at block start: %lld blocks\n", processor.standbyBusyBlocks());
    for (size_t i = 0; i < processor.cpuMeter().thread.size(); ++i) {
        const auto& thread = processor.cpuMeter().thread[i];
        juce::StringArray units;
        for (size_t unit = 0; unit < livewdf::chain::circuitSlots.size(); ++unit)
            if (thread.units.load() >> unit & 1)
                units.add(livewdf::chain::circuitSlots[unit].title);
        if (i == 0 || !units.isEmpty())
            std::printf("thread %s: peak %.0f%%\n", i == 0 ? "audio" : units.joinIntoString("+").toRawUTF8(), 100. * (i == 0 ? processor.cpuMeter().wholePeak.load() : thread.peak.load()));
    }
    if (const auto spans = solving.profileFallbacks())
        std::printf("power amp profile covered %lld spans\n", spans);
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
