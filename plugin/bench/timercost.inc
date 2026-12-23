#include <pthread.h>
#include <sched.h>
namespace livewdf {
// --timer-cost <instances> <window s> <settle s> <signal dBFS or -999> <sheet or state>...
int timerCost(int argc, char** argv) {
    const int count = std::atoi(argv[2]);
    const double window = std::atof(argv[3]), settle = std::atof(argv[4]), level = std::atof(argv[5]);
    const auto env = [](const char* name, int other) { const char* v = std::getenv(name); return v ? std::atoi(v) : other; };
    const int frames = env("TC_BLOCK", 128); // TC_STEREO sets the parameter, TC_SLOW shares the message thread's core with a busy loop
    std::vector<juce::MemoryBlock> states;
    const auto make = [] {
        juce::AudioProcessor::setTypeOfNextNewPlugin(juce::AudioProcessor::wrapperType_VST3);
        auto p = std::make_unique<LiveWDFPluginProcessor>(false);
        juce::AudioProcessor::setTypeOfNextNewPlugin(juce::AudioProcessor::wrapperType_Undefined);
        return p;
    };
    for (int i = 6; i < argc; ++i) {
        const juce::File file = juce::File::getCurrentWorkingDirectory().getChildFile(argv[i]);
        juce::MemoryBlock state;
        if (file.hasFileExtension("bin")) file.loadFileAsData(state);
        else {
            auto p = make();
            p->prepareToPlay(48000., 128);
            if (!p->loadCircuitFromFile(file)) { std::printf("cannot load %s\n", argv[i]); return 1; }
            p->getStateInformation(state);
        }
        states.push_back(state);
    }
    timercost::messageThread = true;
    struct Writes : juce::AudioProcessorParameter::Listener {
        void parameterValueChanged(int, float) override { ++*(timercost::messageThread ? onMain : elsewhere); }
        void parameterGestureChanged(int, bool) override {}
        std::atomic<long>*onMain, *elsewhere;
    };
    std::map<std::string, std::pair<std::atomic<long>, std::atomic<long>>> written;
    std::vector<std::unique_ptr<Writes>> listeners;
    std::vector<std::unique_ptr<LiveWDFPluginProcessor>> rigs;
    const auto listen = [&](juce::AudioProcessor& p, const std::string& where) {
        for (auto* parameter : p.getParameters()) {
            auto* named = dynamic_cast<juce::AudioProcessorParameterWithID*>(parameter);
            auto& entry = written[where + (named ? named->paramID.toStdString() : "?")];
            auto listener = std::make_unique<Writes>();
            listener->onMain = &entry.first, listener->elsewhere = &entry.second;
            parameter->addListener(listener.get());
            listeners.push_back(std::move(listener));
        }
    };
    for (int i = 0; i < count; ++i) {
        rigs.push_back(make());
        auto& p = *rigs.back();
        const auto& state = states[size_t(i) % states.size()];
        p.setStateInformation(state.getData(), int(state.getSize()));
        if (const int stereo = env("TC_STEREO", -1); stereo >= 0) p.getAPVTS().getParameter("stereo")->setValueNotifyingHost(float(stereo));
        p.setRateAndBufferSizeDetails(48000., frames);
        p.prepareToPlay(48000., frames);
        listen(p, "rig:");
        int at = 0;
        for (auto& slot : LikeApp::slotsOf(p)) { if (slot) listen(*slot, "slot" + std::to_string(at) + ":"); ++at; }
    }
    std::printf("instances %d, parameters outer %d, APVTS alive %d\n", count, rigs[0]->getParameters().size(), timercost::alive);
    std::atomic<bool> run{true};
    std::atomic<long> blocks{0}, late{0};
    cpu_set_t allowed, others, shared;
    sched_getaffinity(0, sizeof allowed, &allowed);
    others = allowed; CPU_ZERO(&shared);
    int core = CPU_SETSIZE - 1;
    while (!CPU_ISSET(core, &allowed)) --core;
    CPU_SET(core, &shared); CPU_CLR(core, &others);
    const bool slow = env("TC_SLOW", 0) != 0;
    struct Took { float wall, cpu; };
    std::vector<std::vector<Took>> took(rigs.size());
    std::vector<float> rounds;
    std::mutex tookMutex;
    std::vector<std::string> longBlocks;
    std::thread audio([&] {
        timercost::audioThread = true;
        if (slow) pthread_setaffinity_np(pthread_self(), sizeof others, &others);
        std::vector<Took> last(rigs.size());
        std::vector<juce::AudioBuffer<float>> buffers;
        juce::MidiBuffer midi;
        for (auto& p : rigs) buffers.emplace_back(std::max(p->getTotalNumInputChannels(), p->getTotalNumOutputChannels()), frames);
        std::minstd_rand random(1);
        const float gain = level < -200. ? 0.f : float(std::pow(10., level / 20.));
        auto next = std::chrono::steady_clock::now();
        while (run) {
            for (size_t i = 0; i < rigs.size(); ++i) {
                buffers[i].clear();
                if (gain > 0.f)
                    for (int n = 0; n < frames; ++n) {
                        const float x = gain * (float(random() % 20001) * 1e-4f - 1.f);
                        for (int c = 0; c < 2; ++c) buffers[i].setSample(c, n, x);
                    }
                const auto from = std::chrono::steady_clock::now(); const double cpu = timercost::cpu();
                timercost::blockUs.fill(0.f);
                rigs[i]->processBlock(buffers[i], midi);
                last[i] = {1e6f * std::chrono::duration<float>(std::chrono::steady_clock::now() - from).count(), float(1e6 * (timercost::cpu() - cpu))};
                if (last[i].cpu > 1200.f) {
                    std::string line = "    long block: instance " + std::to_string(i) + " block " + std::to_string(blocks.load()) + " cpu " + std::to_string(int(last[i].cpu)) + " us:";
                    std::vector<std::pair<float, const char*>> parts;
                    for (size_t e = 0; e < timercost::blockUs.size(); ++e) if (timercost::blockUs[e] > 100.f) parts.emplace_back(timercost::blockUs[e], timercost::table[e].name);
                    std::ranges::sort(parts, std::greater<>());
                    for (const auto& [us, name] : parts) line += std::string(" ") + name + " " + std::to_string(int(us));
                    const std::lock_guard keep(tookMutex);
                    longBlocks.push_back(line);
                }
            }
            {
                const std::lock_guard keep(tookMutex);
                float sum = 0.f;
                for (size_t i = 0; i < rigs.size(); ++i) took[i].push_back(last[i]), sum += last[i].wall;
                rounds.push_back(sum);
            }
            ++blocks;
            next += std::chrono::nanoseconds(1000000000LL * frames / 48000);
            if (std::chrono::steady_clock::now() > next) { ++late; next = std::chrono::steady_clock::now(); }
            else std::this_thread::sleep_until(next);
        }
    });
    std::thread rival;
    if (slow) {
        pthread_setaffinity_np(pthread_self(), sizeof shared, &shared);
        rival = std::thread([&] { while (run) {} }); // inherits the core
    }
    std::vector<int> missesFrom(rigs.size());
    double cpuFrom = 0.; auto wallFrom = std::chrono::steady_clock::now(); long blocksFrom = 0, lateFrom = 0;
    const auto restart = [&] {
        for (auto& e : timercost::entries()) e.calls = 0, e.seconds = 0.;
        timercost::lookups().clear(); timercost::processorLookups.fill(0);
        for (auto& [name, n] : written) n.first = 0, n.second = 0;
        { const std::lock_guard keep(tookMutex); for (auto& t : took) t.clear(); rounds.clear(); }
        { auto& l = timercost::locks(); const std::lock_guard keep(l.mutex); l.holds.clear(); l.misses.clear(); l.spins.clear(); }
        for (size_t i = 0; i < rigs.size(); ++i) missesFrom[i] = LikeApp::missesOf(*rigs[i]);
        blocksFrom = blocks, lateFrom = late;
        wallFrom = std::chrono::steady_clock::now(); cpuFrom = timercost::cpu();
    };
    const auto report = [&](const char* title) {
        const double used = timercost::cpu() - cpuFrom, wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wallFrom).count(), per = wall * count;
        std::printf("== %s: %.1f s, main thread %.3f ms per instance per s (%.1f %% of a core), blocks/s %.0f late %ld, APVTS alive %d\n", title, wall,
                    1e3 * used / per, 100. * used / wall, double(blocks - blocksFrom) / wall, late - lateFrom, timercost::alive);
        for (const auto& e : timercost::entries())
            if (e.calls) std::printf("  %-34s %9.2f /inst/s  %8.3f ms/inst/s\n", e.name, double(e.calls) / per, 1e3 * e.seconds / per);
        {
            const std::lock_guard keep(tookMutex);
            const auto line = [](const char* what, std::vector<float>& v) {
                if (v.empty()) return;
                std::ranges::sort(v);
                const auto at = [&](double q) { return double(v[size_t(q * double(v.size() - 1))]); };
                std::printf("  %-26s us p50 %.0f p99 %.0f p99.9 %.0f max %.0f\n", what, at(.5), at(.99), at(.999), double(v.back()));
            };
            std::vector<float> wall, cpu;
            float worst = 0.f; size_t which = 0;
            for (size_t i = 0; i < took.size(); ++i)
                for (const auto& t : took[i]) { wall.push_back(t.wall), cpu.push_back(t.cpu); if (t.cpu > worst) worst = t.cpu, which = i; }
            std::printf("  blocks over 1200 us cpu: %d\n", int(longBlocks.size()));
            for (size_t i = 0; i < std::min<size_t>(longBlocks.size(), 25); ++i) std::printf("%s\n", longBlocks[longBlocks.size() <= 25 ? i : i * longBlocks.size() / 25].c_str());
            longBlocks.clear();
            line("block wall, all instances", wall); line("block cpu, all instances", cpu);
            line("all instances' round, wall", rounds);
            for (size_t i = 0; i < std::min(took.size(), states.size()); ++i) {
                std::vector<float> own; for (const auto& t : took[i]) own.push_back(t.cpu);
                line(("  cpu of " + std::string(argv[6 + int(i)])).c_str(), own);
            }
            std::printf("  longest cpu block in instance %d (%s)\n", int(which), argv[6 + int(which % states.size())]);
        }
        long metered = 0;
        for (size_t i = 0; i < rigs.size(); ++i) metered += LikeApp::missesOf(*rigs[i]) - missesFrom[i];
        std::printf("  meter misses %.4f /inst/s\n", double(metered) / per);
        {
            auto& l = timercost::locks(); const std::lock_guard keep(l.mutex);
            for (const auto& [k, n] : l.misses) std::printf("  LOST to %s in %s:%d  %ld (%.4f /inst/s)\n", k.first ? "tail" : "engine", k.second.place, k.second.line, n, double(n) / per);
            for (const auto& [k, n] : l.spins) std::printf("  waited for %s in %s:%d  %ld\n", k.first ? "tail" : "engine", k.second.place, k.second.line, n);
            for (const auto& [k, h] : l.holds) std::printf("  held %s in %s:%d  %.3f /inst/s, mean %.1f us, max %.1f us\n", k.first ? "tail" : "engine", k.second.place, k.second.line, double(h.count) / per, 1e6 * h.seconds / double(h.count), 1e6 * h.longest);
        }
        long total = 0;
        std::vector<std::pair<long, std::string>> places;
        for (size_t line = 0; line < timercost::processorLookups.size(); ++line)
            if (const long n = timercost::processorLookups[line]) places.emplace_back(n, "PluginProcessor.cpp:" + std::to_string(line)), total += n;
        for (const auto& [place, n] : timercost::lookups()) places.emplace_back(n, juce::File(juce::CharPointer_UTF8(place.first)).getFileName().toStdString() + ":" + std::to_string(place.second)), total += n;
        std::ranges::sort(places, std::greater<>());
        std::printf("  by-name lookups %.1f /inst/s\n", double(total) / per);
        for (size_t i = 0; i < std::min<size_t>(30, places.size()); ++i) std::printf("    %-34s %9.2f\n", places[i].second.c_str(), double(places[i].first) / per);
        std::printf("  parameter writes per instance per s (main, other threads)\n");
        for (const auto& [name, n] : written)
            if (n.first || n.second) std::printf("    %-34s %9.3f %9.3f\n", name.c_str(), double(n.first) / per, double(n.second) / per);
        std::fflush(stdout);
    };
    restart();
    std::thread clock([&] {
        const auto sleep = [](double s) { std::this_thread::sleep_for(std::chrono::duration<double>(s)); };
        sleep(settle);
        juce::MessageManager::callAsync([&] { report("settling"); timercost::timing = false; restart(); });
        sleep(window);
        juce::MessageManager::callAsync([&] { report("counted, no clocks"); timercost::timing = true; restart(); });
        sleep(window);
        juce::MessageManager::callAsync([&] { report("with clocks"); juce::MessageManager::getInstance()->stopDispatchLoop(); });
    });
    juce::MessageManager::getInstance()->runDispatchLoop();
    clock.join(); run = false; audio.join(); if (rival.joinable()) rival.join();
    std::fflush(stdout);
    std::_Exit(0);
}
}  // namespace livewdf

