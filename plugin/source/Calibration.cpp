#include "Calibration.h"

#include "ChainSlots.h"
#include "FactorySchematics.h"
#include "format/Document.h"
#include "format/PortImpedance.h"
#include "wdf/Engine.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>
#include <vector>
#if JUCE_WINDOWS
#define NOMINMAX
#include <windows.h>
#else
#include <pthread.h>
#include <sched.h>
#include <utility>
#endif
#if JUCE_LINUX
#include <sys/prctl.h>
#endif

namespace livewdf {

namespace {

// The JCM800 preamp on a loud sine, timed per 128-sample block on a warm fast core of the machine the cost table
// was measured on (a Core Ultra 7 155H).
constexpr double referenceUs = 258.0;
constexpr int blockSize = 128, blocks = 150;

// The fastest of five short runs: the table's p99.9 already holds the spikes, and a run the player's audio or
// the scheduler slowed down would count them twice.
double microsPerBlock(const wdf::LiveWDFDocument& document) {
    const auto circuit = wdf::circuitWithPortImpedances(document);
    wdf::Engine engine(circuit, 48000.);
    const auto input = std::ranges::find(circuit.src, document.inputId(), &wdf::Src::name);
    if (input == circuit.src.end())
        return 0.;
    auto sources = engine.dcValues();
    const auto at = static_cast<size_t>(input - circuit.src.begin());
    double fastest = std::numeric_limits<double>::max();
    for (int run = 0; run < 5; ++run) {
        const auto begin = std::chrono::steady_clock::now();
        for (int sample = 0; sample < blockSize * blocks; ++sample) {
            sources[at] = document.inputVoltsPerFullScale() * .5 * std::sin(.05 * sample);
            engine.step(sources);
        }
        fastest = std::min(fastest, std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count() / blocks);
    }
    return fastest;
}

// The first logical cpu of `cpu`'s physical core, so siblings count once.
int core(int cpu) {
    const auto siblings = juce::File("/sys/devices/system/cpu/cpu" + juce::String(cpu) + "/topology/thread_siblings_list");
    return siblings.existsAsFile() ? siblings.loadFileAsString().getIntValue() : cpu;
}

int currentCpu() noexcept {
#if JUCE_WINDOWS
    return static_cast<int>(GetCurrentProcessorNumber());
#elif JUCE_LINUX || JUCE_ANDROID
    return sched_getcpu();
#else
    return -1;
#endif
}

std::thread::native_handle_type selfHandle() noexcept {
#if JUCE_WINDOWS
    return GetCurrentThread();
#else
    return pthread_self();
#endif
}

// The stored speeds, none when they were measured against another reference.
juce::StringArray speeds(const juce::File& store) {
    auto saved = juce::StringArray::fromTokens(store.loadFileAsString(), false);
    if (saved.isEmpty() || saved[0] != juce::String(referenceUs))
        return {};
    saved.remove(0);
    return saved;
}

// How big the OS says a core is: its capacity, then whether it is an Intel hybrid performance core; 0 when unknown.
int performance(int cpu) {
#if JUCE_LINUX || JUCE_ANDROID
    int score = juce::File("/sys/devices/system/cpu/cpu" + juce::String(cpu) + "/cpu_capacity").loadFileAsString().getIntValue() * 2;
    for (const auto& range : juce::StringArray::fromTokens(juce::File("/sys/devices/cpu_core/cpus").loadFileAsString(), ",", ""))
        if (cpu >= range.getIntValue() && cpu <= range.fromLastOccurrenceOf("-", false, false).getIntValue())
            score |= 1;
    return score;
#else
    juce::ignoreUnused(cpu);
    return 0;
#endif
}

std::array<std::atomic<int>, 64> performances{};

} // namespace

// Speeds within 5% of the fastest are noise, so among those the OS's performance cores come first, then the lowest
// number; slower cores by speed.
bool Calibration::before(int a, int b) noexcept {
    const double fast = factor() * 1.05, speedA = factor(a), speedB = factor(b);
    if ((speedA <= fast) != (speedB <= fast) || speedA > fast)
        return speedA < speedB;
    const int bigA = performances[static_cast<size_t>(a)].load(std::memory_order_relaxed), bigB = performances[static_cast<size_t>(b)].load(std::memory_order_relaxed);
    return bigA != bigB ? bigA > bigB : a < b;
}

juce::File Calibration::store() {
    return juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory)
        .getChildFile("LiveWDF").getChildFile("core-speeds.txt");
}

double Calibration::factor(int cpu) noexcept {
    if (cpu >= 0 && cpu < static_cast<int>(factors_.size()))
        if (const double own = factors_[static_cast<size_t>(cpu)].load(std::memory_order_relaxed); own > 0.)
            return own;
    double slowest = 0.;
    for (const auto& speed : factors_)
        slowest = std::max(slowest, speed.load(std::memory_order_relaxed));
    return slowest > 0. ? slowest : 1.;
}

double Calibration::factor() noexcept {
    double fastest = 0.;
    for (const auto& speed : factors_)
        if (const double own = speed.load(std::memory_order_relaxed); own > 0. && (fastest == 0. || own < fastest))
            fastest = own;
    return fastest > 0. ? fastest : 1.;
}

int Calibration::threads() noexcept {
    return static_cast<int>(std::ranges::count_if(factors_, [](const auto& speed) { return speed.load(std::memory_order_relaxed) > 0.; }));
}

int Calibration::helperCpu(int index) noexcept {
    std::array<int, std::tuple_size_v<decltype(factors_)>> cpus{};
    int count = 0;
    const int audio = audioCpu() >= 0 ? core(audioCpu()) : -1;
    for (int cpu = 0; cpu < static_cast<int>(factors_.size()); ++cpu)
        if (factors_[static_cast<size_t>(cpu)].load(std::memory_order_relaxed) > 0. && cpu != audio)
            cpus[static_cast<size_t>(count++)] = cpu;
    std::sort(cpus.begin(), cpus.begin() + count, before);
    return index < count ? cpus[static_cast<size_t>(index)] : -1;
}

bool Calibration::pin(std::thread::native_handle_type thread, int cpu) noexcept {
    if (cpu < 0)
        return false;
#if JUCE_WINDOWS
    return SetThreadAffinityMask(thread, DWORD_PTR(1) << cpu) != 0;
#elif JUCE_LINUX || JUCE_ANDROID
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
   #if JUCE_ANDROID
    return sched_setaffinity(pthread_gettid_np(thread), sizeof(set), &set) == 0;
   #else
    return pthread_setaffinity_np(thread, sizeof(set), &set) == 0;
   #endif
#else
    juce::ignoreUnused(thread);
    return false;
#endif
}

namespace {
thread_local bool noted = false;

#if JUCE_ANDROID
// The fast class, with the next class when the fast class is one core.
void pinFast() noexcept {
    int top = 0, next = 0, topCores = 0;
    for (const auto& performance : performances) {
        const int score = performance.load(std::memory_order_relaxed);
        if (score > top) {
            next = std::exchange(top, score);
            topCores = 1;
        } else if (score == top) {
            ++topCores;
        } else if (score > next) {
            next = score;
        }
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    for (int cpu = 0; cpu < static_cast<int>(performances.size()); ++cpu)
        if (const int score = performances[static_cast<size_t>(cpu)].load(std::memory_order_relaxed);
            score > 0 && (score == top || (topCores == 1 && score == next)))
            CPU_SET(cpu, &set);
    if (top > 0)
        sched_setaffinity(0, sizeof(set), &set);
}
#endif
}

bool Calibration::notedHere() noexcept {
    return noted;
}

void Calibration::noteAudioCpu(bool ownApp) noexcept {
    noted = true;
    int cpu = currentCpu();
#if JUCE_ANDROID
    // There the best core is shared with the UI, which can preempt the audio thread; helpers are not pinned.
    if (ownApp)
        pinFast();
#else
    // One core, not the fast class: helpers are pinned to the other fast cores, and an audio thread the scheduler
    // moved onto a helper's core would spin there and starve the stage it waits for.
    int best = -1;
    for (int own = 0; own < static_cast<int>(factors_.size()); ++own)
        if (factors_[static_cast<size_t>(own)].load(std::memory_order_relaxed) > 0. && (best < 0 || before(own, best)))
            best = own;
    if (ownApp && pin(selfHandle(), best))
        cpu = best;
#endif
    audioCpu_.store(cpu, std::memory_order_relaxed);
#if JUCE_LINUX && defined(PR_SCHED_CORE_SCOPE_THREAD)
    // Other programs on this core's hyperthread sibling slow the audio thread; a cookie of its own keeps them off while
    // it runs. Thread scope, so our UI and loaders still share the sibling; helpers get the cookie on their first job.
    if (ownApp)
        prctl(PR_SCHED_CORE, PR_SCHED_CORE_CREATE, 0, PR_SCHED_CORE_SCOPE_THREAD, 0);
#endif
}

void Calibration::start(bool again) {
    if (running())
        return;
    for (int cpu = 0; cpu < static_cast<int>(performances.size()); ++cpu)
        performances[static_cast<size_t>(cpu)].store(performance(cpu), std::memory_order_relaxed);
    if (const auto saved = speeds(store());
        !again && !saved.isEmpty() && saved.size() <= static_cast<int>(factors_.size())) {
        for (int i = 0; i < saved.size(); ++i)
            factors_[static_cast<size_t>(i)].store(saved[i].getDoubleValue());
        return;
    }
    // Set only while measuring: the audio thread goes silent for it.
    if (running_.exchange(true))
        return;
    std::thread([] {
        measure();
        running_.store(false);
    }).detach();
}

void Calibration::measure() {
    wdf::LiveWDFDocument full, preamp;
    std::string error;
    const auto file = FactorySchematics::folder().getChildFile("amps").getChildFile("Marshall JCM800 2203 - High Input.livewdf");
    if (!FactorySchematics::ensureInstalled().wasOk() || !full.loadFromFile(file.getFullPathName().toStdString(), error)
        || !full.makePreampDocument(preamp, error))
        return;
    // A core counts when it plays the preamp, a typical stage, within a helper's share of a 128-sample block.
    const auto speed = [&] {
        const double us = microsPerBlock(preamp);
        return us > 0. && us <= chain::helperShare * blockSize * 1.0e6 / 48000. ? us / referenceUs : 0.;
    };
    std::array<double, std::tuple_size_v<decltype(factors_)>> measured{};
    const int cpus = std::min(static_cast<int>(std::thread::hardware_concurrency()), static_cast<int>(measured.size()));
    bool pinned = false;
#if JUCE_LINUX || JUCE_ANDROID
    // Only the cores this process may use, such as a taskset leaves it.
    cpu_set_t allowed;
    const auto mayUse = [&](int cpu) { return CPU_ISSET(cpu, &allowed); };
    if (sched_getaffinity(0, sizeof(allowed), &allowed) != 0)
        return;
#else
    const auto mayUse = [](int) { return true; };
#endif
    for (int cpu = 0; cpu < cpus; ++cpu)
        if (core(cpu) == cpu && mayUse(cpu) && pin(selfHandle(), cpu)) {
            pinned = true;
            measured[static_cast<size_t>(cpu)] = speed();
        }
    // Where threads cannot be pinned, half the hardware threads run side by side and all count at the slowest speed.
    if (!pinned) {
        const int candidates = std::clamp(cpus / 2, 1, 16);
        std::vector<double> together(static_cast<size_t>(candidates));
        std::vector<std::thread> workers;
        for (int i = 0; i < candidates; ++i)
            workers.emplace_back([&, i] { together[static_cast<size_t>(i)] = speed(); });
        for (auto& worker : workers)
            worker.join();
        if (std::ranges::find(together, 0.) == together.end())
            std::fill_n(measured.begin(), candidates, std::ranges::max(together));
    }
    // Each core keeps its best run, and a run whose fastest core is well behind the stored fastest ran on a loaded
    // machine and counts not at all, so a busy moment can never make the machine look slower.
    const auto before = speeds(store());
    decltype(measured) stored{};
    for (size_t cpu = 0; cpu < stored.size(); ++cpu)
        stored[cpu] = before[static_cast<int>(cpu)].getDoubleValue();
    const auto fastest = [](const auto& factors) {
        double best = std::numeric_limits<double>::infinity();
        for (const double own : factors)
            if (own > 0.)
                best = std::min(best, own);
        return best;
    };
    const bool loaded = fastest(measured) > 1.3 * fastest(stored);
    juce::StringArray saved{juce::String(referenceUs)};
    for (size_t cpu = 0; cpu < measured.size(); ++cpu) {
        const double old = stored[cpu];
        const double best = loaded || (old > 0. && (measured[cpu] <= 0. || old < measured[cpu])) ? old : measured[cpu];
        factors_[cpu].store(best, std::memory_order_relaxed);
        saved.add(juce::String(best));
    }
    store().create();
    store().replaceWithText(saved.joinIntoString(" "));
}

} // namespace livewdf
