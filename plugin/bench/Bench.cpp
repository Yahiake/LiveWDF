#include "Bench.h"

#ifdef __GLIBC__
#include <sys/resource.h>
#include <time.h>

// Defining malloc here interposes it for the whole process, so JUCE's
// HeapBlock, which calls std::malloc rather than operator new, is counted too.
static thread_local long long tAllocs = 0;
extern "C" {
void* __libc_malloc(std::size_t);
void* __libc_calloc(std::size_t, std::size_t);
void* __libc_realloc(void*, std::size_t);
void* __libc_memalign(std::size_t, std::size_t);
void* malloc(std::size_t n) noexcept { ++tAllocs; return __libc_malloc(n); }
void* calloc(std::size_t k, std::size_t n) noexcept { ++tAllocs; return __libc_calloc(k, n); }
void* realloc(void* p, std::size_t n) noexcept { ++tAllocs; return __libc_realloc(p, n); }
void* aligned_alloc(std::size_t a, std::size_t n) noexcept { ++tAllocs; return __libc_memalign(a, n); }
}

ThreadUsage threadUsage() {
    timespec ts{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    rusage ru{};
    getrusage(RUSAGE_THREAD, &ru);
    return {ts.tv_sec * 1e9 + static_cast<double>(ts.tv_nsec), tAllocs, ru.ru_minflt + ru.ru_majflt, ru.ru_nivcsw};
}
#else
ThreadUsage threadUsage() { return {}; }
#endif

namespace livewdf {

bool appTimerThread = false;

// Pump the same capture, worker and callback installation used when playing.
bool waitForBenchmarkPlan(LiveWDFPluginProcessor& processor, juce::AudioBuffer<float>& block,
                          juce::MidiBuffer& midi, bool preview, bool report) {
    const char* mode = preview ? "Compiled Preview" : "Accurate";
    if (processor.dsp_.load() != LiveWDFPluginProcessor::Dsp::none)
        return true;
    // A preamp Lite before the exact power section splits the amp only once its options apply; the split's power
    // section then waits for its own plan below.
    processor.applyPendingCircuitOptions();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (std::chrono::steady_clock::now() < deadline) {
        if (!appTimerThread)
            processor.timerCallback();
        if (processor.pendingSettledTransfer_.load(std::memory_order_acquire)) {
            block.clear();
            processor.processBlock(block, midi);
        }
        // An amp on Lite in both sections solves nothing, so it has no plan to wait for.
        if (processor.powerAmpProfileActive_ && processor.liteOnly())
            return true;
        const bool installed = preview ? processor.previewPrepared_ || !processor.leftEngine_ :
            processor.leftEngine_->circuitPlanPrepared() && processor.rightEngine_->circuitPlanPrepared();
        if (installed) {
            if (report)
                std::printf("  %s worker installed\n", mode);
            return !processor.loopSplit_ || waitForBenchmarkPlan(*processor.slots_[chain::ampSlot], block, midi, preview, report);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    std::fprintf(stderr, "%s worker did not install within 30 s\n", mode);
    return false;
}

}  // namespace livewdf

const char* selectMode(livewdf::LiveWDFPluginProcessor& processor, BenchMode mode) {
    auto& params = processor.getAPVTS();
    params.getParameter("solve_quality")->setValueNotifyingHost(mode == BenchMode::Accurate ? 0.f : 1.f);
    return mode == BenchMode::Accurate ? "Accurate" : "Compiled Preview";
}

double setOversampling(livewdf::LiveWDFPluginProcessor& processor, int choice) {
    if (auto* param = processor.getAPVTS().getParameter("oversampling")) {
        param->setValueNotifyingHost(param->convertTo0to1(static_cast<float>(choice)));
    }
    return choice == 0 ? 1.0 : (choice == 1 ? 2.0 : (choice == 2 ? 4.0 : 8.0));
}

void setParameter(livewdf::LiveWDFPluginProcessor& processor, const char* id, float value) {
    if (std::string_view(id) == "sections_apart") {
        livewdf::sectionsApart::on = value > 0.5f;
        return;
    }
    // <slot>:<id> sets a parameter of that slot's own, such as its lite_block.
    if (std::string_view(id).substr(1).starts_with(':'))
        return setParameter(processor.slot(std::atoi(id)), id + 2, value);
    if (std::string_view(id).starts_with("switch_"))
        return processor.setSwitchGroupPosition(std::atoi(id + 7), static_cast<int>(value));
    auto* p = processor.getAPVTS().getParameter(id);
    if (!p) throw std::runtime_error(id);
    p->setValueNotifyingHost(p->convertTo0to1(value));
}

double calibrationRate = kSampleRate;

// What every calibration render sets before the circuit loads, and the levels it sets after.
void prepareCalibrationProcessor(livewdf::LiveWDFPluginProcessor& processor, bool livePreview, float section,
                                 bool powerAmpProfile, int blockSize) {
    const auto set = [&](const char* id, float value) { setParameter(processor, id, value); };
    processor.setNonRealtime(!livePreview);
    processor.paced_ = false;
    set("power_amp", section);
    for (const auto* id : livewdf::LiveWDFPluginProcessor::liteSwitches)
        set(id, powerAmpProfile ? 2.f : 0.f);
    set("export_4x", 0);
    set("accurate_export", 1);
    set("oversampling", 0);
    set("solve_quality", livePreview ? 1.f : 0.f);
    processor.setPlayConfigDetails(2, 2, calibrationRate, blockSize);
    processor.prepareToPlay(calibrationRate, blockSize);
}

void setCalibrationLevels(livewdf::LiveWDFPluginProcessor& processor, bool chainInput, bool chainOutput) {
    const auto set = [&](const char* id, float value) { setParameter(processor, id, value); };
    set("input_trim", 0);
    set("output_master", 0);
    set("mix", 100);
    set("match_output", chainOutput ? 0.f : 1.f);
    set("chain_input", chainInput ? 1.f : 0.f);
}
