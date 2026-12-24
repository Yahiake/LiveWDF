// LiveWDF_PluginBench plays the real LiveWDFPluginProcessor offline. main.cpp parses the command line, timing.cpp
// times processBlock() over a WAV (--wav), fit.cpp renders and fits Lites and their pools, engine.cpp
// holds the direct-engine audit, SPICE export and probes, checks.cpp the plugin checks, ui.cpp the UI snapshots.
#pragma once

#include "FactorySchematics.h"
#include "source/PluginProcessor.h"
#include "source/Calibration.h"
#include "source/LitePool.h"
#include "source/NumpyRandom.h"
#include "source/PluginEditor.h"
#include "source/SplitReverb.h"

#include "format/Calibrate.h"
#include "format/AcSource.h"
#include "format/Document.h"
#include "format/PortImpedance.h"
#include "compiler/Compiler.h"

#include <juce_audio_formats/juce_audio_formats.h>
#include <juce_audio_processors/juce_audio_processors.h>

#include <algorithm>
#include <atomic>
#include <barrier>
#include <bit>
#include <charconv>
#include <cctype>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <span>
#include <string_view>

struct ThreadUsage {
    double cpuNs = 0.0;
    long long allocs = 0;
    long long faults = 0;
    long long preemptions = 0;
};

ThreadUsage threadUsage();

namespace livewdf {

extern bool appTimerThread; // the plan waits leave the timers to it

// --like-app plays as the app does: the 10 Hz timers of the processor and its slots tick on a thread of their own, as the
// message thread ticks them (paced by the wall clock, offline by the audio rendered); the stored core speeds are loaded;
// the audio thread runs SCHED_FIFO at the priority PipeWire gives a JACK client and pins itself, so helpers pin beside it.
struct LikeApp {
    std::atomic<long long> rendered{0}, ticks{0}, early{0};
    std::atomic<bool> run{true};
    std::thread thread;
    bool ok = false;
    const double rate;
    // LIVEWDF_TICK_SYNC: the audio thread waits for every tick its rendering made due, so ticks land at fixed blocks.
    void sync() const {
        while (std::getenv("LIVEWDF_TICK_SYNC") && run && ticks < early + rendered / static_cast<long long>(rate * .1))
            std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    static void state(const LiveWDFPluginProcessor& p, const char* at) {
        std::printf("STATE %s: side %d left %d mix %.2f preampLight %d eqLight %d derived %d warps %d engine %d curveLite %d gated %d key %d job %d auto %d throw %d gen %u lite %d taken %d\n", at, p.sideState_.load(), p.sideLeft_.load(), p.sideMix_, p.preampLight_, p.eqLight_, p.eqDerived_, p.warps(), p.leftEngine_ != nullptr, p.curveLite_ != nullptr, p.gatedSwitchChanged_.load(), p.eqDerivedKey_.has_value(), p.eqJob_.valid(), p.autoFull_.load(), p.throwState_.load(), unsigned(p.engineGeneration_), p.litePlaying(), p.eqTaken_.second != nullptr);
    }
    static auto generation(const LiveWDFPluginProcessor& processor) { return processor.engineGeneration_; }
    static bool litePlays(const LiveWDFPluginProcessor& unit) { return unit.litePlaying() || (unit.voices_ && unit.voices_->lite()); }
    static void tick(LiveWDFPluginProcessor& processor) {
        processor.timerCallback();
    }
    static bool corrected(const LiveWDFPluginProcessor& unit) { return unit.warps() && unit.eqDerivedKey_ && !unit.eqJob_.valid(); }
    static void unmark(LiveWDFPluginProcessor& processor) { processor.preampLeft_->fitWarped = false; }
    static void keepAutoOnLite(LiveWDFPluginProcessor& processor) { processor.autoSettled_ = std::numeric_limits<long>::max(); }
    LikeApp(LiveWDFPluginProcessor& processor, double rate_, bool paced) : rate(rate_) {
        Calibration::start();
        while (Calibration::running())
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        // Started before the audio thread turns realtime, so it inherits normal priority as the message thread has.
        thread = std::thread([this, &processor, paced] {
            const auto began = std::chrono::steady_clock::now();
            int autoFull = 0;
            // Before the first block the clock ticks offline too, so the plans install from this thread as in the app.
            for (long long tick = 1; run; ++tick) {
                while (run && (paced || rendered == 0 ? std::chrono::steady_clock::now() < began + tick * std::chrono::milliseconds(100)
                                                      : rendered < static_cast<long long>(rate * .1 * static_cast<double>(tick - early))))
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                if (!run)
                    break;
                early += !paced && rendered == 0;
                LikeApp::tick(processor);
                ++ticks;
                // What Auto plays Full, two bits per chain unit as autoFull_ holds them, each time it changes.
                int full = 0;
                for (int unit = 0; unit < chain::cabUnit; ++unit)
                    full |= processor.slot(unit).autoFull_.load(std::memory_order_relaxed) << 2 * unit;
                if (std::exchange(autoFull, full) != full)
                    std::fprintf(stderr, "auto full %x at %.1f s\n", full, static_cast<double>(rendered) / rate);
            }
        });
        if (const sched_param param{83}; pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) != 0) {
            std::fprintf(stderr, "--like-app needs real-time priority: start the bench under chrt -f 83\n");
            return;
        }
        Calibration::noteAudioCpu(true);
        juce::String helpers;
        for (int i = 0; Calibration::helperCpu(i) >= 0; ++i)
            helpers << " " << Calibration::helperCpu(i);
        appTimerThread = true;
        std::printf("like-app: SCHED_FIFO 83, audio cpu %d, helper cpus%s\n", Calibration::audioCpu(), helpers.toRawUTF8());
        ok = true;
    }
    ~LikeApp() {
        run = false;
        thread.join();
        appTimerThread = false;
        std::fprintf(stderr, "like-app: %lld timer ticks\n", ticks.load());
    }
};

bool waitForBenchmarkPlan(LiveWDFPluginProcessor& processor, juce::AudioBuffer<float>& block,
                          juce::MidiBuffer& midi, bool preview, bool report = true);

}  // namespace livewdf

enum class BenchMode { Accurate, CompiledPreview };

const char* selectMode(livewdf::LiveWDFPluginProcessor& processor, BenchMode mode);
double setOversampling(livewdf::LiveWDFPluginProcessor& processor, int choice);
void setParameter(livewdf::LiveWDFPluginProcessor& processor, const char* id, float value);

extern double calibrationRate;
void prepareCalibrationProcessor(livewdf::LiveWDFPluginProcessor& processor, bool livePreview, float section,
                                 bool powerAmpProfile, int blockSize);
void setCalibrationLevels(livewdf::LiveWDFPluginProcessor& processor, bool chainInput, bool chainOutput);

constexpr double kSampleRate = 48000.0;
constexpr double kPi = 3.14159265358979323846;

// A mode named by the word after the circuit, or by the first word when it takes no circuit; argc as main gets it.
struct BenchCommand {
    std::string_view flag;
    bool circuit;
    int minArgc, maxArgc;
    int (*run)(const juce::File& circuit, int argc, char** argv);
};

inline int ok(bool passed) { return passed ? 0 : 1; }

std::span<const BenchCommand> checkCommands();
std::span<const BenchCommand> fitCommands();
std::span<const BenchCommand> engineCommands();
std::span<const BenchCommand> uiCommands();

struct WavOptions {
    juce::File wav;
    int blockSize = 128;
    BenchMode mode = BenchMode::CompiledPreview;
    bool powerProfile = true, timedFallback = true, paced = false, likeApp = false, slotCosts = false, rightChannel = false;
    std::vector<std::pair<int, juce::File>> slots;
    std::vector<std::pair<juce::String, float>> settings;
    juce::String seriesPath, expectPath;
    juce::MidiBuffer notes;
    int forceFallbackEvery = 0;
    std::set<int> forceFallbackAt; // block starts
};

int runWav(const juce::File& file, const WavOptions& options);
