#pragma once
// Temporary diagnosis (diag/timer-cost): counts what the message thread does per tick. Never merged.
#include <juce_audio_processors/juce_audio_processors.h>
#include <array>
#include <atomic>
#include <algorithm>
#include <chrono>
#include <mutex>
#include <map>
#include <source_location>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <compare>
#include <vector>
#include <time.h>
namespace timercost {
inline thread_local bool messageThread = false;
inline bool timing = false;
inline int alive = 0;
inline double cpu() { timespec t; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t); return double(t.tv_sec) + 1e-9 * double(t.tv_nsec); }
struct Entry { const char* name = ""; long calls = 0; double seconds = 0.; };
inline std::array<Entry, 256> table{};
inline std::atomic<int> used{0};
inline std::span<Entry> entries() { return {table.data(), size_t(used.load())}; }
inline int id(const char* name) { const int at = used++; table[size_t(at)].name = name; return at; } // any thread
inline thread_local bool audioThread = false;
inline std::array<float, 256> blockUs{}; // the audio thread's, inclusive
inline thread_local const char* place = "?"; // the scope a thread is in, for the lock holders
struct Scope {
    int at; double from = 0.; const char* outer; int audioAt = -1; std::chrono::steady_clock::time_point began;
    explicit Scope(int i) : at(messageThread ? i : -1), outer(std::exchange(place, table[size_t(i)].name)) { if (at >= 0) { ++table[size_t(at)].calls; if (timing) from = cpu(); } if (audioThread) began = std::chrono::steady_clock::now(), audioAt = i; }
    ~Scope() { place = outer; if (audioAt >= 0) blockUs[size_t(audioAt)] += std::chrono::duration<float, std::micro>(std::chrono::steady_clock::now() - began).count(); if (at >= 0 && from > 0.) table[size_t(at)].seconds += cpu() - from; }
};
inline std::map<std::pair<const char*, unsigned>, long>& lookups() { static std::map<std::pair<const char*, unsigned>, long> all; return all; }
inline std::array<long, 8192> processorLookups{};
inline void lookup(const std::source_location& at) {
    if (!messageThread) return;
    static const char* processor = nullptr;
    if (at.file_name() != processor) {
        if (processor == nullptr && std::string_view(at.file_name()).ends_with("PluginProcessor.cpp")) processor = at.file_name();
        else { ++lookups()[{at.file_name(), at.line()}]; return; }
    }
    ++processorLookups[at.line() & 8191];
}
inline thread_local int lockLine = 0;
struct Holder { const char* place = "nobody"; int line = 0; auto operator<=>(const Holder&) const = default; };
struct Hold { long count = 0; double seconds = 0., longest = 0.; };
struct Locks {
    std::mutex mutex;
    std::map<std::pair<bool, Holder>, Hold> holds; // by tail or engine
    std::map<std::pair<bool, Holder>, long> misses, spins;
};
inline Locks& locks() { static Locks all; return all; }
// The two locks a block try-locks: who holds one off the audio thread, for how long, and who a missed block lost to.
struct Held {
    explicit Held(bool isTail) : tail(isTail) {}
    void lock() { mutex.lock(); took(); }
    bool try_lock() {
        const Holder now{at.load(std::memory_order_relaxed), line.load(std::memory_order_relaxed)};
        if (mutex.try_lock()) { took(); return true; }
        if (audioThread) { seen = now; if (tail) miss(); }
        return false;
    }
    void unlock() {
        if (!audioThread) {
            const Holder holder{at.load(std::memory_order_relaxed), line.load(std::memory_order_relaxed)};
            const double held = std::chrono::duration<double>(std::chrono::steady_clock::now() - from).count();
            at = "released"; mutex.unlock();
            const std::lock_guard keep(locks().mutex);
            auto& hold = locks().holds[{tail, holder}];
            ++hold.count, hold.seconds += held, hold.longest = std::max(hold.longest, held);
        } else { at = "released"; mutex.unlock(); }
    }
    void miss() const { const std::lock_guard keep(locks().mutex); ++locks().misses[{tail, seen}]; }
    void spun() const { const std::lock_guard keep(locks().mutex); ++locks().spins[{tail, seen}]; }
    void took() {
        at = audioThread ? "audio" : place; line = audioThread ? 0 : std::exchange(lockLine, 0);
        if (!audioThread) from = std::chrono::steady_clock::now();
    }
    static inline thread_local Holder seen;
    std::mutex mutex;
    const bool tail;
    std::atomic<const char*> at{"nobody"};
    std::atomic<int> line{0};
    std::chrono::steady_clock::time_point from;
};
inline thread_local std::chrono::steady_clock::time_point lapFrom;
inline void lap(const char* name) {
    const auto now = std::chrono::steady_clock::now();
    const double took = std::chrono::duration<double>(now - lapFrom).count();
    { const std::lock_guard keep(locks().mutex); auto& h = locks().holds[{false, {name, 0}}]; ++h.count, h.seconds += took, h.longest = std::max(h.longest, took); }
    lapFrom = std::chrono::steady_clock::now();
}
// Reaches the private flush without a virtual call.
template <typename Tag, typename Tag::type member> struct Rob { friend typename Tag::type rob(Tag) { return member; } };
struct Flush { using type = bool (juce::AudioProcessorValueTreeState::*)(); friend type rob(Flush); };
template struct Rob<Flush, &juce::AudioProcessorValueTreeState::flushParameterValuesToValueTree>;
struct Apvts : juce::AudioProcessorValueTreeState {
    template <typename... A> explicit Apvts(A&&... a) : juce::AudioProcessorValueTreeState(std::forward<A>(a)...) { ++alive; }
    ~Apvts() override { --alive; }
    juce::RangedAudioParameter* getParameter(juce::StringRef name, std::source_location at = std::source_location::current()) const noexcept {
        lookup(at); return juce::AudioProcessorValueTreeState::getParameter(name); }
    std::atomic<float>* getRawParameterValue(juce::StringRef name, std::source_location at = std::source_location::current()) const noexcept {
        lookup(at); return juce::AudioProcessorValueTreeState::getRawParameterValue(name); }
    // As JUCE's own, counted.
    void timerCallback() override {
        static const int flush = id("APVTS flush"), updated = id("APVTS flush that found a change");
        bool any;
        { Scope scope(flush); any = (this->*rob(Flush{}))(); }
        if (any) Scope count(updated);
        auto& timer = (juce::Timer&)*this;
        timer.startTimer(any ? 20 : juce::jlimit(50, 500, timer.getTimerInterval() + 20));
    }
};
}
#define TIMERCOST(name) static const int timercostId = timercost::id(name); const timercost::Scope timercostScope(timercostId);
