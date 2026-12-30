#pragma once

#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include <juce_core/juce_core.h>

#include "BlockWorker.h"

namespace livewdf {

/// The process's one thread that follows moving knobs. It sleeps until `wake`, then looks every few milliseconds until
/// nothing has moved for a while.
class KnobThread {
public:
    ~KnobThread() {
        stop_ = true;
        wake();
        if (thread_.joinable())
            thread_.join();
    }
    /// From any thread, the audio thread too: it never locks, and only the first call since the last look wakes the thread.
    void wake() noexcept {
        if (woken_.exchange(1, std::memory_order_acq_rel) == 0)
            wakeOne(woken_);
    }
    std::uint32_t wakes() const noexcept { return wakes_.load(std::memory_order_relaxed); }

private:
    friend class KnobWatch;
    void add(const std::function<bool()>& look) {
        const std::lock_guard lock(looksMutex_);
        looks_.push_back(&look);
        if (!thread_.joinable())
            thread_ = std::thread([this] { run(); });
    }
    void remove(const std::function<bool()>& look) {
        const std::lock_guard lock(looksMutex_);
        std::erase(looks_, &look);
    }
    void run() {
        using Clock = std::chrono::steady_clock;
        for (auto until = Clock::time_point{};;) {
            if (Clock::now() < until)
                std::this_thread::sleep_for(std::chrono::milliseconds(4));
            else
                sleepWhile(woken_, 0);
            bool moving = woken_.exchange(0, std::memory_order_acq_rel) != 0;
            if (stop_)
                return;
            wakes_.fetch_add(1, std::memory_order_relaxed);
            const std::lock_guard lock(looksMutex_);
            for (const auto* look : looks_)
                moving |= (*look)();
            if (moving)
                until = Clock::now() + std::chrono::milliseconds(200);
        }
    }
    std::mutex looksMutex_;
    std::vector<const std::function<bool()>*> looks_;
    std::atomic<int> woken_{0};
    std::atomic<bool> stop_{false};
    std::atomic<std::uint32_t> wakes_{0};
    std::thread thread_;
};

/// While it lives, the thread calls `look`, which returns whether a knob moved or its result is still due.
class KnobWatch {
public:
    explicit KnobWatch(std::function<bool()> look) : look_(std::move(look)) { thread_->add(look_); }
    ~KnobWatch() { thread_->remove(look_); }
    KnobWatch(const KnobWatch&) = delete;
    KnobWatch& operator=(const KnobWatch&) = delete;

private:
    const std::function<bool()> look_;
    juce::SharedResourcePointer<KnobThread> thread_;
};

} // namespace livewdf
