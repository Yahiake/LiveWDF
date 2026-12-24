#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include <juce_core/juce_core.h>

namespace livewdf {

/// The process's one thread that follows moving knobs. It sleeps until `wake`, then looks every few milliseconds until
/// nothing has moved for a while.
class KnobThread {
public:
    ~KnobThread() {
        {
            const std::lock_guard lock(mutex_);
            stop_ = true;
        }
        wake_.notify_one();
        if (thread_.joinable())
            thread_.join();
    }
    /// Never from a thread that plays audio.
    void wake() {
        {
            const std::lock_guard lock(mutex_);
            woken_ = true;
        }
        wake_.notify_one();
    }
    /// Set by every thread that plays a block, for good: a wrapper hands over the host's automation on that thread before
    /// the block, so being inside one does not tell.
    static bool& playsAudio() noexcept {
        thread_local bool plays = false;
        return plays;
    }
    std::uint32_t wakes() const noexcept { return wakes_.load(std::memory_order_relaxed); }

private:
    friend class KnobWatch;
    void add(const std::function<bool()>& look) {
        const std::lock_guard lock(mutex_);
        looks_.push_back(&look);
        if (!thread_.joinable())
            thread_ = std::thread([this] { run(); });
    }
    void remove(const std::function<bool()>& look) {
        const std::lock_guard lock(mutex_);
        std::erase(looks_, &look);
    }
    void run() {
        using Clock = std::chrono::steady_clock;
        std::unique_lock lock(mutex_);
        const auto called = [this] { return stop_ || woken_; };
        for (auto until = Clock::time_point{}; !stop_;) {
            if (Clock::now() < until)
                wake_.wait_for(lock, std::chrono::milliseconds(4), called);
            else
                wake_.wait(lock, called);
            wakes_.fetch_add(1, std::memory_order_relaxed);
            bool moving = std::exchange(woken_, false);
            for (const auto* look : looks_)
                moving |= (*look)();
            if (moving)
                until = Clock::now() + std::chrono::milliseconds(200);
        }
    }
    std::mutex mutex_;
    std::condition_variable wake_;
    std::vector<const std::function<bool()>*> looks_;
    bool woken_ = false, stop_ = false;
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
