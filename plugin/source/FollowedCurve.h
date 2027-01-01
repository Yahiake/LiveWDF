#pragma once

#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include <juce_core/juce_core.h>

#include "LiteFit.h"
#include "Snapshot.h"

namespace livewdf {

/// One idle-priority thread for the curves of every instance in the process.
class CurveThread {
public:
    ~CurveThread() {
        {
            const std::lock_guard lock(mutex_);
            jobs_.clear();
            stop_ = true;
        }
        wake_.notify_one();
        thread_.join();
    }
    void add(std::function<void()> job) {
        {
            const std::lock_guard lock(mutex_);
            jobs_.push_back(std::move(job));
        }
        wake_.notify_one();
    }

private:
    void run() {
        litefit::lowerThreadPriority();
        for (std::unique_lock lock(mutex_);;) {
            wake_.wait(lock, [this] { return stop_ || !jobs_.empty(); });
            if (stop_)
                return;
            const auto job = std::move(jobs_.front());
            jobs_.pop_front();
            lock.unlock();
            job();
            lock.lock();
        }
    }
    std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<std::function<void()>> jobs_;
    bool stop_ = false;
    std::thread thread_{[this] { run(); }};
};

/// A curve that follows the controls only while a host asks for it.
template <class Curve>
class FollowedCurve {
public:
    ~FollowedCurve() { drop(); }

    std::uint32_t read(Curve& curve) noexcept {
        asked_.store(true, std::memory_order_relaxed);
        Shown shown;
        const auto version = shown_.read(shown);
        if (version == 0 || shown.none)
            return 0;
        curve = shown.curve;
        return version;
    }
    /// Shows a finished job's curve. True when the next one may start: a host asked, none runs and the last was a frame ago.
    bool due() {
        const std::lock_guard lock(mutex_);
        if (job_ && !job_->done.load(std::memory_order_acquire))
            return false;
        if (job_)
            shown_.publish({job_->curve.value_or(Curve{}), !job_->curve});
        job_.reset();
        const auto now = std::chrono::steady_clock::now();
        if (now < nextAt_ || !asked_.exchange(false, std::memory_order_relaxed))
            return false;
        nextAt_ = now + std::chrono::milliseconds(16);
        return true;
    }
    bool runs() const noexcept { return job_ != nullptr; }
    bool waits() const noexcept { return runs() || asked_.load(std::memory_order_relaxed); }
    bool moved(std::vector<double> key) {
        const std::lock_guard lock(mutex_);
        if (key == key_)
            return false;
        key_ = std::move(key);
        return true;
    }
    /// `compute(cancelled)` returns the curve, or none; it owns what it reads, as it may outlive the instance.
    void start(auto compute) {
        const std::lock_guard lock(mutex_);
        if (!thread_)
            thread_.emplace();
        job_ = std::make_shared<Job>();
        (*thread_)->add([job = job_, compute = std::move(compute)]() mutable {
            if (!job->cancelled)
                job->curve = compute(std::as_const(job->cancelled));
            job->done.store(true, std::memory_order_release);
        });
    }
    void drop() {
        const std::lock_guard lock(mutex_);
        if (job_)
            job_->cancelled = true;
        job_.reset();
        key_.clear();
        shown_.publish({Curve{}, true});
    }

private:
    struct Job {
        std::atomic<bool> cancelled{false}, done{false};
        std::optional<Curve> curve;
    };
    struct Shown { Curve curve; std::uint32_t none; };
    std::mutex mutex_;
    std::atomic<bool> asked_{false};
    std::chrono::steady_clock::time_point nextAt_{};
    std::vector<double> key_;
    std::shared_ptr<Job> job_;
    Snapshot<Shown> shown_;
    std::optional<juce::SharedResourcePointer<CurveThread>> thread_;
};

} // namespace livewdf
