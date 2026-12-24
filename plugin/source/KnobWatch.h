#pragma once

#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

#include <juce_core/juce_core.h>

namespace livewdf {

/// Calls `look` every few milliseconds, off the audio thread, for as long as it lives. All of the process's share one
/// thread, which sleeps while there are none. A knob the host moves on the audio thread can wake nobody, so it is looked for.
class KnobWatch {
public:
    explicit KnobWatch(std::function<void()> look) : look_(std::move(look)) { thread_->add(*this); }
    ~KnobWatch() { thread_->remove(*this); }
    KnobWatch(const KnobWatch&) = delete;
    KnobWatch& operator=(const KnobWatch&) = delete;

private:
    class Thread {
    public:
        ~Thread() {
            {
                const std::lock_guard lock(mutex_);
                stop_ = true;
            }
            wake_.notify_one();
            thread_.join();
        }
        void add(KnobWatch& watch) {
            {
                const std::lock_guard lock(mutex_);
                watches_.push_back(&watch);
            }
            wake_.notify_one();
        }
        void remove(KnobWatch& watch) {
            const std::lock_guard lock(mutex_);
            std::erase(watches_, &watch);
        }

    private:
        void run() {
            for (std::unique_lock lock(mutex_);;) {
                wake_.wait(lock, [this] { return stop_ || !watches_.empty(); });
                if (stop_)
                    return;
                for (const auto* watch : watches_)
                    watch->look_();
                wake_.wait_for(lock, std::chrono::milliseconds(4), [this] { return stop_; });
            }
        }
        std::mutex mutex_;
        std::condition_variable wake_;
        std::vector<KnobWatch*> watches_;
        bool stop_ = false;
        std::thread thread_{[this] { run(); }};
    };
    std::function<void()> look_;
    juce::SharedResourcePointer<Thread> thread_;
};

} // namespace livewdf
