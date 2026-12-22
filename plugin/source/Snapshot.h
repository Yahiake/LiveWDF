#pragma once

#include <array>
#include <atomic>
#include <bit>
#include <chrono>
#include <cstdint>
#include <future>
#include <optional>
#include <vector>

namespace livewdf {

/// A value one thread publishes and any other copies, without a lock on either side: a seqlock (Boehm, "Can seqlocks get
/// along with programming language memory models?", 2012), where a copy a write crossed is taken again.
template <class T>
class Snapshot {
    using Words = std::array<std::uint32_t, sizeof(T) / sizeof(std::uint32_t)>;

public:
    void publish(const T& value) noexcept {
        const auto version = version_.load(std::memory_order_relaxed);
        version_.store(version + 1, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        const auto words = std::bit_cast<Words>(value);
        for (size_t i = 0; i < words.size(); ++i)
            words_[i].store(words[i], std::memory_order_relaxed);
        version_.store(version + 2, std::memory_order_release);
    }
    /// The version copied, 0 before the first.
    std::uint32_t read(T& value) const noexcept {
        for (Words words;;) {
            const auto version = version_.load(std::memory_order_acquire);
            for (size_t i = 0; i < words.size(); ++i)
                words[i] = words_[i].load(std::memory_order_relaxed);
            std::atomic_thread_fence(std::memory_order_acquire);
            if (version % 2 == 0 && version_.load(std::memory_order_relaxed) == version) {
                value = std::bit_cast<T>(words);
                return version;
            }
        }
    }

private:
    std::array<std::atomic<std::uint32_t>, std::tuple_size_v<Words>> words_{};
    std::atomic<std::uint32_t> version_{0};
};

/// A curve kept at the current controls by jobs of its own while someone asks for it.
template <class Curve>
class FollowedCurve {
public:
    /// The curve's version, 0 while there is none.
    std::uint32_t read(Curve& curve) noexcept {
        asked_.store(true, std::memory_order_relaxed);
        Shown shown;
        const auto version = shown_.read(shown);
        if (version == 0 || shown.none)
            return 0;
        curve = shown.curve;
        return version;
    }
    /// The timer's: publishes a finished job, and says whether the next may start.
    bool due() {
        if (job_.valid()) {
            if (job_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
                return false;
            const auto curve = job_.get();
            shown_.publish({curve.value_or(Curve{}), !curve});
        }
        return asked_.exchange(false, std::memory_order_relaxed);
    }
    void follow(std::vector<double> key, auto&& job) {
        if (key == key_)
            return;
        key_ = std::move(key);
        job_ = std::async(std::launch::async, std::forward<decltype(job)>(job));
    }

private:
    struct Shown { Curve curve; std::uint32_t none; };
    std::atomic<bool> asked_{false};
    std::vector<double> key_;
    std::future<std::optional<Curve>> job_;
    Snapshot<Shown> shown_;
};

} // namespace livewdf
