#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>

namespace livewdf {

/// A Neural Amp Modeler capture (.nam) played as a chain device. NeuralAmpModelerCore reads the file and plays it, with
/// TONE3000's engine for the standard A2 shapes, at the file's own rate; at another host rate it sits in the official
/// plugin's Lanczos resampler. Everything but process() allocates, so it is made and dropped off the audio thread.
class NamPlayer {
public:
    static constexpr std::int64_t maxBytes = 64 << 20;
    /// Throws std::runtime_error saying what is wrong with a file that is not a capture this player can check and play.
    NamPlayer(std::string_view bytes, double hostRate);
    ~NamPlayer();

    /// FNV-1a of a file's bytes in hex: a capture's name in the captures folder and in a saved rig.
    static std::string hashOf(std::string_view bytes) {
        std::uint64_t hash = 14695981039346656037ull;
        for (const char c : bytes)
            hash = (hash ^ static_cast<unsigned char>(c)) * 1099511628211ull;
        std::string hex(16, '0');
        for (int i = 15; i >= 0; --i, hash >>= 4)
            hex[static_cast<size_t>(i)] = "0123456789abcdef"[hash & 15];
        return hex;
    }

    /// `in` to `out` (they may be the same), any count, gains linear. The file's input_level_dbu and output_level_dbu
    /// meet the chain at `voltsPerFullScale`, the peak volts of a full-scale sample at the slot; a file without them plays
    /// its samples as they are. A sample that comes out not finite plays as silence and marks the player poisoned.
    /// Allocates nothing.
    void process(const float* in, float* out, int count, float inputGain, float outputGain, double voltsPerFullScale) noexcept;
    /// Host-rate samples the resampler delays the sound by: 0 at the file's own rate.
    int latency() const noexcept { return latency_; }
    double hostRate() const noexcept { return hostRate_; }
    /// Microseconds this thread took per 128-sample host block, timed after loading.
    double blockMicros() const noexcept { return blockMicros_; }
    /// Its state holds a value that is not finite; only a new player plays it again.
    bool poisoned() const noexcept { return poisoned_.load(std::memory_order_relaxed); }

private:
    struct Model;
    std::unique_ptr<Model> model_;
    double hostRate_, blockMicros_ = 0.;
    int latency_ = 0;
    std::atomic<bool> poisoned_{false};
};

} // namespace livewdf
