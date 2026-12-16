#pragma once

#include <filesystem>
#include <memory>
#include <string>

namespace livewdf {

/// A Neural Amp Modeler capture (.nam) played as a chain device. NeuralAmpModelerCore reads the file and plays it, with
/// TONE3000's engine for the standard A2 shapes, at the file's own rate; at another host rate it sits in the official
/// plugin's Lanczos resampler. Everything but process() allocates, so it is made and dropped off the audio thread.
class NamPlayer {
public:
    /// The file's chain levels follow its input_level_dbu and output_level_dbu against `voltsPerFullScale`, the peak volts
    /// of a full-scale chain sample at the slot; a file without them plays its samples as they are. Throws
    /// std::runtime_error saying what is wrong with a missing, oversized or broken file.
    NamPlayer(const std::filesystem::path& file, double hostRate, double voltsPerFullScale);
    ~NamPlayer();

    /// `in` to `out` (they may be the same), any count, gains linear. Allocates nothing.
    void process(const float* in, float* out, int count, float inputGain, float outputGain) noexcept;
    /// Host-rate samples the resampler delays the sound by: 0 at the file's own rate.
    int latency() const noexcept;
    /// Microseconds this thread took per 128-sample host block, timed after loading.
    double blockMicros() const noexcept { return blockMicros_; }
    /// FNV-1a of the file's bytes, so a saved rig can tell the same capture from a changed one.
    const std::string& contentHash() const noexcept { return hash_; }

private:
    struct Model;
    std::unique_ptr<Model> model_;
    std::string hash_;
    double blockMicros_ = 0.;
};

} // namespace livewdf
