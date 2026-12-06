#pragma once

#include <array>
#include <atomic>
#include <functional>
#include <string>
#include <vector>

// Prepare Lite's fit: fit-tools/autolite.py's drive recipe (its first candidate) run in process on a device's piece pool.
namespace livewdf::litefit {

struct Knob {
    std::string name;
    double defaultValue = 0;
    bool level = false, isSwitch = false;
};

// A Lite training pool (tools/lite_pool/POOL-SPEC.md): input and target [piece][length], positions [piece][knob].
struct Pool {
    std::vector<Knob> knobs;
    int length = 32768;
    std::vector<float> input, target, positions;
    int pieces() const { return static_cast<int>(input.size() / static_cast<size_t>(length)); }
};

// fastfit.Model in the drive shape (biquad, clip, biquad, kfir, clip, biquad): the parameters it plays, in torch's
// named_parameters order and under torch's names, at the values a fresh Model starts from.
struct DriveModel {
    DriveModel(std::vector<Knob> knobs, std::vector<int> kfirKnobs);
    std::vector<Knob> knobs;
    std::vector<int> kfirKnobs;
    std::vector<std::pair<std::string, int>> names;  // name, first index in theta
    std::vector<double> theta;
    double polarity = 1;
    bool tied = true;  // every corner of the knob FIR plays corner 0's taps
    struct Layer {
        int freq = -1, gain = -1, q = -1, eq = -1, level = -1, out = -1, mix = -1, in = -1, over = -1, bias = -1;
        int shape = -1, threshold = -1, sharpness = -1, texture = -1, leak = -1, taps = -1;
    };
    std::array<Layer, 6> layer;
    int control = 0, curve = 0;
    std::string profileJson() const;
};

// The fitter's objective and its gradient over the last `samples` samples of each listed piece, scored after `leadIn`;
// lowVolumeRows weighs pieces with knob 0 below 0.05 as the recipe's Adam stage does.
double lossAndGradient(const DriveModel& model, const Pool& pool, const std::vector<int>& pieces, int samples, int leadIn,
                       bool lowVolumeRows, std::vector<double>* gradient, int threads);

// The fitted profile as the player loads it, empty when cancel was set.
std::string fitDrive(Pool pool, int threads, const std::atomic<bool>& cancel, const std::function<void(const std::string&)>& log);

}
