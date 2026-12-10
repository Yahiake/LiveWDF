#pragma once

// How a Lite is fitted, split as fitting libraries split it (Ceres Solver: a problem of residual blocks and one solver that
// knows nothing of the model; PyTorch: module, loss, data loader and optimiser as four parts):
//   data        LitePool.cpp renders a kind's pool or reads it from the cache; here the setting and the pieces trained on;
//   model       per kind, its parameters, its start, its loss and gradient over pieces: gain kinds and the power amp in
//               LiteFit.cpp (filters, clips, knob FIR; the loss terms share its lane kernel's forward pass), dynamics in
//               LiteFitDynamics.cpp (the detector and its control map);
//   evaluation  parallel(): pieces on idle threads, every sum added in piece order whatever the thread count;
//   optimiser   lbfgs(), then adam(), under the one setting; neither knows a model.
// prepareLite (LitePool.cpp) picks the kind; a new kind brings only its model.
#include "LiteFit.h"

#include <cstdint>

namespace livewdf::litefit {

constexpr int leadIn = 8192;  // samples a piece plays before it is scored

using Vec = std::vector<double>;
using Objective = std::function<double(const Vec& x, Vec& gradient)>;

// jobs 0..count-1 on `threads` threads at idle priority with denormals off; false once a job returns false or cancel is set
bool parallel(int threads, size_t count, const std::atomic<bool>* cancel, const std::function<bool(size_t thread, size_t job)>& job);

// fastfit.lbfgs with torch's strong-Wolfe search; at most 1.25 evaluations per iteration
Vec lbfgs(const Objective& objective, Vec x, int iterations, const std::function<void(int iteration, double loss, int evaluations)>& progress);
// torch's Adam with a cosine rate down to 5 %; gradientOf(step, g) evaluates that step's batch
void adam(Vec& x, int steps, double rate, const std::function<void(int step, Vec& gradient)>& gradientOf);

// torch's randperm on its CPU generator
std::vector<int> randperm(int n, std::uint32_t seed);

// poolfit POOL_FLATTEN: per 6 dB bin of input level, at most 200 pieces kept, the rest held out; every piece's input level
struct Flat {
    std::vector<int> kept, heldOut;
    std::vector<double> level;
};
Flat flatten(const Pool& pool);

}
