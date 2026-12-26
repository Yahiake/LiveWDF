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

#include <array>
#include <cstdint>

namespace livewdf::litefit {

constexpr int leadIn = 8192;  // samples a piece plays before it is scored

using Vec = std::vector<double>;
using Objective = std::function<double(const Vec& x, Vec& gradient)>;

// jobs 0..count-1 on `threads` threads at idle priority with denormals off; false once a job returns false or cancel is set
bool parallel(int threads, size_t count, const std::atomic<bool>* cancel, const std::function<bool(size_t thread, size_t job)>& job);

// fastfit.lbfgs with torch's strong-Wolfe search; at most 1.25 evaluations per iteration; untilSettled stops once 20 steps gained under
// 1 % and starts over from steepest descent after a failed search
Vec lbfgs(const Objective& objective, Vec x, int iterations, const std::function<void(int iteration, double loss, int evaluations)>& progress,
          bool untilSettled = false);
// Levenberg and Marquardt's least squares, the Jacobian by forward differences, every point a job on idle threads; each parameter
// stays in [low, high]. For a model of a few parameters whose residuals are cheap to play.
Vec leastSquares(const std::function<void(const Vec& x, Vec& residuals)>& residuals, Vec x, const Vec& low, const Vec& high, int iterations, int threads,
                 const std::atomic<bool>& cancel, double* loss = nullptr);
// torch's Adam with a cosine rate down to 5 %; gradientOf(step, g) evaluates that step's batch
void adam(Vec& x, int steps, double rate, const std::function<void(int step, Vec& gradient)>& gradientOf);

// dB of |X|^2 + floor per frame and bin at STFT sizes 2048, 512 and 128 (hop n/4, Hann), one after the other: the multi-resolution
// spectral loss of kinds whose phase never matches Full's; `measure` sets each floor 60 dB under its loudest bin
using Floors = std::array<double, 3>;
std::vector<float> spectra(const float* x, int length, Floors& floor, bool measure);
// the mean squared dB between x's spectra and a target's, at the target's floors
double spectralLoss(const std::vector<float>& target, const float* x, int length, Floors& floor);

// a kind without a backward pass: the loss summed over cases [first, end) at each of `points`, job(point, case) on idle threads
Vec casesLoss(int threads, const std::atomic<bool>& cancel, size_t points, size_t first, size_t end, const std::function<double(size_t point, size_t i)>& job);
// its objective: the gradient by forward differences of `step`, every point's loss from one call; a loss of 1e30 moves nothing
Objective forwardDifferences(const std::function<Vec(const std::vector<Vec>& points)>& losses, double step);

// multi-start with validation selection (MATLAB's MultiStart): the loss has many minima and the last bits decide which one a search
// ends in, so fits from starts apart run side by side and the lowest Result::loss stays
Result bestStart(int starts, int threads, const std::function<void(const std::string&)>& log,
                 const std::function<Result(std::uint32_t start, bool holdOut, int threads)>& fitFrom);

// torch's randperm on its CPU generator
std::vector<int> randperm(int n, std::uint32_t seed);

// poolfit POOL_FLATTEN: per 6 dB bin of input level, at most 200 pieces kept, the rest held out; every piece's input level
struct Flat {
    std::vector<int> kept, heldOut;
    std::vector<double> level;
};
Flat flatten(const Pool& pool);

}
