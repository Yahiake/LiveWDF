#pragma once

#include "LiteFit.h"

#include <cstdint>

namespace livewdf::litefit {

enum class Section { device, preamp, power };

// A piece pool as tools/lite_pool/gen_pool.py draws it, rendered in process; members and starts are what the bench writes out.
struct PoolRender {
    Pool pool;
    std::vector<std::vector<std::string>> members;  // per knob
    std::vector<std::int64_t> starts;
    std::string dead;  // controls with no effect, dropped
};
// A training list's piece: 16384 samples from start in its signal (0 the v3 signal, 1 the owner's take 143950), at row of the pool's knob table.
struct ListPiece {
    int source = 0, row = 0;
    std::int64_t start = 0;
};
// The best `count` training pieces of a kind, the first lines of its order (assets/training/lite-order-<kind>.txt: signal section x
// input level strata interleaved at the target mix, each by facility location on input features), so every prefix is balanced; fit
// experiments: LIVEWDF_LITE_LIST=<file>.
std::vector<ListPiece> bestPieces(Kind kind, int count);
// callTimers: no message thread runs the processors' timers (the bench), so the plan waits tick them; a list renders only its pieces
bool renderPool(const wdf::LiveWDFDocument& document, Section section, const std::vector<float>& signal, int pieces, int threads, bool callTimers,
                const std::atomic<bool>& cancel, const std::function<void(double)>& done, PoolRender& out, std::string& error,
                const std::vector<ListPiece>& list = {}, const std::vector<float>& take = {});

// One render of `samples` through a document (Full, Preview, settled) at a row of knob positions, one per id.
struct RenderJob {
    const wdf::LiveWDFDocument* document;
    std::vector<double> row;
    const float* in;
    float* out;
};
bool renderJobs(const std::vector<RenderJob>& jobs, const std::vector<std::string>& ids, int samples, int threads, bool callTimers,
                const std::atomic<bool>& cancel);

// prepareLite's dynamics devices (LiteFitDynamics.cpp)
Result prepareDynamicsLite(const wdf::LiveWDFDocument& document, const wdf::ProfileSection& section, const Pool& pool, int threads,
                           bool callTimers, const std::atomic<bool>& cancel, const std::function<void(const std::string&, double)>& report,
                           const std::function<void(const std::string&)>& log);

// prepareLite's modulation and delay devices (LiteFitModulation.cpp)
Result prepareModulationLite(const wdf::LiveWDFDocument& document, const std::function<void(const std::string&)>& log);

// prepareLite for the bench: callTimers as above, and the fit's log
Result prepareLite(const wdf::LiveWDFDocument& document, const wdf::ProfileSection& section, int threads, const std::atomic<bool>& cancel,
                   const std::function<void(const Progress&)>& progress, bool callTimers, const std::function<void(const std::string&)>& log);

}
