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
// callTimers: no message thread runs the processors' timers (the bench), so the plan waits tick them; a list renders only its pieces
bool renderPool(const wdf::LiveWDFDocument& document, Section section, const std::vector<float>& signal, int pieces, int threads, bool callTimers,
                const std::atomic<bool>& cancel, const std::function<void(double)>& done, PoolRender& out, std::string& error,
                const std::vector<ListPiece>& list = {}, const std::vector<float>& take = {});

// prepareLite for the bench: callTimers as above, and the fit's log
Result prepareLite(const wdf::LiveWDFDocument& document, const wdf::ProfileSection& section, int threads, const std::atomic<bool>& cancel,
                   const std::function<void(const Progress&)>& progress, bool callTimers, const std::function<void(const std::string&)>& log);

}
