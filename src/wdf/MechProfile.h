#pragma once
// Bench-only mechanism profiler (diag/preview-profile, never merged): rdtsc scopes give each mechanism its exclusive
// cycles per thread, plus inclusive cycles per parent -> child. Off unless the bench sets `on`; off costs one branch.

#include <atomic>
#include <cstdint>
#include <x86intrin.h>

namespace wdf::mech {

enum Id : int {
    None, Plugin, Step, StepLfo, StepStandby, StepRight, Linear, SolveGlue, Post, Shortcut, Bipolar, Pin, Verify, Resweep,
    Joint, BlockNewton, Reduced, CfTriode, CfDiode, CfDiodePair, CfCtrlRes, CfJfet, CfMosfet, CfOpAmp, DevTriode,
    DevDiode, DevCtrlRes, DevPentode, DevJfet, DevMosfet, DevBjt, DevOpAmp, OutputFx, PowerLite, PreampLite, ModLite,
    Oversample, EqLite, BnResidual, BnJacobian, BnLu, BnLuReused, BnStep, BnLimit, Count
};
inline constexpr const char* names[Count] = {
    "none", "plugin other", "step other", "lfo step other", "standby step other", "right step other", "linear pre-solve",
    "solve glue", "post/state update", "shortcut paths", "bipolar preview", "pin/fold", "verify residual", "resweep/repair",
    "joint Newton", "block Newton", "reduced block", "cf triode", "cf diode", "cf diode pair", "cf ctrl-res", "cf jfet",
    "cf mosfet", "cf op-amp", "dev triode", "dev diode", "dev ctrl-res", "dev pentode", "dev jfet", "dev mosfet",
    "dev bjt", "dev op-amp", "output fx", "power Lite", "preamp Lite", "mod/BBD Lite", "oversample", "eq Lite", "newton residual", "newton jacobian", "newton LU factor+solve", "newton LU reused solve", "newton step/linesearch", "newton limit/trial"};

struct Thread {
    uint64_t self[Count]{};
    uint64_t calls[Count]{};
    uint64_t incl[Count][Count]{};
    int cur = None;
    uint64_t t0 = 0;
};
inline std::atomic<bool> on{false};
inline Thread threads[64];
inline std::atomic<int> threadCount{0};
inline Thread& me() noexcept {
    thread_local Thread* t = &threads[threadCount.fetch_add(1) % 64];
    return *t;
}

struct Scope {
    Thread* t = nullptr;
    int id = None, prev = None;
    uint64_t start = 0;
    explicit Scope(int which) noexcept {
        if (!on.load(std::memory_order_relaxed))
            return;
        t = &me();
        const uint64_t now = __rdtsc();
        if (t->cur != None)
            t->self[t->cur] += now - t->t0;
        prev = t->cur;
        id = t->cur = which;
        t->t0 = start = now;
        ++t->calls[which];
    }
    ~Scope() {
        if (!t)
            return;
        const uint64_t now = __rdtsc();
        t->self[t->cur] += now - t->t0;
        t->incl[prev][id] += now - start;
        t->cur = prev;
        t->t0 = now;
    }
};

// Relabel the rest of the innermost scope (sections of one function that are not lexical blocks).
inline void relabel(int which) noexcept {
    if (!on.load(std::memory_order_relaxed))
        return;
    Thread& t = me();
    if (t.cur == None)
        return;
    const uint64_t now = __rdtsc();
    t.self[t.cur] += now - t.t0;
    t.cur = which;
    t.t0 = now;
    ++t.calls[which];
}

}  // namespace wdf::mech
