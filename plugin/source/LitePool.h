#pragma once

#include "LiteFit.h"

#include <cstdint>

namespace juce {
class MidiBuffer;
}
namespace wdf::json {
struct Value;
}

namespace livewdf::litefit {

enum class Section { device, preamp, power, whole };

// A piece pool as tools/lite_pool/gen_pool.py draws it, rendered in process; members and starts are what the bench writes out.
struct PoolRender {
    Pool pool;
    std::vector<std::vector<std::string>> members;  // per knob
    std::vector<std::int64_t> starts;
    std::string dead;  // controls with no effect, dropped
};
// A training list's piece: 16384 samples from start in its signal (0 the v3 signal, 1 the owner's take 143950), at row of the pool's knob table
// (-1: the document's own knobs).
struct ListPiece {
    int source = 0, row = 0;
    std::int64_t start = 0;
};
// The best `count` training pieces of a kind, the first lines of its order (assets/training/lite-order-<kind>.txt: v3 pieces spread
// over input level, in van der Corput order so every prefix is spread too); fit experiments: LIVEWDF_LITE_LIST=<file>.
std::vector<ListPiece> bestPieces(Kind kind, int count);
// A Lite section's pieces from the document at its own knobs: the listed ones (empty: the first eight of its kind), from `take` in place of
// the owner's when given. False for a section no Lite plays from pieces.
bool renderAtKnobs(const wdf::LiveWDFDocument& document, const std::string& type, std::vector<ListPiece> list, std::vector<float> take,
                   bool callTimers, const std::atomic<bool>& cancel, Pool& pool);
// callTimers: the plan waits run the processors' whole timers (the bench), else only what builds the plan; a list renders only its pieces,
// then the setting's corners and edges (LiteFit.h) on its first pieces
bool renderPool(const wdf::LiveWDFDocument& document, Section section, const std::vector<float>& signal, int pieces, int threads, bool callTimers,
                const std::atomic<bool>& cancel, const std::function<void(double)>& done, PoolRender& out, std::string& error,
                const std::vector<ListPiece>& list = {}, const std::vector<float>& take = {}, const Setting& extra = {});

// One render of `samples` through a document (Full, Preview, settled) at a row of knob positions, one per id; an instrument plays midi.
struct RenderJob {
    const wdf::LiveWDFDocument* document;
    std::vector<double> row;
    const float* in;
    float* out;
    const juce::MidiBuffer* midi = nullptr;
    int samples = 0;  // renderJobs' samples if 0
    // further rows, and the volts of a dynamics cut's LIGHT_CONTROL rail, each held an equal share of the render: one load for them all
    std::vector<std::vector<double>> then{};
    std::vector<double> rail{};
};
bool renderJobs(const std::vector<RenderJob>& jobs, const std::vector<std::string>& ids, int samples, int threads, bool callTimers,
                const std::atomic<bool>& cancel);

// The document as the player reads it back; OUT moved onto a part's pin at 1 V full scale, so a render is that net's volts.
wdf::LiveWDFDocument reload(const wdf::LiveWDFDocument& drawing);
wdf::LiveWDFDocument probeAt(wdf::LiveWDFDocument doc, const std::pair<std::string, int>& pin);
// the same at a "part:pin" name, as a Lite's JSON writes it
std::pair<std::string, int> pinOf(const wdf::LiveWDFDocument& doc, const std::string& partPin);
wdf::LiveWDFDocument probeAt(const wdf::LiveWDFDocument& doc, const std::string& partPin);

// the JSON of the Lite a section plays now, which a refit starts from or takes what it does not fit from; empty without one
std::string shippedLite(const wdf::ProfileSection& section);

// prepareLite's dynamics devices (LiteFitDynamics.cpp)
Result prepareDynamicsLite(const wdf::LiveWDFDocument& document, const wdf::ProfileSection& section, const Pool& pool, int threads,
                           bool callTimers, const std::atomic<bool>& cancel, const std::function<void(const std::string&, double)>& report,
                           const std::function<void(const std::string&)>& log);
// and its gain element's law: a soft 1 kHz tone through the document heldAt each of `grid` volts from `from` across `width`, dB
std::vector<double> gainLaw(const std::function<wdf::LiveWDFDocument(double)>& heldAt, double from, double width, int grid, int threads, bool callTimers,
                            const std::atomic<bool>& cancel);

// Shared modulation topology discovery and all-pass fitting (LiteFitModulation.cpp).
std::string deriveBbdLite(const wdf::LiveWDFDocument& document);
Result prepareModulationLite(const wdf::LiveWDFDocument& document, const Pool& pool, int threads, bool callTimers, const std::atomic<bool>& cancel,
                             const std::function<void(const std::string&, double)>& report, const std::function<void(const std::string&)>& log);
// an oscillator on one gain element: prepared as a bucket-brigade device is, without chips
bool tremolo(const wdf::LiveWDFDocument& document);

// a biquad from one pole pair's lowpass, bandpass and highpass weights, log2 pole Hz and log Q
wdf::json::Value mixed(const double* p);

// prepareLite's synth voices (LiteFitVoice.cpp)
Result prepareVoiceLite(const wdf::LiveWDFDocument& document, const wdf::ProfileSection& section, int threads, bool callTimers,
                        const std::atomic<bool>& cancel, const std::function<void(const std::string&, double)>& report,
                        const std::function<void(const std::string&)>& log);

// prepareLite's bucket-brigade delays (LiteFitDelay.cpp), with the owner's take for the repeats' tone
Result prepareDelayLite(const wdf::LiveWDFDocument& document, const wdf::ProfileSection& section, const std::vector<float>& take, int threads,
                        bool callTimers, const std::atomic<bool>& cancel, const std::function<void(const std::string&, double)>& report,
                        const std::function<void(const std::string&)>& log);

// prepareLite for the bench: callTimers as above, the fit's log and its starts
Result prepareLite(const wdf::LiveWDFDocument& document, const wdf::ProfileSection& section, int threads, const std::atomic<bool>& cancel,
                   const std::function<void(const Progress&)>& progress, bool callTimers, const std::function<void(const std::string&)>& log, int starts);

}
