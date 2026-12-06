#pragma once

#include <juce_core/juce_core.h>
#include "format/Document.h"

#include <algorithm>
#include <atomic>
#include <functional>
#include <mutex>
#include <thread>
#include <tuple>

// Prepare Lite in the app: which sections of a document lack a Lite at its switches, the job that fits them off the
// audio threads, and the per-machine cache that lets another rig with the same circuit skip the fit.
namespace livewdf {

struct PrepareLiteResult {
    enum class Status { ok, failed, kindNotCovered } status = Status::failed;
    std::string type, profile;
    double heldOutMel = 0;
};
using PrepareLiteProgress = std::function<void(const std::string& stage, double fraction, double secondsLeft)>;
using PrepareLiteFit = std::function<PrepareLiteResult(const wdf::LiveWDFDocument&, const wdf::ProfileSection&, int threads,
                                                       const std::atomic<bool>& cancel, const PrepareLiteProgress&)>;
// LiteFit's entry point; until it lands only the bench sets one (its pool render with the drive fit).
inline PrepareLiteFit prepareLiteFit;

// The sections without a playable Lite at the switches as they sit, each with the fingerprint and `when` it would carry.
std::vector<wdf::ProfileSection> missingLites(const wdf::LiveWDFDocument& doc);
// The document with `section` in it, replacing a Lite fitted for the same type and switches.
void addLite(wdf::LiveWDFDocument& doc, const wdf::ProfileSection& section);
// The document with every missing Lite this machine prepared before.
wdf::LiveWDFDocument withCachedLites(const wdf::LiveWDFDocument& doc);
void cacheLite(const wdf::ProfileSection& section);

class PrepareLiteJob {
public:
    ~PrepareLiteJob() { forget(); }
    void start(const wdf::LiveWDFDocument& doc, int threads);
    // Cancels a running fit and drops its result and outcome.
    void forget();
    bool running() const { return running_; }
    // The circuit the job fits for is no longer the one in `doc`.
    bool stale(const wdf::LiveWDFDocument& doc) const;
    // The fitted sections once the job is done; empty while it runs.
    std::vector<wdf::ProfileSection> take();
    // What the block shows: the button, the progress, or the outcome.
    juce::String text() const;

private:
    std::thread thread_;
    std::atomic<bool> cancel_{false}, running_{false};
    mutable std::mutex mutex_;
    std::vector<wdf::ProfileSection> targets_, done_;
    std::string stage_, outcome_;
    double fraction_ = 0, secondsLeft_ = 0;
};

}
