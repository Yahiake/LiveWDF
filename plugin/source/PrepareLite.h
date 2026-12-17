#pragma once

#include <juce_core/juce_core.h>
#include "format/Document.h"
#include "LiteFit.h"

#include <atomic>
#include <mutex>
#include <thread>

// Prepare Lite in the app: which sections of a document lack a Lite at its switches, the job that fits them off the
// audio and message threads, and the user's own Lite cache, which a session or rig with the same circuit finds again.
namespace livewdf {

// The sections without a playable Lite at the switches as they sit and at every other channel, each with the fingerprint
// and `when` it would carry; `channels` gets each one's channel, 0 the one playing.
std::vector<wdf::ProfileSection> missingLites(const wdf::LiveWDFDocument& doc, std::vector<int>* channels = nullptr);
// The document with `section` in it, ahead of the drawn ones, replacing a Lite fitted for the same type and switches.
void addLite(wdf::LiveWDFDocument& doc, const wdf::ProfileSection& section);
// The document with every missing Lite this user prepared before.
wdf::LiveWDFDocument withCachedLites(const wdf::LiveWDFDocument& doc);

class PrepareLiteJob {
public:
    ~PrepareLiteJob() { forget(); }
    void start(const wdf::LiveWDFDocument& doc, int threads);
    // Asks a running fit to stop; it shows "Cancelling" until it has.
    void cancel() { cancel_ = true; }
    // Cancels a running fit, waits for it and drops its outcome; the channels fitted stay.
    void forget();
    bool running() const { return running_; }
    // The circuit the job fits for is no longer the one in `doc`.
    bool stale(const wdf::LiveWDFDocument& doc) const;
    // The sections fitted since the last call, already in the cache.
    std::vector<wdf::ProfileSection> take();
    // What the block shows: the progress, or the outcome.
    juce::String text() const;

private:
    std::thread thread_;
    std::atomic<bool> cancel_{false}, running_{false};
    mutable std::mutex mutex_;
    std::vector<wdf::ProfileSection> targets_, done_;
    std::string outcome_;
    litefit::Progress progress_;
};

}
