#pragma once

#include "format/Document.h"
#include "wdf/Engine.h"

#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace livewdf {

/// A tremolo beside a Lite fitted with it off: its oscillator and gain element run exactly as a circuit cut from the
/// document, as BbdLite's clock does, and set a gain on the signal at the preamp/power cut. The oscillator runs on no
/// input, so like Preview's lamp replay one recorded cycle plays, recorded again on a thread when a knob in the cut moves.
/// The gain law is the drawn section's small-signal gain at the cut, measured at load with the gain element held.
class TremoloLite {
public:
    using Knob = std::function<const std::atomic<float>*(const std::string& part)>;
    ~TremoloLite();
    bool load(const wdf::LiveWDFDocument& doc, const wdf::ProfileSection& section, double rate, const Knob& knob);
    static bool covers(const wdf::ProfileSection::Tremolo& tremolo, const wdf::SchematicComponent& part);
    /// Multiplies every channel by the gain.
    void process(float* const* channels, int numChannels, int frames) noexcept;
    bool power = false;

private:
    // Steps the cut until two cycles of its gain element agree and publishes the second.
    void record();
    double gain(double element) const noexcept;

    wdf::ProfileSection::Tremolo spec_;
    std::unique_ptr<wdf::Engine> engine_;
    std::vector<double> sources_;
    std::vector<std::pair<int, const std::atomic<float>*>> knobs_;
    long long stepped_ = 0, settling_ = 0;
    size_t period_ = 0;
    bool settled_ = false;
    double rate_ = 48000.;
    // An LDR shunting a pot's wiper to ground: the conductance the drawn circuit puts on the pot's top, measured.
    int ldr_ = -1;
    wdf::Pot pot_;
    const std::atomic<float>* potKnob_ = nullptr;
    double outside_ = 0.;
    // A grid's bias: the gain at the cut over its volts.
    int grid_ = -1;
    std::vector<double> volts_, gains_;
    // A triple buffer of recorded cycles: the thread writes `back_`, audio reads `front_`, they trade through `middle_`.
    static constexpr int fresh = 4;
    std::array<std::vector<float>, 3> cycles_;
    int back_ = 0, front_ = 1;
    std::atomic<int> middle_{2};
    double phase_ = 0.;
    std::atomic<bool> stop_{false};
    std::thread refresher_;
};

} // namespace livewdf
