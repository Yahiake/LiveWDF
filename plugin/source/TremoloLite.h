#pragma once

#include "dsp/UniformTable.h"
#include "format/Document.h"
#include "wdf/Engine.h"

#include <array>
#include <atomic>
#include <cmath>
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
    /// On Full the exact oscillator leads: where its plate rises through the cycle's middle in a block, the replay takes
    /// its phase, so a stand-in for a late block keeps the tremolo where Full has it.
    void bindFull(const wdf::Engine& full);
    void follow(int sample, const std::vector<double>& nodes) noexcept;
    void process(float* const* channels, int numChannels, int frames) noexcept;
    bool power = false;

private:
    void record();
    double gain(double element) const noexcept;

    wdf::ProfileSection::Tremolo spec_;
    std::unique_ptr<wdf::Engine> engine_;
    std::vector<double> sources_;
    std::vector<std::pair<int, const std::atomic<float>*>> knobs_;
    bool grid_ = false, low_ = false;
    int at_ = -1, plate_ = -1, full_ = -1, rose_ = -1;
    std::string plateNet_;
    double rate_ = 48000., mid_ = NAN, lo_ = NAN, phase_ = 0.;
    // An LDR shunting a pot's wiper to ground: the conductance the drawn circuit puts on the pot's top, measured. A grid's
    // bias: the gain at the cut over its volts.
    wdf::Pot pot_;
    const std::atomic<float>* potKnob_ = nullptr;
    double outside_ = 0.;
    wdf::UniformTable<double> gains_;
    // A triple buffer of recorded cycles: the thread writes `back_`, audio reads `front_`, they trade through `middle_`.
    struct Cycle {
        std::vector<float> trace;
        double mid = NAN, lo = NAN;
    };
    static constexpr int fresh = 4;
    std::array<Cycle, 3> cycles_;
    int back_ = 0, front_ = 1;
    std::atomic<int> middle_{2};
    std::atomic<bool> stop_{false};
    std::thread refresher_;
};

} // namespace livewdf
