#pragma once

#include "DynamicsLight.h"
#include "SuperSimplePowerAmp.h"
#include "devices/BucketBrigade.h"

#include <atomic>
#include <string>
#include <vector>

namespace wdf {
class Engine;
struct Circuit;
}

namespace livewdf {

/// A bucket-brigade device's Lite: the chips stay the engine's exact model and the clock the circuit's own part (the
/// processor solves it as a small circuit cut from the document, as for ModulationLite); fitted sections play the
/// circuit around the chips. It runs per sample, so a delay's feedback closes through the chips' one-sample hold as in Full.
class BbdLite {
public:
    bool load(const std::string& json, const wdf::Circuit& full, double rate);
    void bindKnob(const std::string& part, const std::atomic<float>* position);
    /// x in full-scale input units, clock in volts; returns output volts.
    double process(double x, double clock) noexcept;
    /// The chips' lines move from the full engine (toLite) or back to it, so a switch keeps what is in them.
    void exchange(wdf::Engine& full, bool toLite) noexcept;
    /// The filters and companders start over; the lines stay.
    void settle() noexcept;
    bool loaded() const noexcept { return !steps_.empty(); }

    std::vector<std::string> lfoParts;
    std::string lfoOutput;

private:
    enum class Kind { biquad, clip, gain, knob, compander, control };
    struct Layer {
        Kind kind = Kind::gain;
        std::vector<double> p;
        double z1 = 0., z2 = 0.;
        int knob = -1, compander = -1;
        bool feedback = false;
        PotChange potChange;
    };
    struct Step {
        int in = 0, out = 0, chip = -1;
        bool add = false;
        std::vector<Layer> layers;
    };
    struct Chip {
        wdf::BucketBrigadeState line;
        std::size_t engine = 0;
        int in = 0, out = 0;
        double rest = 0., ohms = 1., held = 0.;
    };

    double run(Layer& layer, double v, double control) noexcept;

    std::vector<Chip> chips_;
    std::vector<Step> steps_;
    std::vector<DynamicsLight> companders_;
    std::vector<std::string> knobNames_;
    std::vector<const std::atomic<float>*> knobs_;
    std::vector<double> signals_;
    // The cut clock runs without the chips' clock inputs; this is the divider they make with its source in Full.
    double common_ = 0., clockGain_ = 1., period_ = 1. / 48000.;
    int output_ = 0;
};

} // namespace livewdf
