#pragma once

#include "FittedRate.h"
#include "GainLite.h"
#include "HostDisplay.h"
#include "spice/Circuit.h"

#include <array>
#include <atomic>
#include <cmath>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

namespace livewdf {

class DynamicsLight;

/// A dynamics device's whole Lite, part by part as its circuit is drawn: the sidechain's amplifier, the capacitor its rectifier
/// charges, the gain element at the volts that reach its own control pin, and the audio path. Each part is fitted on the nets of
/// Full that bound it (identification by parts: Eichas and Zoelzer's optocoupler, AES 2016; the gain trace instead of the
/// waveform: Thompson 2026), and the diode charging a capacitor has D'Angelo's closed form (DAFx-19).
namespace greybox {
enum Param : size_t { preDb, makeupDb, driveDb, lowCutHz, shelfLow, shelfHigh, shelfHz, shelfQ, ceiling, bias, blockHz, highCutHz, drop, softness, attack, release,
             coupling, memory, share, rest, average, slope, dryDb, inputUp, inputDown, holdFor, clipUp, clipDown,
             load, span, gridVolts, gridCharge, gridRelease, toneLow, toneHigh, toneHz, count };
inline constexpr const char* names[count] = {"pre_db", "makeup_db", "drive_db", "log_low_cut_hz", "shelf_low", "shelf_high", "log_shelf_hz", "log_shelf_q",
                                             "log_ceiling_v", "bias", "log_block_hz", "log_high_cut_hz", "drop_v", "log_softness_v", "log_attack_s",
                                             "log_release_s", "coupling", "log_memory_s", "memory_share", "rest_v", "log_average_s", "log_slope_v",
                                             "dry_db", "log_input_up", "log_input_down", "log_hold_s", "log_clip_up", "log_clip_down",
                                             "log_load", "log_span",
                                             "log_grid_v", "log_grid_charge_s", "log_grid_release_s", "tone_low_db", "tone_high_db", "log_tone_hz"};
using Values = std::array<double, count>;

/// A knob's law on a parameter: `scale` times the log of its track fraction plus an end resistance, over what a load on the wiper
/// takes, all over the same at the default; a divider and a capacitor's charging resistor both follow it. An `end` under -1 is a
/// pot wired the other way, a negative `load` a divider that sets the gain inside a control loop, which saturates as it opens.
struct KnobLaw {
    double scale = 0., end = 1., load = 0.;
    double at(double fraction, double atDefault) const noexcept {
        const auto taken = [this](double f) { return load < 0. ? 1. - load * f : 1. + load * f * (1. - f); };
        return scale * std::log(std::max((fraction + end) / (atDefault + end) * (taken(atDefault) / taken(fraction)), 1e-9));
    }
};

/// tanh with a ceiling and a bias, unit gain at zero: (tanh(x / ceiling + bias) - tanh(bias)) / (1 - tanh(bias)^2), written in exp(2 x / ceiling)
/// so that no difference of near equals is left where the bias is large.
struct Clip {
    double ceiling = 1e9, perVolt = 2e-9, rise = 1., fall = 1.;
    bool straight = true;  // no bias
    void set(double top, double shift) noexcept;
    double operator()(double x) const noexcept;
};

/// An output stage's or a gain element's input's clip, a ceiling per side, linear up to a knee as sharp as its order: x over the 2^order-th root of
/// 1 + (x / ceiling)^(2^order).
struct OutputClip {
    double up = 1e9, down = 1e9;
    int order = 0;
    double operator()(double x) const noexcept {
        const double u = x / (x > 0. ? up : down);
        if (std::abs(u) < (order > 3 ? .3 : .1) && order > 2)
            return x;
        double root = u * u;
        for (int i = 1; i < order; ++i)
            root *= root;
        root += 1.;
        for (int i = 0; i < order; ++i)
            root = std::sqrt(root);
        return x / root;
    }
};

template <class T> struct StageLanes;
/// An output stage: the clip behind a coupling capacitor that a conducting grid charges on one side (`grid`: -1, 1, 0 for none), which
/// shifts the bias under loud passages and lets it back after them, and an output capacitor that takes the mean a lopsided clip makes.
class OutputStage {
public:
    void set(const Values& p, int order, int grid, double rate) noexcept;
    void reset() noexcept { bias_ = in_ = out_ = 0.; }
    double operator()(double x) noexcept {
        if (clip_.order == 0)
            return x;
        if (grid_ == 0.) {  // only what the clip adds has a mean to take; the audio's rumble is not this stage's
            const double added = clip_(x) - x;
            out_ = pass_ * (out_ + added - in_), in_ = added;
            if (const double held = added - out_, most = std::max(clip_.up, clip_.down); std::abs(held) > most)
                out_ = added - std::copysign(most, held);  // the capacitor holds no more than the stage swings
            return x + out_;
        }
        const double driven = x - bias_, over = grid_ * driven - volts_, level = clip_(driven);
        bias_ = keep_ * bias_ + (over > 0. ? grid_ * charge_ * over : 0.);
        out_ = pass_ * (out_ + level - in_), in_ = level;
        return out_;
    }

private:
    template <class T> friend struct StageLanes;
    OutputClip clip_;
    double grid_ = 0., volts_ = 1e9, charge_ = 0., keep_ = 0., pass_ = 1., bias_ = 0., in_ = 0., out_ = 0.;
};

/// The tone knobs behind the element: a gain under a corner and one over it, first order.
class Tone {
public:
    void set(const Values& p, double rate) noexcept;
    double operator()(double x) noexcept {
        low_ += glide_ * (lowTo_ - low_), high_ += glide_ * (highTo_ - high_);
        const double step = (x - state_) * mix_, under = step + state_;
        state_ = under + step;
        return high_ * x + (low_ - high_) * under;
    }
    void reset() noexcept { state_ = 0., low_ = lowTo_, high_ = highTo_; }

private:
    double low_ = 1., high_ = 1., lowTo_ = 1., highTo_ = 1., mix_ = 0., glide_ = 1., state_ = 0.;
};

inline constexpr int longestTick = 8;  // samples
/// The sense net's volts to the gain element's control volts, one sample: a coupling low cut, a shelving pole pair, a high cut, the
/// amplifier's clip and its output coupling; then a full-wave rectifier charging a capacitor through a diode and the attack
/// resistance, solved implicitly, with the release across it, and a second capacitor the gain element's pin reads a share of.
/// A logarithmic one (an RMS cell, a log amplifier) has `slope` volts per neper of the level its power averages to for the rectifier.
/// A pump (transistors behind small coupling capacitors, as in the Dyna Comp) adds `slope` volts per volt those capacitors follow the
/// audio, which leaves them alone within `drop` either way; how full the capacitor is matters only through
/// what charges it: no faster than `attack` towards `ceiling`.
/// A coupled one (the tube diodes of the vari-mus) has a coupling capacitor per half wave, 1 / `load` of the one it charges, which
/// gives up the charge its diode passes on and gets it back through its leak.
/// A switch between the capacitor and the gain element (a ratio's divider) scales the volts by `span`.
/// A gate is a logarithmic one that has charged to `ceiling` where the level reaches 1 and keeps its capacitor for `holdFor` after it leaves.
/// A de-esser's is a logarithmic one of the band over `lowCutHz` (two poles) against the whole sense, which rests under `ceiling`.
enum class Kind { rectifier, logarithmic, pump, coupled, gate, band };
inline constexpr const char* kinds[] = {"rectifier", "logarithmic", "pump", "coupled", "gate", "band"};
/// A gate opens to the same volts wherever a range knob rests it.
inline void keepOpenEnd(Values& p, double restAsDrawn, double direction) noexcept {
    p[ceiling] = std::log(std::max(std::exp(p[ceiling]) + direction * (restAsDrawn - p[rest]), 1e-9));
}
template <class T> struct DetectorLanes;
/// The filters hear every sample; the volts move once per tick on the highest level in it: the capacitor charges for as many samples as the
/// level stood over it, between two halves of the tick's release. A tick ends early on the sample whose charge would move the gain by `reach`.
class Detector {
public:
    void set(const Values& p, double direction, Kind kind, double rate, double reach = 1.) noexcept;
    double operator()(double sense) noexcept;  // every sample exactly, as a fit plays it
    void aim() noexcept;     // a tick begins
    void heardLast() noexcept {  // the sample that ended a tick early, on its own
        heard_ = last_, heardBelow_ = lastBelow_;
    }
    double tick(int every) noexcept;  // and ends with the control volts, `every` samples on
    bool finite() const noexcept { return std::isfinite(out_ + power_ + volts_); }

private:
    template <class T> friend struct DetectorLanes;
    friend DynamicsLight;
    /// The highest level of a tick on one half wave, and the sum over its samples and the highest of how far they stand over the volts.
    struct Heard {
        double most = -1e9, over = 0.;
    };
    double attackRate_ = 0., releaseRate_ = 0., leak_ = 0.;  // of the volts, per sample, and the diode's current that holds them against the release, per volt
    double pull_ = 0., moving_ = 0., enough_ = 0.;           // the memory's share the release ends on; the charge that moves the gain, and that ends this tick, as Heard::over
    std::array<double, longestTick + 1> halfTick_{}, memoryTick_{};  // what half a tick of so many samples leaves of the volts, and gives the memory
    double floor_ = 0., scale_ = 0., ahead_ = 0., leaks_ = 0., level_ = -1e9;
    Heard heard_, heardBelow_, last_, lastBelow_;
    double charge(double over, double samples) const noexcept;
    double control(int every) noexcept;
    double step() noexcept;  // a tick of one sample, solved exactly
    double volts(double power) const noexcept;
    double low_ = 0., block_ = 0., high_ = 1., drive_ = 1., drop_ = 0., sharpness_ = 20., attack_ = 1., passes_ = .05, hold_ = 1., couple_ = 0., slow_ = 1., share_ = 0., rest_ = 0., average_ = 1., slope_ = 0., power_ = 0., coupled_ = 0., load_ = 0., span_ = 1., top_ = 0., whole_ = 0.;
    int holdFor_ = 0, held_ = 0;
    Kind kind_ = Kind::rectifier;
    double sign_ = 1., b0_ = 1., b1_ = 0., b2_ = 0., a1_ = 0., a2_ = 0.;
    double x1_ = 0., cut_ = 0., z1_ = 0., z2_ = 0., lag_ = 0., y1_ = 0., out_ = 0., volts_ = 0., memory_ = 0.;
    Clip clip_;
};

/// A photocell lit by the control volts: its conductance follows the light with its own attack and release (Circuit.h).
struct Photocell {
    wdf::PhotoresistorControl part;
    double dark = 1e-7, span = 0., conductance = 1e-7;
    std::array<double, longestTick + 1> attack{}, release{};  // the shares of the way gone in so many samples
    void prepare(double rate) noexcept;
};
/// Lights every cell with the control volts and returns their summed conductance; cells of one kind share the light's power law.
double light(std::vector<Photocell>& cells, double volts, int samples = 1) noexcept;

/// The gain element: attenuation of the output and the sense's level over the output's, evenly spaced over its control (volts, or
/// the photocells' conductance), both 1 at rest. A shunt element's attenuation is linear between the points.
struct Cell {
    double from = 0., step = 1.;
    std::vector<double> attenuation{1., 1.}, sense{1., 1.};
    std::pair<double, double> at(double control) const noexcept;
    /// What a push-pull pair of valves makes of its gain when its grids swing `swing` either side of the control: the mean of the gain in
    /// between (what each valve hands on is the integral of its gain) over the gain at the control.
    double bend(double control, double swing) const noexcept;
    void integrate();  // once the table is filled
    std::vector<double> gain{}, area{};
    double perStep = 1., steepest = 1e-9;  // nepers per control volt
    int last = 1;
};

/// An envelope filter (the Mu-Tron III), the GP-50's model (mod_player.h, mod_envelope_filter): a preamp, a rectifier with a gain per
/// polarity charging a follower, the LED it lights over two equal photocells, and the state-variable filter those tune.
struct EnvelopeFilter {
    enum Param : size_t { gain, damping, capacitance, mode, filterOn, detectorUp, detectorDown, detectorOffset, detectorMax, attack, release, smooth,
                 driveOffset, driveDirection, ledLimit, inputCut, audioLimit, shunt, output, count };
    static constexpr const char* names[count] = {"gain", "damping", "capacitance", "mode", "filter_on", "detector_up", "detector_down", "detector_offset",
                                                 "detector_max", "attack_s", "release_s", "smooth_s", "drive_offset", "drive_direction", "led_limit",
                                                 "input_cut", "audio_limit", "shunt", "output"};
    struct Law {
        int control = -1;
        std::vector<double> values;  // one that no control moves, else as a Curve's
    };
    std::array<Law, count> laws;
    std::array<double, count> p{};
    void prepare(double rate) noexcept;
    /// The LED's volts in silence.
    double rest() const noexcept { return std::clamp(p[driveOffset], 0., p[ledLimit]); }
    void reset() noexcept { dc_ = rect_ = smooth_ = band_ = low_ = 0., gain_ = p[gain], damping_ = p[damping], mix_ = mixTo_; }
    /// One sample; `led` holds the LED's volts from the last one and takes the next.
    double operator()(double x, double& led, std::vector<Photocell>& cells, double glide) noexcept;

private:
    std::array<double, 4> mix_{}, mixTo_{};  // of the low, band and high pass and the preamp
    double range_ = 0., cut_ = 0., attack_ = 1., release_ = 1., smoothMix_ = 1., gain_ = 0., damping_ = 1.;
    double dc_ = 0., rect_ = 0., smooth_ = 0., band_ = 0., low_ = 0.;
};

/// A biquad from an analog section's low-, band- and high-pass weights around one pole pair (all ones: flat).
lite::Coefficients<double> analog(const std::array<double, 5>& lowBandHighHzQ, double rate);
}  // namespace greybox

/// A dynamics device's Lite, one of two forms.
///
/// Sidechain: Light keeps the audio path and the gain element exact and drops the heavy sidechain
/// circuit; this drives the rail left on the gain element's control pin from the sense pin's voltage one sample earlier:
/// high-pass and peak biquads, gain into a tanh clip, a full-wave rectifier with a soft diode drop, an attack/release peak
/// detector and a monotone piecewise-linear map to control volts.
///
/// Whole (a "whole" section, the parts above): no circuit runs. The input path to the gain element and its input's clip, the element at its control one
/// sample late, make-up, the output stage's clip and the output path; the detector reads the sense net behind the element (one in
/// front of it is a sense share that undoes the attenuation). A mix knob adds the dry input; a bypass throw plays it alone.
/// A second sidechain (the 33609's limiter) hears the same net, and the element follows whichever of the two asks for more.
/// With a "filter" the photocells tune an envelope filter instead of a gain element.
class DynamicsLight {
public:
    bool load(const std::string& json, double rate = fittedRate);
    void prepare(double sampleRate) noexcept;
    void reset() noexcept;
    double process(double input) noexcept { return follow(rectify(input)); }
    /// `process()` in two halves, so linked lanes can share one detector: the sense filters, clip and rectifier, then
    /// the attack/release peak detector and the map to control volts.
    double rectify(double input) noexcept;
    double follow(double rectified) noexcept;
    int knobIndex(const std::string& name) const noexcept;
    /// The law a stepped switch moves, only when it holds one value per throw.
    int switchKnobIndex(const std::string& name, int throws) const noexcept;
    void setKnob(int index, float position) noexcept;

    double quiescentVolts() const noexcept { return quiescent_; }
    /// The control volts with the detector full: a gate wide open.
    double openVolts() const noexcept { return controlAt(clip_ - diode_); }
    bool whole() const noexcept { return whole_; }
    /// Stands still once the detector has recovered: its volts, or the attenuation of photocells, whose control is a tiny conductance.
    double recovery() const noexcept { return cells_.empty() || photocells_.empty() ? control_ : cells_[cell_].at(control_).first; }
    /// The whole form's settled levels and times; `input` scales a full-scale sample to its input, `output` its output back.
    std::optional<CompressorCurve> curve(double input, double output, const std::atomic<bool>& cancelled);
    /// An external key per lane, null for none, which the detectors hear at `level` in place of the sense net.
    struct Key { std::array<const float*, 2> samples; double level; };
    /// What the detector hears per unit of input at rest, with the controls as fitted.
    double restSense() const noexcept { return restSense_; }
    /// `twin` plays the other lane of a linked pair, whose detectors diode-OR into one: the lane further from rest drives both.
    void processWhole(float* samples, int frames, DynamicsLight* twin = nullptr, float* twinSamples = nullptr, const Key& key = {}) noexcept;
    /// The two lanes of an unlinked pair, each just as processWhole() plays it, with their arithmetic side by side.
    void processApart(float* samples, int frames, DynamicsLight& twin, float* twinSamples, const Key& key = {}) noexcept;
    static void design(double& b0, double& b1, double& b2, double& a1, double& a2, bool highPass, double hz, double q,
                       double db, double rate) noexcept;

    bool fitWarped = false;  // as SuperSimplePowerAmp's
    double sense = 0.;
    std::vector<std::string> removed;
    std::string controlPart, sensePart;
    int controlPin = 0, sensePin = 0;

    /// The whole form's controls (a switch has throws) and its parameters at their positions.
    struct Control {
        std::string name;
        int throws = 0;
        double defaultPosition = 0.;
        float position = 0.f;
        std::string taper = "Linear";
        double taperMid = 0.;
        double fraction(double at) const noexcept { return throws > 0 ? at : wdf::taperFraction(at, wdf::potTaperNamed(taper), taperMid); }
    };
    /// What a control adds to a parameter.
    struct Curve {
        size_t parameter, control;
        std::vector<double> values;  // none: the law
        greybox::KnobLaw law;
    };
    std::vector<Control> controls;
    greybox::Values parameters{};
    /// A curve's value at a control's position: evenly spaced points over a knob's track fraction, one per throw for a switch.
    static double curveAt(const std::vector<double>& values, const Control& control, double position) noexcept;

    struct Sidechain {
        greybox::Kind kind = greybox::Kind::rectifier;
        greybox::Values base{};
        std::vector<Curve> curves;
        double direction = 0.;  // of a second one that rests at volts of its own, a gate's: the way it leaves them. 0 rests where the first does
    };

private:
    static constexpr int tablePoints = 17;
    struct Biquad {
        double b0 = 1., b1 = 0., b2 = 0., a1 = 0., a2 = 0., z1 = 0., z2 = 0., wire = 0.;
        double inBand(double rate) const noexcept;
        double process(double x) noexcept;
        double settle(double x) noexcept;
    };
    /// Attack and release seconds, sidechain gain, peak gain and the control's resting volts, sampled at evenly spaced
    /// positions of the knob that sets it.
    struct Law {
        std::string knob;
        std::array<double, tablePoints> values{};
        int points = 1;
        float position = 0.f;
        double at() const noexcept;
    };

    Biquad highPass_, peak_;
    double highPassHz_ = 30., highPassQ_ = .707, peakHz_ = 1000., peakQ_ = .7;
    double clip_ = 1., diode_ = .6, sharpness_ = 20., quiescent_ = 0.;
    std::vector<double> knots_, slopes_;
    std::array<Law, 5> laws_{};
    double rate_ = 48000., attackMix_ = 1., releaseMix_ = 1., gain_ = 1., level_ = 0.;
    bool settled_ = false;

    Sidechain first_, second_;
    bool twoSidechains_ = false;
    greybox::Values valuesOf(const Sidechain& side) const noexcept;
    std::array<double, 5> preShape_{1., 1., 1., 1000., .5}, lowShape_{1., 1., 1., 1000., .5}, postShape_{1., 1., 1., 1000., .5};
    Biquad pre_, low_, post_;
    greybox::Detector detector_, secondDetector_;
    std::vector<greybox::Photocell> photocells_;
    std::vector<greybox::Cell> cells_;  // one, or one per throw of cellSwitch_
    int cellSwitch_ = -1;
    std::optional<greybox::EnvelopeFilter> filter_;
    greybox::OutputStage outputStage_;
    int clipOrder_ = 0, grid_ = 0;
    greybox::Tone tone_;
    bool toned_ = false;
    greybox::OutputClip inputClip_;
    int inputOrder_ = 0;
    bool inputClipFirst_ = false, inputClipBehind_ = false;  // in front of the level knob; behind the element, where the sense is tapped behind the stage that clips
    bool whole_ = false, clipFirst_ = false, dirty_ = true;
    int bypass_ = -1, bypassThrow_ = 0;  // the control and its throw
    double valve_ = 0.;  // the grids' volts per unit in front of the element, 0 for one that is no valve
    double restSense_ = 0.;
    double bypassGain_ = 1., bypassMix_ = 0., dry_ = 0., dryGain_ = 0., dryTarget_ = 0., restGlide_ = 0.;
    size_t cell_ = 0, cellFrom_ = 0;
    double cellMix_ = 1.;
    double glide_ = 1.;  // per sample
    double direction_ = 1., preGain_ = 0., preTarget_ = 1., makeup_ = 1., makeupTarget_ = 1., control_ = 0.;
    void update() noexcept;
    double controlAt(double level) const noexcept;
    bool bypassed() const noexcept;
    /// A tick lasts longestTick samples, or until what it heard moves the gain by this many nepers (the light, by a share of the brightest):
    /// then samples are solved one by one until the gain stands still enough for four. A profile whose sound needs it finer has its own.
    double tickMoves_ = .02;
    double steepest_ = 1e-9;  // of the cells
    int every_ = 1, tickAt_ = 0;  // samples in this tick, and how many of them are heard
    /// The element's gain and what the sense net hears of its input (of its output, where a clip or a valve is in between), and the
    /// control: straight lines over a tick, towards what the last one ended on.
    struct Line {
        double from = 1., step = 0.;
        void to(double next, int heard, int samples) noexcept { from += step * heard, step = (next - from) / samples; }
    };
    Line gainLine_, senseLine_, controlLine_;
    double listen(int samples) noexcept;
    std::pair<double, double> element(int heard) noexcept;  // the two lines' ends at the control, `heard` samples further into a cell's glide
    static int move(std::span<DynamicsLight* const> lanes, int samples) noexcept;  // the control; returns the next tick's length
    void aim(int next) noexcept;
    void fall() noexcept;  // back to samples one by one
    double late_ = 0.;  // how far the line's gain was behind there, let go over the next few so that it does not step
    static void endTick(std::span<DynamicsLight* const> lanes, bool enough) noexcept;
    template <class T, bool linked> static void playTicks(const std::array<DynamicsLight*, sizeof(T) / sizeof(double)>& lanes,
                                                          const std::array<float*, sizeof(T) / sizeof(double)>& samples, int frames, const Key& key) noexcept;
    void begin() noexcept;
    void end(float* samples, int frames) noexcept;
};

} // namespace livewdf
