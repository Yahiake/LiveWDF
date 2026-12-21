#pragma once

#include "FittedRate.h"
#include "GainLite.h"

#include <array>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

namespace livewdf {

/// The grey-box form of a dynamics device's whole Lite: the classic compressor of Giannoulis, Massberg and Reiss (JAES
/// 2012) with every parameter set by the controls, as Wright and Valimaki's grey-box LA-2A (DAFx 2022). Each parameter is
/// a base in its natural domain (dB, log seconds) plus one curve per control that moves it.
namespace greybox {
enum Param { threshold, slope, expansion, knee, range, rest, attack, release, average, slowShare, slowAttack, slowRelease, lagAttack,
             lagRelease, sidechainHz, makeup, drive, driveDepth, bias, biasDepth, count };
inline constexpr const char* names[count] = {"threshold_db", "slope", "expansion", "knee_db", "range_db", "rest_db", "log_attack_s", "log_release_s",
                                             "log_average_s", "slow_share", "log_slow_attack_s", "log_slow_release_s", "log_lag_attack_s",
                                             "log_lag_release_s", "log_sidechain_hz", "makeup_db", "drive_db", "drive_per_db", "bias",
                                             "bias_per_db"};

/// Each parameter where its stage does nothing: times of 1e-13 s (a share of 1), no range, no slow share, no shaper.
inline constexpr std::array<double, count> identity{0., 0., 0., .01, 0., 0., -30., -30., -30., 0., -30., -30., -30., -30., 2.3, 0., 0., 0., 0., 0.};

/// A one-pole's share per sample for a time in log seconds.
template <class T> T mix(T logSeconds, double rate) {
    using std::exp;
    return 1. - exp(-1. / (rate * exp(logSeconds)));
}

/// The sidechain, one sample: high-pass, rectifier (peak or square law), an optional averager, the attack/release peak
/// follower, the gain computer in dB (threshold, compression slope above it, expansion slope below it, a quadratic knee, the
/// range as a soft floor, the depth the cell rests at), then a slow follower of the depth whose share slows the release after long compression (program
/// dependence) and the cell's own lag. A stage whose mix is 1 or share 0 is the identity. T is double for the player, a
/// dual number for the fit.
template <class T> struct Detector {
    lite::Coefficients<T> sidechain{T(1.), T(0.), T(0.), T(0.), T(0.)};
    T threshold{}, slope{}, expansion{}, knee{}, range{}, rest{};
    T attack{1.}, release{1.}, average{1.}, slowShare{}, slowAttack{1.}, slowRelease{1.}, lagAttack{1.}, lagRelease{1.};
    bool square = false;
    T z1{}, z2{}, mean{}, level{}, slow{}, lag{};

    T depth(T source) {
        using std::abs, std::log, std::tanh;
        const T s = sidechain[0] * source + z1;
        z1 = sidechain[1] * source - sidechain[3] * s + z2;
        z2 = sidechain[2] * source - sidechain[4] * s;
        mean += average * ((square ? s * s : abs(s)) - mean);
        level = lite::follow(level, mean, attack, release);
        const T x = (square ? 10. / std::numbers::ln10 : 20. / std::numbers::ln10) * log(level + 1e-12) - threshold, half = .5 * knee;
        T d = x > half ? slope * x : x < -1. * half ? -1. * expansion * x
            : (slope * (x + half) * (x + half) + expansion * (x - half) * (x - half)) / (2. * knee);
        if (range > 0.)
            d = range * tanh(d / range);
        d = d + rest;
        slow = lite::follow(slow, d, slowAttack, slowRelease);
        d = d + slowShare * (slow - d);
        lag = lite::follow(lag, d, lagAttack, lagRelease);
        return lag;
    }
};

/// The gain cell at a depth: gain times the sample through a saturating shaper whose ceiling and bias follow the depth.
template <class T> T cell(T u, T depth, T drive, T driveDepth, T bias, T biasDepth, bool shaped) {
    using std::exp, std::tanh;
    const T v = exp(depth * (-std::numbers::ln10 / 20.)) * u;
    if (!shaped)
        return v;
    const T ceiling = exp((drive - driveDepth * depth) * (std::numbers::ln10 / 20.)), b = bias + biasDepth * depth, t = tanh(b);
    return ceiling * (tanh(v / ceiling + b) - t) / (1. - t * t);
}

/// A biquad from an analog section's low-, band- and high-pass weights around one pole pair (all ones: flat).
lite::Coefficients<double> analog(const std::array<double, 5>& lowBandHighHzQ, double rate);
}  // namespace greybox

/// A dynamics device's Lite, one of two forms.
///
/// Sidechain (the shipped Lites): Light keeps the audio path and the gain element exact and drops the heavy sidechain
/// circuit; this drives the rail left on the gain element's control pin from the sense pin's voltage one sample earlier:
/// high-pass and peak biquads, gain into a tanh clip, a full-wave rectifier with a soft diode drop, an attack/release peak
/// detector and a monotone piecewise-linear map to control volts.
///
/// Whole (a "whole" section, the grey-box form above): no circuit runs. Pre biquad, the cell, post biquad and make-up; the
/// detector reads the pre biquad's output (feed-forward) or the cell's output one sample late (feedback).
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
    bool whole() const noexcept { return whole_; }
    void processWhole(float* samples, int frames) noexcept;
    static void design(double& b0, double& b1, double& b2, double& a1, double& a2, bool highPass, double hz, double q,
                       double db, double rate) noexcept;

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
        bool level = false;  // a level pot: its axis is the dB of its track fraction over the last 100 dB
    };
    std::vector<Control> controls;
    std::array<double, greybox::count> parameters{};
    /// A control's curve axis at a position, [0, 1]: a knob's taper (its track fraction, or its dB for a level pot), a switch's throw.
    static double axis(const Control& control, double position) noexcept;
    /// A curve's value on that axis: evenly spaced points for a knob, one per throw for a switch.
    static double curveAt(const std::vector<double>& values, int throws, double axis) noexcept;

private:
    static constexpr int tablePoints = 17;
    struct Biquad {
        double b0 = 1., b1 = 0., b2 = 0., a1 = 0., a2 = 0., z1 = 0., z2 = 0.;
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

    struct Curve {
        int parameter, control;
        std::vector<double> values;
    };
    std::array<double, greybox::count> base_{};
    std::vector<Curve> curves_;
    std::array<double, 5> preShape_{1., 1., 1., 1000., .5}, postShape_{1., 1., 1., 1000., .5};
    Biquad pre_, post_;
    greybox::Detector<double> detector_;
    bool whole_ = false, feedback_ = false, shaped_ = false, dirty_ = true;
    double cellOut_ = 0., makeup_ = 1.;
    void update() noexcept;
};

} // namespace livewdf
