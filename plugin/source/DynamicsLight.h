#pragma once

#include "SuperSimplePowerAmp.h"

#include <array>
#include <string>
#include <vector>

namespace livewdf {

/// A dynamics device's fitted sidechain. Light keeps the audio path and the gain element exact and drops the
/// heavy sidechain circuit; this drives the rail left on the gain element's control pin from the sense pin's
/// voltage one sample earlier: high-pass and peak biquads, gain into a tanh clip, a full-wave or square-law rectifier
/// or a true-RMS one read in the log domain, with a soft diode drop, an attack/release peak detector and a monotone
/// piecewise-linear map to control volts.
///
/// A profile with a "whole" section replaces the audio path as well: an input stage, the gain cell as a
/// fitted gain law of the control volts, fitted SuperSimple layers after it with the output pot's law, and a
/// sense filter from the cell's output that feeds the sidechain, so no circuit runs at all.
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

private:
    static constexpr int tablePoints = 17;
    struct Biquad {
        double b0 = 1., b1 = 0., b2 = 0., a1 = 0., a2 = 0., z1 = 0., z2 = 0.;
        double process(double x) noexcept;
        double settle(double x) noexcept;
    };
    /// Attack and release seconds, sidechain gain, peak gain, for a whole device the input, sense and output
    /// gains, the control's resting volts, the control map's scale and an offset volts added to it: each the
    /// product (the offset the sum) of tables sampled at evenly spaced positions of the knob or switch that moves it.
    struct Table {
        int slot = -1;
        std::array<double, tablePoints> values{};
        int points = 1;
        double at(float position, bool additive) const noexcept;
    };
    struct Law {
        std::vector<Table> tables;
        bool additive = false;
        double at(const std::vector<float>& positions) const noexcept;
    };
    static constexpr int slotLimit = 16;

    Biquad highPass_, peak_;
    double highPassHz_ = 30., highPassQ_ = .707, peakHz_ = 1000., peakQ_ = .7;
    double clip_ = 1., diode_ = .6, sharpness_ = 20., quiescent_ = 0.;
    bool square_ = false, rms_ = false;
    double rmsSeconds_ = .008, rmsMix_ = 1., meanSquare_ = 0.;
    std::vector<double> knots_, slopes_;
    std::array<Law, 10> laws_{};
    std::vector<std::string> slots_;
    std::vector<float> positions_;
    double rate_ = 48000., attackMix_ = 1., releaseMix_ = 1., gain_ = 1., level_ = 0., scale_ = 1., offset_ = 0.;
    bool settled_ = false;

    bool whole_ = false;
    Biquad inputHighPass_, senseHighPass_, sensePeak_;
    double inputHz_ = 20., inputQ_ = .707, senseHz_ = 30., senseQ_ = .707;
    double sensePeakHz_ = 1000., sensePeakQ_ = .7, sensePeakDb_ = 0., control_ = 0., inputGain_ = 1., senseGain_ = 1.,
           outputGain_ = 1.;
    struct PhotoCell {
        double dark = 1.e-7, span = 1.e-3, reference = 1., gamma = 1., attackSeconds = .01, releaseSeconds = .1;
        double attack = 1., release = 1., conductance = 1.e-7;
    };
    std::vector<PhotoCell> photo_;
    std::vector<double> cellVolts_, cellGain_;
    SuperSimplePowerAmp layers_;
    void update() noexcept;
};

} // namespace livewdf
