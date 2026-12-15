#include "DynamicsLight.h"

#include "GainLite.h"
#include "format/Json.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>

namespace livewdf {
namespace {

double number(const wdf::json::Value& value, double fallback) {
    return value.isNumber() ? value.asDouble() : fallback;
}

} // namespace

void DynamicsLight::design(double& b0, double& b1, double& b2, double& a1, double& a2, bool highPass, double hz,
                           double q, double db, double rate) noexcept {
    const double w = 2. * std::numbers::pi * std::min(hz, .45 * rate) / rate;
    const double cw = std::cos(w), alpha = std::sin(w) / (2. * q), A = std::pow(10., db / 40.);
    const double a0 = highPass ? 1. + alpha : 1. + alpha / A;
    b0 = (highPass ? (1. + cw) / 2. : 1. + alpha * A) / a0;
    b1 = (highPass ? -(1. + cw) : -2. * cw) / a0;
    b2 = (highPass ? (1. + cw) / 2. : 1. - alpha * A) / a0;
    a1 = -2. * cw / a0;
    a2 = (highPass ? 1. - alpha : 1. - alpha / A) / a0;
}

double DynamicsLight::Biquad::process(double x) noexcept {
    const double y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
}

// Between the fitted positions a law moves geometrically.
double DynamicsLight::Law::at() const noexcept {
    if (points == 1)
        return values[0];
    const double scaled = std::clamp(static_cast<double>(position), 0., 1.) * (points - 1);
    const int i = std::min(static_cast<int>(scaled), points - 2);
    return values[static_cast<size_t>(i)]
        * std::pow(values[static_cast<size_t>(i + 1)] / values[static_cast<size_t>(i)], scaled - i);
}

bool DynamicsLight::load(const std::string& json, double rate) {
    wdf::json::Value root;
    std::string error;
    if (!wdf::json::Value::parse(json, root, error) || root["format"].asString("") != "livewdf-dynamics-light")
        return false;
    // On the heap: it holds a power-amp model of hundreds of KB and macOS gives worker threads 512 KB of stack.
    const auto owned = std::make_unique<DynamicsLight>();
    auto& next = *owned;
    for (const auto& id : root["removed"].arrVal)
        next.removed.push_back(id.asString(""));
    next.controlPart = root["control"]["part"].asString("");
    next.controlPin = root["control"]["pin"].asInt(0);
    next.sensePart = root["sense"]["part"].asString("");
    next.sensePin = root["sense"]["pin"].asInt(0);
    next.highPassHz_ = number(root["highpass"]["hz"], 30.);
    next.highPassQ_ = number(root["highpass"]["q"], .707);
    next.peakHz_ = number(root["peak"]["hz"], 1000.);
    next.peakQ_ = number(root["peak"]["q"], .7);
    next.clip_ = number(root["clip_volts"], 1.);
    next.diode_ = number(root["diode_volts"], .6);
    next.sharpness_ = number(root["diode_sharpness"], 20.);
    next.quiescent_ = number(root["quiescent_volts"], 0.);
    for (const auto& knot : root["knots"].arrVal)
        next.knots_.push_back(number(knot, 0.));
    for (const auto& slope : root["slopes"].arrVal)
        next.slopes_.push_back(number(slope, 0.));
    const auto& whole = root["whole"];
    next.whole_ = whole.isObject();
    for (size_t law = 0; law < next.laws_.size(); ++law) {
        const auto& entry = law == 7 ? root["quiescent"]
            : law < 4 ? root[std::array{"attack", "release", "gain", "peak_gain"}[law]]
                      : whole[std::array{"input_gain", "sense_gain", "output_gain"}[law - 4]];
        const auto& values = entry["values"].arrVal;
        // A knob that moves the control's resting volts (the CS-3 Sustain) is optional; without it they stay put.
        if (law == 7 && values.empty()) {
            next.laws_[law].values[0] = next.quiescent_;
            continue;
        }
        if (law >= 4 && law < 7 && !next.whole_) {
            next.laws_[law].values[0] = 1.;
            continue;
        }
        if (values.empty() || values.size() > static_cast<size_t>(tablePoints))
            return false;
        auto& target = next.laws_[law];
        target.knob = entry["knob"].asString("");
        target.points = static_cast<int>(values.size());
        for (int i = 0; i < target.points; ++i)
            target.values[static_cast<size_t>(i)] = std::max(number(values[static_cast<size_t>(i)], 1.), 1.e-7);
    }
    if (next.whole_) {
        next.inputHz_ = number(whole["input_highpass"]["hz"], 20.);
        next.inputQ_ = number(whole["input_highpass"]["q"], .707);
        next.senseHz_ = number(whole["sense_highpass"]["hz"], 30.);
        next.senseQ_ = number(whole["sense_highpass"]["q"], .707);
        next.sensePeakHz_ = number(whole["sense_peak"]["hz"], 1000.);
        next.sensePeakQ_ = number(whole["sense_peak"]["q"], .7);
        next.sensePeakDb_ = number(whole["sense_peak"]["gain_db"], 0.);
        // A photoresistor cell keys its gain on the log of the cells' total conductance, which follows the
        // control volts through each cell's own attack and release; any other cell keys on the volts.
        for (const auto& photo : whole["cell"]["photo"].arrVal) {
            PhotoCell cell;
            cell.dark = 1. / number(photo["dark_ohms"], 1.e7);
            cell.span = 1. / number(photo["bright_ohms"], 1000.) - cell.dark;
            cell.reference = number(photo["reference_volts"], 1.);
            cell.gamma = number(photo["gamma"], 1.);
            cell.attackSeconds = number(photo["attack_seconds"], .01);
            cell.releaseSeconds = number(photo["release_seconds"], .1);
            cell.conductance = cell.dark;
            next.photo_.push_back(cell);
        }
        for (const auto& volts : whole["cell"][next.photo_.empty() ? "control_volts" : "log_conductance"].arrVal)
            next.cellVolts_.push_back(number(volts, 0.));
        for (const auto& gain : whole["cell"]["gain"].arrVal)
            next.cellGain_.push_back(number(gain, 1.));
        if (next.cellVolts_.size() < 2 || next.cellVolts_.size() != next.cellGain_.size()
            || !next.layers_.load(whole["layers"].serialize(), rate))
            return false;
    } else if (next.removed.empty() || next.controlPart.empty() || next.sensePart.empty()) {
        return false;
    }
    if (next.knots_.size() != next.slopes_.size() || next.clip_ <= 0.)
        return false;
    *this = std::move(next);
    return true;
}

void DynamicsLight::prepare(double sampleRate) noexcept {
    rate_ = sampleRate;
    design(highPass_.b0, highPass_.b1, highPass_.b2, highPass_.a1, highPass_.a2, true, highPassHz_, highPassQ_, 0.,
           rate_);
    for (auto& cell : photo_) {
        cell.attack = -std::expm1(-1. / (rate_ * cell.attackSeconds));
        cell.release = -std::expm1(-1. / (rate_ * cell.releaseSeconds));
    }
    design(inputHighPass_.b0, inputHighPass_.b1, inputHighPass_.b2, inputHighPass_.a1, inputHighPass_.a2, true,
           inputHz_, inputQ_, 0., rate_);
    design(senseHighPass_.b0, senseHighPass_.b1, senseHighPass_.b2, senseHighPass_.a1, senseHighPass_.a2, true,
           senseHz_, senseQ_, 0., rate_);
    design(sensePeak_.b0, sensePeak_.b1, sensePeak_.b2, sensePeak_.a1, sensePeak_.a2, false, sensePeakHz_,
           sensePeakQ_, sensePeakDb_, rate_);
    update();
}

void DynamicsLight::update() noexcept {
    attackMix_ = -std::expm1(-1. / (rate_ * laws_[0].at()));
    releaseMix_ = -std::expm1(-1. / (rate_ * laws_[1].at()));
    gain_ = laws_[2].at();
    inputGain_ = laws_[4].at();
    senseGain_ = laws_[5].at();
    outputGain_ = laws_[6].at();
    quiescent_ = laws_[7].at();
    design(peak_.b0, peak_.b1, peak_.b2, peak_.a1, peak_.a2, false, peakHz_, peakQ_, 20. * std::log10(laws_[3].at()),
           rate_);
}

void DynamicsLight::reset() noexcept {
    highPass_.z1 = highPass_.z2 = peak_.z1 = peak_.z2 = level_ = sense = 0.;
    settled_ = false;
    for (auto* section : {&inputHighPass_, &senseHighPass_, &sensePeak_})
        section->z1 = section->z2 = 0.;
    control_ = quiescent_;
    for (auto& cell : photo_)
        cell.conductance = cell.dark;
    layers_.reset();
}

// Knobs past the laws are the layers' own, offset by the law count.
int DynamicsLight::knobIndex(const std::string& name) const noexcept {
    const auto law = std::ranges::find(laws_, name, &Law::knob);
    if (!name.empty() && law != laws_.end())
        return static_cast<int>(law - laws_.begin());
    const int layer = whole_ ? layers_.knobIndex(name) : -1;
    return layer < 0 ? -1 : static_cast<int>(laws_.size()) + layer;
}

int DynamicsLight::switchKnobIndex(const std::string& name, int throws) const noexcept {
    const int law = knobIndex(name);
    return law >= 0 && law < static_cast<int>(laws_.size()) && laws_[static_cast<size_t>(law)].points == throws ? law : -1;
}

void DynamicsLight::setKnob(int index, float position) noexcept {
    if (index >= static_cast<int>(laws_.size())) {
        layers_.setKnob(index - static_cast<int>(laws_.size()), position);
        return;
    }
    laws_[static_cast<size_t>(index)].position = position;
    update();
}

void DynamicsLight::processWhole(float* samples, int frames) noexcept {
    for (int n = 0; n < frames; ++n) {
        double key = control_;
        if (!photo_.empty()) {
            double total = 0.;
            for (auto& cell : photo_) {
                const double target = cell.dark
                    + cell.span * std::pow(std::clamp(control_ / cell.reference, 0., 1.), cell.gamma);
                cell.conductance += (target > cell.conductance ? cell.attack : cell.release) * (target - cell.conductance);
                total += cell.conductance;
            }
            key = std::log(total);
        }
        const auto upper = std::ranges::upper_bound(cellVolts_, key);
        const size_t i = static_cast<size_t>(std::clamp<std::ptrdiff_t>(upper - cellVolts_.begin(), 1,
                                                                          static_cast<std::ptrdiff_t>(cellVolts_.size()) - 1));
        const double t = std::clamp((key - cellVolts_[i - 1]) / (cellVolts_[i] - cellVolts_[i - 1]), 0., 1.);
        const double cell = cellGain_[i - 1] + t * (cellGain_[i] - cellGain_[i - 1]);
        const double after = cell * inputGain_ * inputHighPass_.process(samples[n]);
        control_ = process(senseGain_ * sensePeak_.process(senseHighPass_.process(after)));
        samples[n] = static_cast<float>(after);
    }
    layers_.process(samples, frames);
    for (int n = 0; n < frames; ++n)
        samples[n] = static_cast<float>(samples[n] * outputGain_);
}

// The state a biquad holds after a constant input forever.
double DynamicsLight::Biquad::settle(double x) noexcept {
    const double y = (b0 + b1 + b2) / (1. + a1 + a2) * x;
    z2 = b2 * x - a2 * y;
    z1 = b1 * x - a1 * y + z2;
    return y;
}

double DynamicsLight::rectify(double input) noexcept {
    // The sense pin starts at its operating point, not at zero: settle the filters there so the first samples
    // do not read a step and open the gain element before anything plays.
    if (!settled_ && input != 0.) {
        peak_.settle(highPass_.settle(input));
        settled_ = true;
    }
    const double driven = gain_ * peak_.process(highPass_.process(input));
    const double clipped = clip_ * std::tanh(driven / clip_);
    const double over = (std::sqrt(clipped * clipped + 1.e-8) - diode_) * sharpness_;
    return (over > 30. ? over : std::log1p(std::exp(over))) / sharpness_;
}

double DynamicsLight::follow(double rectified) noexcept {
    level_ = lite::follow(level_, rectified, attackMix_, releaseMix_);
    double control = quiescent_;
    for (size_t j = 0; j < knots_.size(); ++j) {
        const double width = j + 1 < knots_.size() ? knots_[j + 1] - knots_[j] : 1.e300;
        control += slopes_[j] * std::clamp(level_ - knots_[j], 0., width);
    }
    return control;
}

} // namespace livewdf
