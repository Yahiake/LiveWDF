#include "DynamicsLight.h"

#include "format/Json.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace livewdf {
namespace {

double number(const wdf::json::Value& value, double fallback) {
    return value.isNumber() ? value.asDouble() : fallback;
}

void design(double& b0, double& b1, double& b2, double& a1, double& a2, bool highPass, double hz, double q,
            double db, double rate) noexcept {
    const double w = 2. * std::numbers::pi * std::min(hz, .45 * rate) / rate;
    const double cw = std::cos(w), alpha = std::sin(w) / (2. * q), A = std::pow(10., db / 40.);
    const double a0 = highPass ? 1. + alpha : 1. + alpha / A;
    b0 = (highPass ? (1. + cw) / 2. : 1. + alpha * A) / a0;
    b1 = (highPass ? -(1. + cw) : -2. * cw) / a0;
    b2 = (highPass ? (1. + cw) / 2. : 1. - alpha * A) / a0;
    a1 = -2. * cw / a0;
    a2 = (highPass ? 1. - alpha : 1. - alpha / A) / a0;
}

} // namespace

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

bool DynamicsLight::load(const std::string& json) {
    wdf::json::Value root;
    std::string error;
    if (!wdf::json::Value::parse(json, root, error) || root["format"].asString("") != "livewdf-dynamics-light")
        return false;
    DynamicsLight next;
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
    next.peakDb_ = number(root["peak"]["gain_db"], 0.);
    next.clip_ = number(root["clip_volts"], 1.);
    next.diode_ = number(root["diode_volts"], .6);
    next.sharpness_ = number(root["diode_sharpness"], 20.);
    next.quiescent_ = number(root["quiescent_volts"], 0.);
    for (const auto& knot : root["knots"].arrVal)
        next.knots_.push_back(number(knot, 0.));
    for (const auto& slope : root["slopes"].arrVal)
        next.slopes_.push_back(number(slope, 0.));
    for (size_t law = 0; law < next.laws_.size(); ++law) {
        const auto& entry = root[std::array{"attack", "release", "gain"}[law]];
        const auto& values = entry["values"].arrVal;
        if (values.empty() || values.size() > static_cast<size_t>(tablePoints))
            return false;
        auto& target = next.laws_[law];
        target.knob = entry["knob"].asString("");
        target.points = static_cast<int>(values.size());
        for (int i = 0; i < target.points; ++i)
            target.values[static_cast<size_t>(i)] = std::max(number(values[static_cast<size_t>(i)], 1.), 1.e-7);
    }
    if (next.removed.empty() || next.controlPart.empty() || next.sensePart.empty()
        || next.knots_.size() != next.slopes_.size() || next.clip_ <= 0.)
        return false;
    *this = std::move(next);
    return true;
}

void DynamicsLight::prepare(double sampleRate) noexcept {
    rate_ = sampleRate;
    design(highPass_.b0, highPass_.b1, highPass_.b2, highPass_.a1, highPass_.a2, true, highPassHz_, highPassQ_, 0.,
           rate_);
    design(peak_.b0, peak_.b1, peak_.b2, peak_.a1, peak_.a2, false, peakHz_, peakQ_, peakDb_, rate_);
    update();
}

void DynamicsLight::update() noexcept {
    attackMix_ = -std::expm1(-1. / (rate_ * laws_[0].at()));
    releaseMix_ = -std::expm1(-1. / (rate_ * laws_[1].at()));
    gain_ = laws_[2].at();
}

void DynamicsLight::reset() noexcept {
    highPass_.z1 = highPass_.z2 = peak_.z1 = peak_.z2 = level_ = sense = 0.;
}

int DynamicsLight::knobIndex(const std::string& name) const noexcept {
    const auto law = std::ranges::find(laws_, name, &Law::knob);
    return name.empty() || law == laws_.end() ? -1 : static_cast<int>(law - laws_.begin());
}

void DynamicsLight::setKnob(int index, float position) noexcept {
    laws_[static_cast<size_t>(index)].position = position;
    update();
}

double DynamicsLight::process(double input) noexcept {
    const double driven = gain_ * peak_.process(highPass_.process(input));
    const double clipped = clip_ * std::tanh(driven / clip_);
    const double over = (std::sqrt(clipped * clipped + 1.e-8) - diode_) * sharpness_;
    const double rectified = (over > 30. ? over : std::log1p(std::exp(over))) / sharpness_;
    level_ += (rectified > level_ ? attackMix_ : releaseMix_) * (rectified - level_);
    double control = quiescent_;
    for (size_t j = 0; j < knots_.size(); ++j) {
        const double width = j + 1 < knots_.size() ? knots_[j + 1] - knots_[j] : 1.e300;
        control += slopes_[j] * std::clamp(level_ - knots_[j], 0., width);
    }
    return control;
}

} // namespace livewdf
