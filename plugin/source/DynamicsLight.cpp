#include "DynamicsLight.h"

#include "format/Json.h"
#include "spice/Circuit.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <tuple>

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

double DynamicsLight::axis(const Control& control, double position) noexcept {
    if (control.throws > 0)
        return position;
    const double fraction = wdf::taperFraction(position, wdf::potTaperNamed(control.taper), control.taperMid);
    if (control.level)
        return std::clamp(1. + std::log10(std::max(fraction, 1e-9)) / 5., 0., 1.);
    // a pot that sets a sidechain gain or a time moves its parameter as the log of its fraction near zero, so the curve's six
    // points sit at fractions 0, .03, .1, .25, .5 and 1
    constexpr std::array<double, 6> knots{0., .03, .1, .25, .5, 1.};
    const auto k = std::min<size_t>(static_cast<size_t>(std::upper_bound(knots.begin(), knots.end(), fraction) - knots.begin()), knots.size() - 1) - 1;
    return std::clamp((static_cast<double>(k) + (fraction - knots[k]) / (knots[k + 1] - knots[k])) / (knots.size() - 1), 0., 1.);
}

double DynamicsLight::curveAt(const std::vector<double>& values, int throws, double axis) noexcept {
    const double scaled = std::clamp(axis, 0., 1.) * static_cast<double>(values.size() - 1);
    if (throws > 0)
        return values[static_cast<size_t>(std::lround(scaled))];
    const size_t i = std::min(static_cast<size_t>(scaled), values.size() - 2);
    return values[i] + (scaled - static_cast<double>(i)) * (values[i + 1] - values[i]);
}

lite::Coefficients<double> greybox::analog(const std::array<double, 5>& w, double rate) {
    const double k = std::tan(std::numbers::pi * std::min(w[3], .45 * rate) / rate), q = w[4], norm = 1. / (1. + k / q + k * k);
    return {(w[0] * k * k + w[1] * k / q + w[2]) * norm, 2. * (w[0] * k * k - w[2]) * norm, (w[0] * k * k - w[1] * k / q + w[2]) * norm,
            2. * (k * k - 1.) * norm, (1. - k / q + k * k) * norm};
}

bool DynamicsLight::load(const std::string& json, double) {
    wdf::json::Value root;
    std::string error;
    if (!wdf::json::Value::parse(json, root, error) || root["format"].asString("") != "livewdf-dynamics-light")
        return false;
    DynamicsLight next;
    const auto& whole = root["whole"];
    if (whole.isObject()) {
        next.whole_ = true;
        next.feedback_ = whole["feedback"].asBool(false);
        next.detector_.square = whole["square"].asBool(false);
        next.shaped_ = whole["shaped"].asBool(false);
        for (const auto& control : whole["controls"].arrVal)
            next.controls.push_back({control["name"].asString(""), control["throws"].asInt(0), number(control["default"], 0.),
                                     static_cast<float>(number(control["default"], 0.)), control["taper"].asString("Linear"),
                                     number(control["taper_mid"], 0.), control["level"].asBool(false)});
        for (int p = 0; p < greybox::count; ++p) {
            const auto& entry = whole["parameters"][greybox::names[p]];
            next.base_[static_cast<size_t>(p)] = number(entry["base"], greybox::identity[static_cast<size_t>(p)]);
            for (size_t c = 0; c < next.controls.size(); ++c) {
                std::vector<double> values;
                for (const auto& v : entry["curves"][next.controls[c].name].arrVal)
                    values.push_back(number(v, 0.));
                if (values.empty())
                    continue;
                if (values.size() < 2 || (next.controls[c].throws > 0 && values.size() != static_cast<size_t>(next.controls[c].throws)))
                    return false;
                next.curves_.push_back({p, static_cast<int>(c), std::move(values)});
            }
        }
        for (const auto& [shape, name] : {std::pair{&next.preShape_, "pre"}, {&next.postShape_, "post"}})
            for (size_t i = 0; i < 5; ++i)
                (*shape)[i] = number(whole[name].arrVal.size() == 5 ? whole[name].arrVal[i] : wdf::json::Value{}, (*shape)[i]);
        *this = std::move(next);
        return true;
    }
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
    for (size_t law = 0; law < next.laws_.size(); ++law) {
        const auto& entry = root[std::array{"attack", "release", "gain", "peak_gain", "quiescent"}[law]];
        const auto& values = entry["values"].arrVal;
        // A knob that moves the control's resting volts (the CS-3 Sustain) is optional; without it they stay put.
        if (law == 4 && values.empty()) {
            next.laws_[law].values[0] = next.quiescent_;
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
    if (next.removed.empty() || next.controlPart.empty() || next.sensePart.empty() || next.knots_.size() != next.slopes_.size()
        || next.clip_ <= 0.)
        return false;
    *this = std::move(next);
    return true;
}

void DynamicsLight::prepare(double sampleRate) noexcept {
    rate_ = sampleRate;
    design(highPass_.b0, highPass_.b1, highPass_.b2, highPass_.a1, highPass_.a2, true, highPassHz_, highPassQ_, 0., rate_);
    for (auto [shape, biquad] : {std::pair{&preShape_, &pre_}, {&postShape_, &post_}}) {
        const auto c = greybox::analog(*shape, rate_);
        std::tie(biquad->b0, biquad->b1, biquad->b2, biquad->a1, biquad->a2) = std::tuple{c[0], c[1], c[2], c[3], c[4]};
    }
    dirty_ = true;
    update();
}

void DynamicsLight::update() noexcept {
    if (whole_) {
        using namespace greybox;
        parameters = base_;
        for (const auto& curve : curves_) {
            const auto& control = controls[static_cast<size_t>(curve.control)];
            parameters[static_cast<size_t>(curve.parameter)] += curveAt(curve.values, control.throws, axis(control, control.position));
        }
        const auto at = [&](Param p) { return parameters[static_cast<size_t>(p)]; };
        auto& d = detector_;
        d.sidechain = lite::rbj(lite::Shape::lowCut, std::exp(at(sidechainHz)), 0., .707, rate_);
        std::tie(d.threshold, d.slope, d.expansion, d.knee, d.range, d.rest) = std::tuple{at(threshold), at(slope), at(expansion), std::max(at(knee), .01), at(range), at(rest)};
        const auto timed = [&](Param p) { return mix(at(p), rate_); };
        std::tie(d.attack, d.release, d.average) = std::tuple{timed(attack), timed(release), timed(average)};
        std::tie(d.slowShare, d.slowAttack, d.slowRelease, d.lagAttack, d.lagRelease) = std::tuple{at(slowShare), timed(slowAttack), timed(slowRelease), timed(lagAttack), timed(lagRelease)};
        makeup_ = std::pow(10., at(makeup) / 20.);
        dirty_ = false;
        return;
    }
    attackMix_ = -std::expm1(-1. / (rate_ * laws_[0].at()));
    releaseMix_ = -std::expm1(-1. / (rate_ * laws_[1].at()));
    gain_ = laws_[2].at();
    quiescent_ = laws_[4].at();
    design(peak_.b0, peak_.b1, peak_.b2, peak_.a1, peak_.a2, false, peakHz_, peakQ_, 20. * std::log10(laws_[3].at()), rate_);
}

void DynamicsLight::reset() noexcept {
    highPass_.z1 = highPass_.z2 = peak_.z1 = peak_.z2 = level_ = sense = 0.;
    settled_ = false;
    pre_.z1 = pre_.z2 = post_.z1 = post_.z2 = cellOut_ = 0.;
    auto& d = detector_;
    d.z1 = d.z2 = d.mean = d.level = d.slow = d.lag = 0.;
}

int DynamicsLight::knobIndex(const std::string& name) const noexcept {
    if (whole_) {
        const auto control = std::ranges::find(controls, name, &Control::name);
        return control != controls.end() && control->throws == 0 ? static_cast<int>(control - controls.begin()) : -1;
    }
    const auto law = std::ranges::find(laws_, name, &Law::knob);
    return !name.empty() && law != laws_.end() ? static_cast<int>(law - laws_.begin()) : -1;
}

int DynamicsLight::switchKnobIndex(const std::string& name, int throws) const noexcept {
    if (whole_) {
        const auto control = std::ranges::find(controls, name, &Control::name);
        return control != controls.end() && control->throws == throws ? static_cast<int>(control - controls.begin()) : -1;
    }
    const int law = knobIndex(name);
    return law >= 0 && laws_[static_cast<size_t>(law)].points == throws ? law : -1;
}

void DynamicsLight::setKnob(int index, float position) noexcept {
    if (whole_) {
        auto& control = controls[static_cast<size_t>(index)];
        dirty_ = dirty_ || control.position != position;
        control.position = position;
        return;
    }
    laws_[static_cast<size_t>(index)].position = position;
    update();
}

void DynamicsLight::processWhole(float* samples, int frames) noexcept {
    if (dirty_)
        update();
    using namespace greybox;
    const auto at = [&](Param p) { return parameters[static_cast<size_t>(p)]; };
    for (int n = 0; n < frames; ++n) {
        const double u = pre_.process(samples[n]);
        const double depth = detector_.depth(feedback_ ? cellOut_ : u);
        cellOut_ = cell(u, depth, at(drive), at(driveDepth), at(bias), at(biasDepth), shaped_);
        samples[n] = static_cast<float>(makeup_ * post_.process(cellOut_));
    }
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
