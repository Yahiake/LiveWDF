#include "DynamicsLight.h"

#include "format/Json.h"
#include "devices/WrightOmega.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <numbers>
#include <tuple>
#include <utility>

namespace livewdf {
namespace {

double number(const wdf::json::Value& value, double fallback) {
    return value.isNumber() ? value.asDouble() : fallback;
}

// exp, ln and tanh for the detectors' feedback path, where each sample waits for the last: the exponent split as in WrightOmega.h, then
// the series to where its rest is under 3e-10 (relative for exp, absolute for the other two).
double quickExp(double x) noexcept {
    x = std::clamp(x, -700., 700.);
    const double shifted = x * std::numbers::log2e + 0x1.8p52, r = x - (shifted - 0x1.8p52) * std::numbers::ln2, r2 = r * r;
    const double series = 1. + r + r2 * (1. / 2 + 1. / 6 * r + r2 * (1. / 24 + 1. / 120 * r)) + r2 * r2 * r2 * (1. / 720 + 1. / 5040 * r + 1. / 40320 * r2);
    return series * std::bit_cast<double>((std::bit_cast<uint64_t>(shifted) + 1023) << 52);
}

double quickLog(double x) noexcept {
    const uint64_t bits = std::bit_cast<uint64_t>(x), above = bits - 0x3fe6a09e667f3bcdull;  // from the root of a half
    const double m = std::bit_cast<double>(bits - (above & 0xfff0000000000000ull)), s = (m - 1.) / (m + 1.), s2 = s * s, s4 = s2 * s2;
    return static_cast<double>(static_cast<int64_t>(above) >> 52) * std::numbers::ln2 + 2. * s * (1. + 1. / 3 * s2 + s4 * (1. / 5 + 1. / 7 * s2) + s4 * s4 * (1. / 9 + 1. / 11 * s2));
}

double quickTanh(double x) noexcept { return 1. - 2. / (quickExp(2. * x) + 1.); }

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

// Between the fitted positions a law moves geometrically, resting volts under zero in a straight line.
double DynamicsLight::Law::at() const noexcept {
    if (points == 1)
        return values[0];
    const double scaled = std::clamp(static_cast<double>(position), 0., 1.) * (points - 1);
    const int i = std::min(static_cast<int>(scaled), points - 2);
    const double from = values[static_cast<size_t>(i)], to = values[static_cast<size_t>(i + 1)];
    return from > 0. && to > 0. ? from * std::pow(to / from, scaled - i) : std::lerp(from, to, scaled - i);
}

double DynamicsLight::curveAt(const std::vector<double>& values, const Control& control, double position) noexcept {
    const double scaled = std::clamp(control.fraction(position), 0., 1.) * static_cast<double>(values.size() - 1);
    if (control.throws > 0)
        return values[static_cast<size_t>(std::lround(scaled))];
    const size_t i = std::min(static_cast<size_t>(scaled), values.size() - 2);
    return std::lerp(values[i], values[i + 1], scaled - static_cast<double>(i));
}

lite::Coefficients<double> greybox::analog(const std::array<double, 5>& w, double rate) {
    const double k = std::tan(std::numbers::pi * std::min(w[3], .45 * rate) / rate), q = w[4], norm = 1. / (1. + k / q + k * k);
    return {(w[0] * k * k + w[1] * k / q + w[2]) * norm, 2. * (w[0] * k * k - w[2]) * norm, (w[0] * k * k - w[1] * k / q + w[2]) * norm,
            2. * (k * k - 1.) * norm, (1. - k / q + k * k) * norm};
}

void greybox::Clip::set(double top, double shift) noexcept {
    ceiling = top, perVolt = 2. / top, straight = shift == 0., rise = 2. / (1. + std::exp(-2. * shift)), fall = 2. / (1. + std::exp(2. * shift));
}

double greybox::Clip::operator()(double x) const noexcept {
    if (const double u = .5 * perVolt * x, u2 = u * u; straight && u2 < 1e-2)  // tanh's series, within 3e-10
        return x * (1. - u2 * (1. / 3 - u2 * (2. / 15 - u2 * (17. / 315))));
    const double e = quickExp(x * perVolt);
    return ceiling * (e - 1.) / (fall + rise * e);
}

void greybox::Detector::set(const Values& p, double direction, Kind kind, double rate) noexcept {
    const auto keep = [&](Param hz) { return std::exp(-2. * std::numbers::pi * std::exp(p[hz]) / rate); };
    low_ = keep(lowCutHz), block_ = keep(kind == Kind::band ? lowCutHz : blockHz), high_ = 1. - keep(highCutHz);
    const auto c = analog({p[shelfLow], 1., p[shelfHigh], std::exp(p[shelfHz]), std::exp(p[shelfQ])}, rate);
    std::tie(b0_, b1_, b2_, a1_, a2_) = std::tuple{c[0], c[1], c[2], c[3], c[4]};
    top_ = std::exp(p[ceiling]), holdFor_ = static_cast<int>(rate * std::exp(p[holdFor]));
    clip_.set(kind == Kind::gate || kind == Kind::pump || kind == Kind::band ? 1e4 : std::exp(p[ceiling]), p[bias]);
    drive_ = std::pow(10., p[driveDb] / 20.), drop_ = kind == Kind::pump ? std::max(p[drop], 0.) : p[drop], sharpness_ = std::exp(-p[softness]);
    load_ = kind == Kind::coupled ? std::exp(p[load]) : 0., span_ = std::exp(p[span]);
    attack_ = 1. / (1. + rate * std::exp(p[attack]) + load_), passes_ = attack_ / sharpness_, hold_ = std::exp(-1. / (rate * std::exp(p[release])));
    slow_ = -std::expm1(-1. / (rate * std::exp(p[memory]))), couple_ = p[coupling] * slow_, share_ = p[share], rest_ = p[rest], sign_ = direction;
    average_ = -std::expm1(-1. / (rate * std::exp(p[average]))), slope_ = std::exp(p[slope]), kind_ = kind;
}

double greybox::Detector::operator()(double sense) noexcept {
    cut_ = low_ * (cut_ + sense - x1_), x1_ = sense;
    const double shelf = b0_ * cut_ + z1_;
    z1_ = b1_ * cut_ - a1_ * shelf + z2_, z2_ = b2_ * cut_ - a2_ * shelf;
    lag_ += high_ * (drive_ * shelf - lag_);
    const double clipped = clip_(lag_);
    const double step = clipped - y1_, held = (held_ > 0 ? 1. : hold_) * volts_ + couple_ * (memory_ - volts_);
    out_ = block_ * (out_ + clipped - y1_), y1_ = clipped;
    const auto charge = [&](double level, double into) {
        const double over = (level - drop_ - into) * sharpness_;
        return over < -36. ? 0. : passes_ * wdf::detail::omega4(over);
    };
    if (kind_ == Kind::coupled) {
        coupled_ = block_ * (coupled_ - step), volts_ = held;
        for (double* side : {&out_, &coupled_}) {
            const double passed = charge(*side, volts_);
            volts_ += passed, *side -= load_ * passed;
        }
    } else if (kind_ == Kind::pump) {
        const double before = std::exchange(coupled_, std::clamp(coupled_, out_ - drop_, out_ + drop_));
        volts_ = held + std::min(slope_ * std::abs(coupled_ - before), attack_ * std::max(top_ - held, 0.));
    } else {
        double level = std::abs(out_);
        if (kind_ != Kind::rectifier) {
            power_ += average_ * (out_ * out_ - power_);
            level = slope_ * .5 * quickLog(power_ + 1e-20);
            if (kind_ == Kind::band)
                whole_ += average_ * (sense * sense - whole_), level -= slope_ * .5 * quickLog(whole_ + top_ * top_);
            if (kind_ == Kind::gate)
                level = top_ + std::min(level, 0.), held_ = level > .5 * top_ ? holdFor_ : std::max(held_ - 1, 0);
        }
        volts_ = held + charge(level, held);
    }
    memory_ += slow_ * (volts_ - memory_);
    return rest_ + sign_ * span_ * (volts_ + share_ * (memory_ - volts_));
}

void greybox::Photocell::prepare(double rate) noexcept {
    attack = -std::expm1(-1. / (rate * part.attackSeconds)), release = -std::expm1(-1. / (rate * part.releaseSeconds)), span = 1. / part.brightOhms - dark,
    conductance = dark;
}

void greybox::OutputStage::set(const Values& p, int order, int grid, double rate) noexcept {
    clip_ = {std::exp(p[clipUp]), std::exp(p[clipDown]), order};
    grid_ = grid, volts_ = grid ? std::exp(p[gridVolts]) : 1e9;
    charge_ = -std::expm1(-1. / (rate * std::exp(p[gridCharge]))), keep_ = std::exp(-1. / (rate * std::exp(p[gridRelease])));
    pass_ = std::exp(-2. * std::numbers::pi * 2. / rate);
}

void greybox::Tone::set(const Values& p, double rate) noexcept {
    const double g = std::tan(std::numbers::pi * std::min(std::exp(p[toneHz]) / rate, .45));
    lowTo_ = std::pow(10., p[toneLow] / 20.), highTo_ = std::pow(10., p[toneHigh] / 20.), mix_ = g / (1. + g), glide_ = -std::expm1(-1. / (.01 * rate));
}

double greybox::light(std::vector<Photocell>& cells, double volts) noexcept {
    double sum = 0., lit = 0.;
    for (size_t i = 0; i < cells.size(); ++i) {
        auto& cell = cells[i];
        if (i == 0 || cell.part.gamma != cells[i - 1].part.gamma || cell.part.referenceVolts != cells[i - 1].part.referenceVolts)
            lit = volts <= 0. ? 0. : cell.part.gamma == 1. ? std::min(volts / cell.part.referenceVolts, 1.) : quickExp(cell.part.gamma * quickLog(std::min(volts / cell.part.referenceVolts, 1.)));
        const double target = cell.dark + cell.span * lit;
        sum += cell.conductance += (target > cell.conductance ? cell.attack : cell.release) * (target - cell.conductance);
    }
    return sum;
}

void greybox::EnvelopeFilter::prepare(double rate) noexcept {
    const auto follows = [rate](double seconds) { return -std::expm1(-1. / (rate * seconds)); };
    range_ = 1. / (2. * rate * p[capacitance]), cut_ = p[inputCut] / rate;
    attack_ = follows(p[attack]), release_ = follows(p[release]), smoothMix_ = follows(p[smooth]);
    mixTo_ = {}, mixTo_[p[filterOn] < .5 ? 3 : static_cast<size_t>(p[mode])] = p[output];
}

double greybox::EnvelopeFilter::operator()(double x, double& led, std::vector<Photocell>& cells, double glide) noexcept {
    const auto rail = [limit = p[audioLimit]](double v) { return std::clamp(v, -limit, limit); };
    gain_ += glide * (p[gain] - gain_), damping_ += glide * (p[damping] - damping_);
    const double g = range_ * (p[shunt] + light(cells, led)), b = damping_ + g;
    const double coupled = x - dc_;
    dc_ += cut_ * gain_ * coupled;
    const double in = rail(-gain_ * coupled);
    rect_ = lite::follow(rect_, std::clamp((in >= 0. ? p[detectorUp] : -p[detectorDown]) * in - p[detectorOffset], 0., p[detectorMax]), attack_, release_);
    smooth_ += smoothMix_ * (rect_ - smooth_);
    led = std::clamp(p[driveOffset] + p[driveDirection] * smooth_, 0., p[ledLimit]);
    const double high = rail(((2. - damping_) * in + b * band_ - low_) / (1. + b * g));
    const double band = rail(band_ - g * high), low = rail(low_ - g * band);
    band_ += 2. * (band - band_), low_ += 2. * (low - low_);
    double out = 0.;
    for (size_t i = 0; const double from : {low, band, high, in})
        mix_[i] += glide * (mixTo_[i] - mix_[i]), out += mix_[i++] * from;
    return out;
}

std::pair<double, double> greybox::Cell::at(double control) const noexcept {
    const double scaled = std::clamp((control - from) * perStep, 0., static_cast<double>(last));
    const int i = std::clamp(static_cast<int>(scaled), 0, last - 1);
    const double t = scaled - i;
    return {attenuation[i] + t * (attenuation[i + 1] - attenuation[i]), sense[i] + t * (sense[i + 1] - sense[i])};
}

void greybox::Cell::integrate() {
    perStep = 1. / step, last = static_cast<int>(attenuation.size()) - 1;
    gain.clear(), area.assign(1, 0.);
    for (const double a : attenuation)
        gain.push_back(1. / a);
    for (size_t i = 1; i < gain.size(); ++i)
        area.push_back(area.back() + (gain[i - 1] + gain[i]) / 2);
}

double greybox::Cell::bend(double control, double swing) const noexcept {
    const auto place = [&](double volts) {
        const double scaled = (volts - from) / step;
        const size_t i = std::min(static_cast<size_t>(std::max(0., scaled)), gain.size() - 2);
        return std::pair{i, scaled - static_cast<double>(i)};
    };
    const auto upTo = [&](double volts) {
        const auto [i, t] = place(volts);
        const double inside = std::clamp(t, 0., 1.);
        return area[i] + inside * (gain[i] + inside / 2 * (gain[i + 1] - gain[i])) + (t - inside) * gain[t > 1. ? i + 1 : i];
    };
    const auto [i, t] = place(control);
    const double wide = std::max(std::abs(swing) / step, 1e-3);
    return (upTo(control + wide * step) - upTo(control - wide * step)) / (2 * wide * std::lerp(gain[i], gain[i + 1], std::clamp(t, 0., 1.)));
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
        next.fitWarped = root["fit_warped"].asBool(false);
        next.direction_ = number(whole["direction"], 1.);
        next.dry_ = number(whole["dry"], 0.);
        next.clipFirst_ = whole["clip_before_makeup"].asBool(false), next.inputOrder_ = std::clamp(whole["input_clip_order"].asInt(0), 0, 4);
        next.inputClipFirst_ = whole["input_clip_before_level"].asBool(false), next.inputClipBehind_ = whole["input_clip_behind_element"].asBool(false);
        next.clipOrder_ = std::clamp(whole["clip_order"].asInt(0), 0, 4), next.grid_ = std::clamp(whole["clip_grid"].asInt(0), -1, 1);
        for (const auto& control : whole["controls"].arrVal)
            next.controls.push_back({control["name"].asString(""), control["throws"].asInt(0), number(control["default"], 0.),
                                     static_cast<float>(number(control["default"], 0.)), control["taper"].asString("Linear"),
                                     number(control["taper_mid"], 0.)});
        if (const auto& bypass = whole["bypass"]; bypass.isObject()) {
            next.bypass_ = next.switchKnobIndex(bypass["switch"].asString(""), bypass["throws"].asInt(0));
            next.bypassThrow_ = bypass["throw"].asInt(0), next.bypassGain_ = number(bypass["gain"], 1.);
        }
        const auto read = [&](const wdf::json::Value& from, Sidechain& side) {
            side.direction = number(from["direction"], 0.);
            side.kind = static_cast<greybox::Kind>(std::ranges::find(greybox::kinds, from["detector"].asString("rectifier")) - std::begin(greybox::kinds));
            if (side.kind > greybox::Kind::band)
                return false;
            if (side.kind == greybox::Kind::gate && root["version"].asInt(0) < 3)  // its level counted from shut, not from open
                return false;
            for (size_t p = 0; p < greybox::count; ++p) {
                const auto& entry = from["parameters"][greybox::names[p]];
                side.base[p] = number(entry["base"], 0.);
                for (size_t c = 0; c < next.controls.size(); ++c) {
                    Curve curve{p, c, {}, {}};
                    for (const auto& v : entry["curves"][next.controls[c].name].arrVal)
                        curve.values.push_back(number(v, 0.));
                    const auto& law = entry["laws"][next.controls[c].name].arrVal;
                    if (law.size() == 3)
                        curve.law = {number(law[0], 0.), number(law[1], 1.), number(law[2], 0.)};
                    else if (curve.values.empty())
                        continue;
                    else if (curve.values.size() < 2 || (next.controls[c].throws > 0 && curve.values.size() != static_cast<size_t>(next.controls[c].throws)))
                        return false;
                    next.toned_ = next.toned_ || p == greybox::toneLow || p == greybox::toneHigh;
                    side.curves.push_back(std::move(curve));
                }
            }
            return true;
        };
        next.twoSidechains_ = whole["second"].isObject();
        if (!read(whole, next.first_) || (next.twoSidechains_ && !read(whole["second"], next.second_)))
            return false;
        for (const auto& cell : whole["photocells"].arrVal) {
            auto& photo = next.photocells_.emplace_back();
            photo.part.brightOhms = number(cell["bright_ohms"], 4000.), photo.part.referenceVolts = number(cell["reference_v"], 1.);
            photo.part.gamma = number(cell["gamma"], 1.), photo.part.attackSeconds = number(cell["attack_s"], .002);
            photo.part.releaseSeconds = number(cell["release_s"], .02), photo.dark = 1. / number(cell["dark_ohms"], 1e7);
        }
        if (const auto& filter = whole["filter"]; filter.isObject()) {
            auto& laws = next.filter_.emplace().laws;
            for (size_t p = 0; p < laws.size(); ++p) {
                const auto& entry = filter[greybox::EnvelopeFilter::names[p]];
                const auto control = std::ranges::find(next.controls, entry["control"].asString(""), &Control::name);
                for (const auto& v : entry["values"].arrVal)
                    laws[p].values.push_back(number(v, 0.));
                laws[p].control = control == next.controls.end() ? -1 : static_cast<int>(control - next.controls.begin());
                const size_t values = laws[p].values.size();
                if (laws[p].control < 0 ? values != 1 : control->throws > 0 ? values != static_cast<size_t>(control->throws) : values < 2)
                    return false;
            }
        }
        for (const auto& table : whole["cells"].arrVal) {
            greybox::Cell cell{number(table["from"], 0.), number(table["step"], 1.), {}, {}};
            for (const auto& v : table["attenuation"].arrVal)
                cell.attenuation.push_back(number(v, 1.));
            for (const auto& v : table["sense"].arrVal)
                cell.sense.push_back(number(v, 1.));
            if (cell.attenuation.size() < 2 || cell.sense.size() != cell.attenuation.size())
                return false;
            cell.integrate();
            next.cells_.push_back(std::move(cell));
        }
        next.valve_ = number(whole["valve"], 0.);
        next.cellSwitch_ = next.cells_.size() > 1 ? static_cast<int>(std::ranges::find(next.controls, whole["cell_switch"].asString(""), &Control::name) - next.controls.begin()) : -1;
        if ((next.cells_.empty() && !next.filter_) || (next.cellSwitch_ >= 0 && (static_cast<size_t>(next.cellSwitch_) == next.controls.size() ||
                                                              next.controls[static_cast<size_t>(next.cellSwitch_)].throws != static_cast<int>(next.cells_.size()))))
            return false;
        for (const auto& [shape, name] : {std::pair{&next.preShape_, "pre"}, {&next.lowShape_, "low"}, {&next.postShape_, "post"}})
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
            target.values[static_cast<size_t>(i)] = std::max(number(values[static_cast<size_t>(i)], 1.), law == 4 ? -1.e9 : 1.e-7);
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
    for (auto [shape, biquad] : {std::pair{&preShape_, &pre_}, {&lowShape_, &low_}, {&postShape_, &post_}}) {
        const auto c = greybox::analog(*shape, rate_);
        std::tie(biquad->b0, biquad->b1, biquad->b2, biquad->a1, biquad->a2) = std::tuple{c[0], c[1], c[2], c[3], c[4]};
    }
    dirty_ = true;
    whole_ ? reset() : update();
}

greybox::Values DynamicsLight::valuesOf(const Sidechain& side) const noexcept {
    auto values = side.base;
    for (const auto& curve : side.curves) {
        const auto& control = controls[curve.control];
        values[curve.parameter] += curve.values.empty() ? curve.law.at(control.fraction(control.position), control.fraction(control.defaultPosition))
                                                        : curveAt(curve.values, control, control.position);
    }
    if (side.kind == greybox::Kind::gate)
        greybox::keepOpenEnd(values, side.base[greybox::rest], side.direction == 0. ? direction_ : side.direction);
    return values;
}

void DynamicsLight::update() noexcept {
    if (whole_) {
        using namespace greybox;
        restGlide_ += parameters[rest];
        parameters = valuesOf(first_);
        restGlide_ -= parameters[rest];
        detector_.set(parameters, direction_, first_.kind, rate_);
        if (twoSidechains_) {
            auto second = valuesOf(second_);
            if (second_.direction == 0.)
                second[rest] = parameters[rest];
            secondDetector_.set(second, second_.direction == 0. ? direction_ : second_.direction, second_.kind, rate_);
        }
        preTarget_ = std::pow(10., parameters[preDb] / 20.), makeupTarget_ = std::pow(10., parameters[makeupDb] / 20.);
        dryTarget_ = dry_ * std::pow(10., parameters[dryDb] / 20.);
        outputStage_.set(parameters, clipOrder_, grid_, rate_), tone_.set(parameters, rate_);
        inputClip_ = {std::exp(parameters[inputUp]), std::exp(parameters[inputDown]), inputOrder_};
        if (filter_) {
            for (size_t p = 0; p < filter_->laws.size(); ++p) {
                const auto& [control, values] = filter_->laws[p];
                filter_->p[p] = control < 0 ? values[0] : curveAt(values, controls[static_cast<size_t>(control)], controls[static_cast<size_t>(control)].position);
            }
            filter_->prepare(rate_);
        }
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
    pre_.z1 = pre_.z2 = low_.z1 = low_.z2 = post_.z1 = post_.z2 = 0.;
    if (!whole_)
        return;
    detector_ = secondDetector_ = {}, outputStage_.reset(), preGain_ = 0.;
    for (auto& cell : photocells_)
        cell.prepare(rate_);
    update();
    tone_.reset();
    control_ = photocells_.empty() ? parameters[greybox::rest] : greybox::light(photocells_, 0.);
    if (filter_)
        filter_->reset(), control_ = filter_->rest();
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

bool DynamicsLight::bypassed() const noexcept {
    return bypass_ >= 0 && std::lround(controls[static_cast<size_t>(bypass_)].position * static_cast<float>(controls[static_cast<size_t>(bypass_)].throws - 1)) == bypassThrow_;
}

void DynamicsLight::begin() noexcept {
    if (dirty_)
        update();
    const size_t cell = cellSwitch_ < 0 ? 0 : static_cast<size_t>(std::lround(controls[static_cast<size_t>(cellSwitch_)].position * static_cast<float>(cells_.size() - 1)));
    if (preGain_ <= 0.)
        cell_ = cell, cellMix_ = 1., bypassMix_ = bypassed() ? 1. : 0., preGain_ = preTarget_, makeup_ = makeupTarget_, dryGain_ = dryTarget_, restGlide_ = 0.;
    glide_ = -std::expm1(-1. / (.01 * rate_));  // a turned knob steps the levels and the rest volts once a block, which would buzz
    if (cell != cell_ && cellMix_ >= 1.)  // a throw during the glide waits for its end
        cellFrom_ = cell_, cell_ = cell, cellMix_ = 0.;
}

float DynamicsLight::play(float x) noexcept {
    if (filter_)
        return static_cast<float>((*filter_)(x, control_, photocells_, glide_));
    preGain_ += glide_ * (preTarget_ - preGain_), makeup_ += glide_ * (makeupTarget_ - makeup_), dryGain_ += glide_ * (dryTarget_ - dryGain_), restGlide_ -= glide_ * restGlide_;
    const double heard = pre_.process(x), in = inputOrder_ <= 0 || inputClipBehind_ ? preGain_ * heard : inputClipFirst_ ? preGain_ * inputClip_(heard) : inputClip_(preGain_ * heard);
    const auto through = [&](const greybox::Cell& cell) {
        const auto [attenuation, share] = cell.at(control_);
        return std::pair{in / attenuation * (valve_ > 0. ? cell.bend(control_, valve_ * in) : 1.), share};
    };
    auto [handed, senseShare] = through(cells_[cell_]);
    if (cellMix_ < 1.) {
        cellMix_ = std::min(cellMix_ + glide_, 1.);
        const auto [handedBefore, shareBefore] = through(cells_[cellFrom_]);
        handed += (1. - cellMix_) * (handedBefore - handed), senseShare += (1. - cellMix_) * (shareBefore - senseShare);
    }
    const double out = inputClipBehind_ ? inputClip_(handed) : handed;
    control_ = detector_(out * senseShare);
    if (twoSidechains_) {
        const double other = secondDetector_(out * senseShare);
        control_ = direction_ > 0. ? std::max(control_, other) : std::min(control_, other);
    }
    control_ += restGlide_;
    if (!photocells_.empty())
        control_ = greybox::light(photocells_, control_);
    const double dry = dryGain_ * x, driven = clipFirst_ ? makeup_ * outputStage_(out) + dry : outputStage_(makeup_ * out + dry);
    const double shaped = post_.process(low_.process(driven));
    return static_cast<float>(toned_ ? tone_(shaped) : shaped);
}

void DynamicsLight::end(float* samples, int frames) noexcept {
    // A bad host sample would stay in the filters and mute the device for good.
    if (frames > 0 && !std::isfinite(control_ + samples[frames - 1]))
        reset(), std::fill_n(samples, frames, 0.f);
}

std::optional<CompressorCurve> DynamicsLight::curve(double input, double output, const std::atomic<bool>& cancelled) {
    CompressorCurve curve;
    // Rising levels, each on from the last until 50 ms of it no longer differ, so a slow detector has little left to charge.
    std::vector<float> tone(static_cast<size_t>(std::lround(.05 * rate_)));
    long sample = 0;
    for (int i = 0; i < CompressorCurve::points; ++i) {
        curve.inDb[i] = static_cast<float>(-60. + 72. * i / (CompressorCurve::points - 1));
        const double peak = input * std::pow(10., curve.inDb[i] / 20.);
        double last = 1e9, now = 0.;
        for (int run = 0, still = 0; run < 60 && still < 3; ++run) {
            if (cancelled)
                return std::nullopt;
            for (auto& s : tone)
                s = static_cast<float>(peak * std::sin(2000. * std::numbers::pi * static_cast<double>(sample++) / rate_));
            processWhole(tone.data(), static_cast<int>(tone.size()));
            double sum = 0., square = 0.;
            for (const double s : tone)
                sum += s, square += s * s;
            const double n = static_cast<double>(tone.size());
            now = 10. * std::log10(2. * (square / n - sum / n * (sum / n)) + 1e-20);
            still = std::abs(now - last) < .002 ? still + 1 : 0;
            last = now;
        }
        curve.outDb[i] = static_cast<float>(now + 20. * std::log10(output));
    }
    // In each direction the detector's stages follow one another, so its slowest leads; a second cell or capacitor stretches it.
    const auto seconds = [this](greybox::Param p) { return std::exp(parameters[p]); };
    const double averaging = first_.kind == greybox::Kind::rectifier || first_.kind == greybox::Kind::pump ? 0. : seconds(greybox::average);
    std::array attack{std::max(seconds(greybox::attack), averaging), 0.}, release{std::max(seconds(greybox::release), averaging), 0.};
    attack[1] = attack[0], release[1] = std::max(release[0], parameters[greybox::coupling] > .05 ? seconds(greybox::memory) : 0.);
    if (!photocells_.empty()) {
        const auto [quick, slow] = std::ranges::minmax(photocells_, {}, [](const auto& cell) { return cell.part.releaseSeconds; });
        attack = {std::max(attack[0], quick.part.attackSeconds), std::max(attack[1], slow.part.attackSeconds)};
        release = {std::max(release[0], quick.part.releaseSeconds), std::max(release[1], slow.part.releaseSeconds)};
    }
    for (size_t i = 0; i < 2; ++i)
        curve.attackMs[i] = static_cast<float>(1000. * attack[i]), curve.releaseMs[i] = static_cast<float>(1000. * release[i]);
    return curve;
}

void DynamicsLight::processWhole(float* samples, int frames, DynamicsLight* twin, float* twinSamples) noexcept {
    begin();
    if (twin != nullptr)
        twin->begin();
    const bool bypass = bypassed();
    if (bypass && bypassMix_ >= 1.) {
        for (int n = 0; n < frames; ++n) {
            samples[n] *= static_cast<float>(bypassGain_);
            if (twin != nullptr)
                twinSamples[n] *= static_cast<float>(bypassGain_);
        }
        return;
    }
    const double rest = filter_ ? filter_->rest() : photocells_.empty() ? parameters[greybox::rest] : 0.;
    for (int n = 0; n < frames; ++n) {
        const float mix = static_cast<float>(bypassMix_ = std::clamp(bypassMix_ + (bypass ? glide_ : -glide_), 0., 1.));
        const auto blend = [&](float dry, float wet) { return mix > 0.f ? wet + mix * (dry * static_cast<float>(bypassGain_) - wet) : wet; };
        samples[n] = blend(samples[n], play(samples[n]));
        if (twin != nullptr) {
            twinSamples[n] = blend(twinSamples[n], twin->play(twinSamples[n]));
            twin->bypassMix_ = bypassMix_;
            control_ = twin->control_ = std::abs(twin->control_ - rest) > std::abs(control_ - rest) ? twin->control_ : control_;
        }
    }
    end(samples, frames);
    if (twin != nullptr)
        twin->end(twinSamples, frames);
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
    const double clipped = clip_ * quickTanh(driven / clip_);
    const double over = (std::sqrt(clipped * clipped + 1.e-8) - diode_) * sharpness_;
    return (over > 30. ? over : quickLog(1. + quickExp(over))) / sharpness_;
}

double DynamicsLight::follow(double rectified) noexcept {
    level_ = lite::follow(level_, rectified, attackMix_, releaseMix_);
    return controlAt(level_);
}

double DynamicsLight::controlAt(double level) const noexcept {
    double control = quiescent_;
    for (size_t j = 0; j < knots_.size(); ++j) {
        const double width = j + 1 < knots_.size() ? knots_[j + 1] - knots_[j] : 1.e300;
        control += slopes_[j] * std::clamp(level - knots_[j], 0., width);
    }
    return control;
}

} // namespace livewdf
