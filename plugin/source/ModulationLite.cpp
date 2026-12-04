#include "ModulationLite.h"

#include "format/Json.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace livewdf {
namespace {

std::vector<double> numbers(const wdf::json::Value& list) {
    std::vector<double> out;
    for (const auto& value : list.arrVal)
        out.push_back(value.asDouble());
    return out;
}

} // namespace

double ModulationLite::Biquad::process(double x) noexcept {
    const double y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
}

bool ModulationLite::load(const std::string& json, double rate) {
    wdf::json::Value parsed;
    std::string error;
    if (!wdf::json::Value::parse(json, parsed, error))
        return false;
    if (parsed["kind"].asString() != "modulation-lite")
        return false;
    ModulationLite next;
    for (const auto& part : parsed["lfo"]["parts"].arrVal)
        next.lfoParts.push_back(part.asString());
    next.lfoOutput = parsed["lfo"]["output"].asString();
    next.colorSwitch = parsed["lfo"]["color"].asString();
    next.lo_ = parsed["control"]["lo"].asDouble();
    next.hi_ = parsed["control"]["hi"].asDouble();
    next.knots_ = numbers(parsed["control"]["knots_log2_hz"]);
    next.attackSeconds_ = parsed["control"]["attack_s"].asDouble();
    next.releaseSeconds_ = parsed["control"]["release_s"].asDouble();
    next.lagGamma_ = parsed["control"]["lag_gamma"].asDouble(1.);
    next.offsets_ = numbers(parsed["stages"]["offset_log2"]);
    next.nyquist_ = numbers(parsed["stages"]["nyquist_gain"]);
    next.signalK_ = numbers(parsed["stages"]["signal_k"]);
    next.signalQ_ = numbers(parsed["stages"]["signal_q"]);
    next.signalK_.resize(next.offsets_.size());
    next.signalQ_.resize(next.offsets_.size());
    const auto& loop = parsed["loop"];
    next.tap_ = loop["tap"].asInt();
    const auto pair = [](const wdf::json::Value& list) { return std::array{list[0].asDouble(), list[list.arrVal.size() - 1].asDouble()}; };
    next.g_ = pair(loop["g"]);
    next.inputGain_ = pair(loop["input_gain"]);
    next.thumpGain_ = pair(parsed["thump"]["gain"]);
    next.highPassHz_ = loop["highpass_hz_gain"][0].asDouble();
    next.highPassGain_ = loop["highpass_hz_gain"][1].asDouble();
    // a switch only in the audio path (a vibe's Vibrato/Chorus) changes the dry blend: one value per throw
    const auto& dry = parsed["dry"];
    next.dry_ = dry.isArray() ? pair(dry) : std::array{dry.asDouble(), dry.asDouble()};
    const auto biquad = [](const wdf::json::Value& list) {
        return Biquad{list[0].asDouble(), list[1].asDouble(), list[2].asDouble(), list[3].asDouble(), list[4].asDouble()};
    };
    next.outKnob_ = parsed["out_knob"]["part"].asString();
    next.outCurve_ = numbers(parsed["out_knob"]["curve"]);
    next.outDefault_ = parsed["out_knob"]["default"].asDouble(.5);
    next.in_ = biquad(parsed["in_biquad"]);
    next.out_ = biquad(parsed["out_biquad"]);
    for (size_t i = 0; i < next.thump_.size(); ++i)
        next.thump_[i] = biquad(parsed["thump"]["biquads"][i]);
    if (rate != fittedRate)
        for (auto* section : {&next.in_, &next.out_, &next.thump_[0], &next.thump_[1], &next.thump_[2]})
            moveBiquad(*section, rate);
    if (next.lfoParts.empty() || next.hi_ <= next.lo_ || next.knots_.size() < 2 || next.offsets_.empty()
        || next.nyquist_.size() != next.offsets_.size() || (!next.outKnob_.empty() && next.outCurve_.size() < 2) || next.tap_ < 1 || next.tap_ > static_cast<int>(next.offsets_.size()))
        return false;
    *this = std::move(next);
    return true;
}

void ModulationLite::bindKnob(const std::string& part, const std::atomic<float>* position) {
    if (!outKnob_.empty() && part == outKnob_)
        outPosition_ = position;
}

// Every stage's all-pass coefficient over the control, so a sample costs a table blend instead of exp2 and tan.
void ModulationLite::prepare(double sampleRate) {
    const auto stages = offsets_.size();
    table_.assign(stages * tableSize, 0.);
    for (int t = 0; t < tableSize; ++t) {
        const double q = static_cast<double>(t) / (tableSize - 1) * static_cast<double>(knots_.size() - 1);
        const auto i = std::min(static_cast<size_t>(q), knots_.size() - 2);
        const double log2Hz = knots_[i] + (knots_[i + 1] - knots_[i]) * (q - static_cast<double>(i));
        for (size_t j = 0; j < stages; ++j) {
            const double hz = std::clamp(std::exp2(log2Hz + offsets_[j]), 5., 20000.);
            const double w = std::tan(std::numbers::pi * hz / sampleRate);
            table_[j * tableSize + static_cast<size_t>(t)] = (w - 1.) / (w + 1.);
        }
    }
    const auto keep = [&](double seconds) { return seconds > 0. ? std::exp(-1. / (seconds * sampleRate)) : 0.; };
    attackKeep_ = keep(attackSeconds_);
    releaseKeep_ = keep(releaseSeconds_);
    const double pole = std::exp(-2. * std::numbers::pi * highPassHz_ / sampleRate);
    d_.assign(stages + 1, highPassGain_);
    f_.assign(stages + 1, -highPassGain_ * (1. - pole));
    h_.assign(stages + 1, pole);
    s_.assign(stages + 1, 0.);
    m_.assign(stages + 1, 0.);
    reset();
}

void ModulationLite::reset() noexcept {
    std::fill(s_.begin(), s_.end(), 0.);
    std::fill(m_.begin(), m_.end(), 0.);
    light_ = 0.;
    for (auto* biquad : {&in_, &out_, &thump_[0], &thump_[1], &thump_[2]})
        biquad->z1 = biquad->z2 = 0.;
}

double ModulationLite::process(double x, double control, int color) noexcept {
    double c = (control - lo_) / (hi_ - lo_);
    if (attackKeep_ > 0. || releaseKeep_ > 0.) {
        // a photocell's conductance follows its lamp's light, the sense volts to the gamma, rising with attack and falling with release
        const double light = std::pow(std::max(control, 0.), lagGamma_);
        light_ = light + (light > light_ ? attackKeep_ : releaseKeep_) * (light_ - light);
        c = (std::pow(light_, 1. / lagGamma_) - lo_) / (hi_ - lo_);
    }
    for (size_t j = 1; j < d_.size(); ++j) {
        // the stage's JFET also follows its own node (in + out) / 2, last sample's so the loop solve below stays explicit
        const double m = m_[j], q = std::clamp(c + signalK_[j - 1] * m + signalQ_[j - 1] * m * m, 0., 1.) * (tableSize - 1);
        const int i = std::min(static_cast<int>(q), tableSize - 2);
        const double r = q - i;
        const double* row = &table_[(j - 1) * tableSize + static_cast<size_t>(i)];
        const double a = row[0] + (row[1] - row[0]) * r, nyquist = nyquist_[j - 1] * (1. - a);
        const double b0 = (1. + a + nyquist) / 2., b1 = (1. + a - nyquist) / 2.;
        d_[j] = b0;
        f_[j] = b1 - a * b0;
        h_[j] = -a;
    }
    const double u = inputGain_[static_cast<size_t>(color)] * in_.process(x), g = g_[static_cast<size_t>(color)];
    double gain = 1., held = 0.;
    for (size_t j = 0; j <= static_cast<size_t>(tap_); ++j) {
        gain *= d_[j];
        held = d_[j] * held + s_[j];
    }
    double v = u + g * (gain * u + held) / (1. - g * gain), dry = 0.;
    for (size_t j = 0; j < d_.size(); ++j) {
        const double y = d_[j] * v + s_[j];
        s_[j] = f_[j] * v + h_[j] * s_[j];
        m_[j] = (v + y) / 2.;
        dry = j == 0 ? y : dry;
        v = y;
    }
    const double lfo = (control - (lo_ + hi_) / 2.) / (hi_ - lo_);
    const double thump = thump_[0].process(lfo) + thump_[1].process(lfo) + thump_[2].process(lfo * lfo);
    const double y = out_.process(v + dry_[static_cast<size_t>(color)] * dry + thumpGain_[static_cast<size_t>(color)] * thump);
    if (outCurve_.empty())
        return y;
    const double position = outPosition_ != nullptr ? outPosition_->load(std::memory_order_relaxed) : outDefault_;
    const double at = std::clamp(position, 0., 1.) * static_cast<double>(outCurve_.size() - 1);
    const auto i = std::min(static_cast<size_t>(at), outCurve_.size() - 2);
    return y * (outCurve_[i] + (outCurve_[i + 1] - outCurve_[i]) * (at - static_cast<double>(i)));
}

} // namespace livewdf
