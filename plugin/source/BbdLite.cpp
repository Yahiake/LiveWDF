#include "BbdLite.h"

#include "FittedRate.h"
#include "format/Json.h"
#include "wdf/Engine.h"

#include <algorithm>
#include <cmath>

namespace livewdf {

bool BbdLite::load(const std::string& json, const wdf::Circuit& full, double rate) {
    wdf::json::Value root;
    std::string error;
    if (!wdf::json::Value::parse(json, root, error) || root["kind"].asString() != "bbd-lite")
        return false;
    BbdLite next;
    for (const auto& part : root["lfo"]["parts"].arrVal)
        next.lfoParts.push_back(part.asString());
    next.lfoOutput = root["lfo"]["output"].asString();
    next.common_ = root["common_volts"].asDouble();
    next.clockGain_ = root["clock_gain"].asDouble(1.);
    next.period_ = 1. / rate;
    next.output_ = root["output"].asInt();
    const int signals = root["signals"].asInt();
    next.signals_.assign(static_cast<size_t>(std::max(signals, 0)), 0.);
    for (const auto& chip : root["chips"].arrVal) {
        const auto found = std::ranges::find(full.bucketBrigades, chip["part"].asString(), &wdf::BucketBrigade::name);
        if (found == full.bucketBrigades.end())
            return false;
        const double input = chip["rest_input"].asDouble();
        Chip made{wdf::BucketBrigadeState(found->model), static_cast<size_t>(found - full.bucketBrigades.begin()), chip["in"].asInt(),
                  chip["out"].asInt(), found->model.outputVoltage(input), found->model.outputOhms, 0.};
        made.line.reset(input);
        made.held = made.rest;
        next.chips_.push_back(std::move(made));
    }
    for (const auto& entry : root["steps"].arrVal) {
        Step step{entry["in"].asInt(), entry["out"].asInt(), entry["chip"].asInt(-1), entry["add"].asBool(), {}};
        for (const auto& item : entry["layers"].arrVal) {
            Layer layer;
            const auto numbers = [&](const char* key) {
                for (const auto& value : item[key].arrVal)
                    layer.p.push_back(value.asDouble());
            };
            if (item["biquad"].isArray()) {
                layer.kind = Kind::biquad;
                numbers("biquad");
                if (layer.p.size() != 5)
                    return false;
                if (rate != fittedRate) {
                    struct { double &b0, &b1, &b2, &a1, &a2; } section{layer.p[0], layer.p[1], layer.p[2], layer.p[3], layer.p[4]};
                    moveBiquad(section, rate);
                }
            } else if (item["clip"].isArray()) {
                layer.kind = Kind::clip;
                numbers("clip");
            } else if (item["gain"].isArray()) {
                numbers("gain");
            } else if (item["control_gain"].isArray()) {
                // a tremolo's gain element: the curve over the clock cut's output from lo to hi, then the knots
                layer.kind = Kind::control;
                layer.p = {item["lo"].asDouble(), item["hi"].asDouble()};
                numbers("control_gain");
                if (layer.p.size() < 4 || layer.p[1] <= layer.p[0])
                    return false;
            } else if (item["knob"].isString()) {
                layer.kind = Kind::knob;
                numbers("curve");
                layer.potChange = PotChange::read(item);
                const auto name = item["knob"].asString();
                const auto known = std::ranges::find(next.knobNames_, name);
                layer.knob = static_cast<int>(known - next.knobNames_.begin());
                if (known == next.knobNames_.end())
                    next.knobNames_.push_back(name);
            } else if (item["compander"].isObject()) {
                const auto detector = std::make_unique<DynamicsLight>();
                if (!detector->load(item["compander"].serialize(), rate))
                    return false;
                detector->prepare(rate);
                layer.kind = Kind::compander;
                layer.p = {item["k"].asDouble(), item["e0"].asDouble(), item["gamma"].asDouble()};
                layer.feedback = item["feedback"].asBool();
                layer.compander = static_cast<int>(next.companders_.size());
                next.companders_.push_back(std::move(*detector));
            } else {
                return false;
            }
            if (layer.p.size() < (layer.kind == Kind::clip || layer.kind == Kind::compander ? 3u : 2u))
                return false;
            step.layers.push_back(std::move(layer));
        }
        const auto inRange = [&](int index) { return index >= 0 && index < signals; };
        if (step.chip >= static_cast<int>(next.chips_.size()) || (step.chip < 0 && (!inRange(step.in) || !inRange(step.out))))
            return false;
        next.steps_.push_back(std::move(step));
    }
    next.knobs_.assign(next.knobNames_.size(), nullptr);
    if (next.lfoParts.empty() || next.steps_.empty() || signals < 1 || next.output_ < 0 || next.output_ >= signals
        || std::ranges::any_of(next.chips_, [&](const Chip& chip) {
               return chip.in < 0 || chip.in >= signals || chip.out < 0 || chip.out >= signals;
           }))
        return false;
    *this = std::move(next);
    return true;
}

void BbdLite::bindKnob(const std::string& part, const std::atomic<float>* position) {
    if (const auto found = std::ranges::find(knobNames_, part); found != knobNames_.end())
        knobs_[static_cast<size_t>(found - knobNames_.begin())] = position;
}

void BbdLite::exchange(wdf::Engine& full, bool toLite) noexcept {
    for (auto& chip : chips_) {
        auto& line = full.bucketBrigade(chip.engine);
        if (!toLite) {
            line = chip.line;
            continue;
        }
        chip.line = line;
        chip.held = line.outputCurrent() * chip.ohms;
    }
}

void BbdLite::settle() noexcept {
    for (auto& step : steps_)
        for (auto& layer : step.layers)
            layer.z1 = layer.z2 = 0.;
    for (auto& detector : companders_)
        detector.reset();
}

double BbdLite::run(Layer& layer, double v, double control) noexcept {
    const auto& p = layer.p;
    switch (layer.kind) {
    case Kind::biquad: {
        const double y = p[0] * v + layer.z1;
        layer.z1 = p[1] * v - p[3] * y + layer.z2;
        layer.z2 = p[2] * v - p[4] * y;
        return y;
    }
    case Kind::clip: {
        const auto saturate = [](double u) { return u / (1. + std::sqrt(u * u + 1.e-6)); };
        return p[2] * (saturate(p[0] * v + p[1]) - saturate(p[1])) / p[0];
    }
    case Kind::knob:
    case Kind::control: {
        const auto* knob = layer.kind == Kind::knob ? knobs_[static_cast<size_t>(layer.knob)] : nullptr;
        const size_t first = layer.kind == Kind::control ? 2 : 0;
        const double position = layer.kind == Kind::control ? (control - p[0]) / (p[1] - p[0])
            : knob != nullptr ? layer.potChange.fittedPosition(knob->load(std::memory_order_relaxed)) : .5;
        const double at = std::clamp(position, 0., 1.) * static_cast<double>(p.size() - 1 - first);
        const auto i = std::min(static_cast<size_t>(at), p.size() - 2 - first);
        return v * (p[first + i] + (p[first + i + 1] - p[first + i]) * (at - static_cast<double>(i)));
    }
    case Kind::compander: {
        // A feedback compressor senses its own output one sample back, as the circuit's sums its output.
        const double control = companders_[static_cast<size_t>(layer.compander)].process(layer.feedback ? layer.z1 : v);
        return layer.z1 = v * p[0] * std::pow(std::max(control, 0.) + p[1], p[2]);
    }
    case Kind::gain:
        break;
    }
    return p[0] * v + p[1];
}

double BbdLite::process(double x, double clock) noexcept {
    for (const auto& chip : chips_)
        signals_[static_cast<size_t>(chip.out)] = chip.held - chip.rest;
    signals_[0] = x;
    const double control = (clock - common_) * clockGain_;
    for (auto& step : steps_) {
        if (step.chip >= 0) {
            auto& chip = chips_[static_cast<size_t>(step.chip)];
            chip.held = chip.line.step(signals_[static_cast<size_t>(chip.in)], control, period_);
            continue;
        }
        double v = signals_[static_cast<size_t>(step.in)];
        for (auto& layer : step.layers)
            v = run(layer, v, control);
        auto& out = signals_[static_cast<size_t>(step.out)];
        out = step.add ? out + v : v;
    }
    return signals_[static_cast<size_t>(output_)];
}

} // namespace livewdf
