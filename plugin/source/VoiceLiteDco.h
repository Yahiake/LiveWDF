#pragma once

// The part-value modules of a voice whose control volts come off summing amps: `sum`, a summing amp fed by pots, switches
// and control volts; `dco`, a timer-reset ramp with the pulse and sub switches that share one resistor node with it.

#include "VoiceLiteDrum.h"
#include "VoiceLiteOsc.h"


namespace livewdf::voicelite {

/// offset + rf * the sum of its `terms`, held between `least` and `most`. A term's volts, the input `in` or the constant `volts`, sit over a pot
/// (`ohms`, `taper`, `mid`, turned by the knob `pot`) whose other end is at `low`, and reach the summing point through `r`.
/// `on` is a switch that passes the term at `throw`, 0 for its first position and 1 for its last, `invert` one that turns its sign, `tau_s` an RC before the pot.
class Sum final : public Module {
public:
    std::vector<std::string> inputs() const override { return inputs_; }
    std::vector<std::string> knobs() const override { return knobs_; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        offset_ = p["offset"].asDouble(0.), rf_ = p["rf"].asDouble(1.), least_ = p["least"].asDouble(-1e9), most_ = p["most"].asDouble(1e9);
        const auto index = [](std::vector<std::string>& names, const std::string& name) {
            if (name.empty())
                return -1;
            const auto at = std::ranges::find(names, name);
            const auto k = static_cast<int>(at - names.begin());
            if (at == names.end())
                names.push_back(name);
            return k;
        };
        for (const auto& t : p["terms"].arrVal) {
            Term term;
            term.in = index(inputs_, t["in"].asString()), term.volts = t["volts"].asDouble(0.), term.low = t["low"].asDouble(0.), term.r = t["r"].asDouble(1.);
            term.pot = index(knobs_, t["pot"].asString()), term.on = index(knobs_, t["on"].asString()), term.invert = index(knobs_, t["invert"].asString());
            term.at = t["throw"].asDouble(0.);
            term.track.load(t);
            if (const double tau = t["tau_s"].asDouble(0.); tau > 0.)
                term.charge = 1. - std::exp(-1. / (tau * sampleRate));
            if (term.r <= 0. || (term.pot >= 0 && term.track.ohms <= 0.))
                return false;
            if (term.charge < 1.)
                slow_.push_back(terms_.size());
            terms_.push_back(term);
        }
        flat_.resize(terms_.size());
        return !terms_.empty();
    }

    void setKnobs(const double* knob) noexcept override {
        for (auto& term : terms_) {
            term.passes = term.on < 0 || std::abs(knob[term.on] - term.at) <= .25;
            term.turned = term.invert >= 0 && knob[term.invert] > .5;
            if (term.pot >= 0 && term.track.moved(knob[term.pot])) {
                const double lower = term.track.lower();
                term.share = lower / term.track.ohms, term.series = lower * (1. - term.share);
            }
        }
        count_ = 0, still_ = offset_;
        for (const auto& term : terms_) {
            const double g = term.passes ? rf_ / (term.r + term.series) : 0., gain = g * term.share, sign = term.turned ? -1. : 1.;
            still_ += (g - gain) * term.low;
            if (term.in < 0 || term.charge < 1.)
                still_ += term.charge < 1. ? 0. : gain * sign * term.volts;
            else if (gain != 0.)
                flat_[count_++] = {term.in, gain * sign};
        }
    }

    void reset(const double* in, const double* knob, double* out) noexcept override {
        for (auto& term : terms_)
            term.held = term.source(in);
        step(in, knob, out);
    }

    void step(const double* in, const double*, double* out) noexcept override {
        double sum = still_;
        for (size_t i = 0; i < count_; ++i)
            sum += flat_[i].second * in[flat_[i].first];
        for (const size_t slow : slow_) {
            auto& term = terms_[slow];
            term.held += (term.source(in) - term.held) * term.charge;
            if (term.passes)
                sum += rf_ * term.held * term.share / (term.r + term.series);
        }
        out[0] = std::clamp(sum, least_, most_);
    }

private:
    struct Term {
        int in = -1, pot = -1, on = -1, invert = -1;
        double at = 0., volts = 0., low = 0., r = 1., charge = 1., held = 0., share = 1., series = 0.;
        bool passes = true, turned = false;
        drum::Pot track;
        double source(const double* from) const noexcept {
            const double v = in >= 0 ? from[in] : volts;
            return turned ? -v : v;
        }
    };
    std::vector<std::string> inputs_, knobs_;
    std::vector<Term> terms_;
    std::vector<size_t> slow_;                  // the terms with an RC
    std::vector<std::pair<int, double>> flat_;  // the others that hear an input: which, and its gain at these knobs
    size_t count_ = 0;
    double offset_ = 0., rf_ = 1., least_ = -1e9, most_ = 1e9;
    double still_ = 0.;                         // what no input moves
};

/// The ramp falls from 0 to `volts` over a period. The saw reaches the node through `r_saw` (`r_saw_off` to ground when
/// switched off); while the ramp is past the pulse width's volts a switch lets `pulse_volts` draw through `r_pulse`, before it
/// `low_volts` hold the node through `r_low` where there is one, and
/// every other period one lets the sub level's volts, nothing with `sub_on` off, draw through `r_sub`, each behind a diode's `drop`. The output is
/// the current the node sends through `c_out` into `r_out`.
class Dco final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pitch", "width", "noise"}; }
    std::vector<std::string> knobs() const override { return {"saw", "pulse", "sub", "sub_on"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        rate_ = sampleRate, hz_ = p["hz"].asDouble(), volts_ = p["volts"].asDouble(), pulseVolts_ = p["pulse_volts"].asDouble(), subVolts_ = p["sub_volts"].asDouble();
        gLow_ = drum::conductance(p["r_low"].asDouble()), lowVolts_ = p["low_volts"].asDouble();
        drop_ = p["drop"].asDouble(), rOut_ = p["r_out"].asDouble();
        gSaw_ = 1. / p["r_saw"].asDouble(), gSawOff_ = 1. / p["r_saw_off"].asDouble(), gPulse_ = 1. / p["r_pulse"].asDouble();
        gSub_ = 1. / p["r_sub"].asDouble(), gNoise_ = 1. / p["r_noise"].asDouble(), gGround_ = 1. / p["r_ground"].asDouble();
        couple_ = 1. / (sampleRate * p["c_out"].asDouble() * (rOut_ + 1. / (gSaw_ + gNoise_ + gGround_)));
        blep_.design();
        ring_.assign(static_cast<size_t>(blep_.taps), 0.);
        return hz_ > 0. && volts_ < 0. && std::isfinite(gSaw_ + gSawOff_ + gPulse_ + gSub_ + gNoise_ + gGround_) && couple_ > 0.;
    }

    void reset(const double* in, const double* knob, double* out) noexcept override {
        read(in, knob);
        phase_ = 0., at_ = 0, wide_ = 0. > threshold_, high_ = false;
        double slope;
        held_ = level(0., slope); // as Full starts, its ramp at rest
        std::ranges::fill(ring_, 0.);
        std::fill_n(ring_.begin(), static_cast<int>(blep_.delay), held_); // what plays until the first delayed sample
        out[0] = 0.;
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        read(in, knob);
        const double inc = speed_(in[0], [&](double octaves) { return std::min(hz_ * std::exp2(octaves) / rate_, .45); }), from = phase_;
        double to = from + inc;
        // The ramp passes the pulse width's volts, and restarts, at their own times between two samples.
        const auto run = [&](double a, double b, double start) {
            const double x = std::clamp(threshold_, a, b);
            if ((b > threshold_) != wide_)
                turn(start + (x - a) / inc, inc, x, x, !wide_, high_);
        };
        run(from, std::min(to, 1.), 0.);
        if (to >= 1.) {
            const double start = (1. - from) / inc;
            turn(start, inc, 1., 0., 0. > threshold_, !high_);
            run(0., to -= 1., start);
        }
        phase_ = to;
        double slope;
        const int later = at_ + static_cast<int>(blep_.delay);
        ring_[static_cast<size_t>(later < blep_.taps ? later : later - blep_.taps)] += level(phase_, slope);
        const double y = std::exchange(ring_[static_cast<size_t>(at_)], 0.);
        at_ = at_ + 1 < blep_.taps ? at_ + 1 : 0;
        held_ += (y - held_) * couple_;
        out[0] = y - held_;
    }

private:
    void read(const double* in, const double* knob) noexcept {
        threshold_ = in[1] / volts_, noise_ = in[2], saw_ = knob[0] > .5, pulse_ = knob[1] > .5, sub_ = (knob[3] < .5 ? 0. : subVolts_ * knob[2]) + drop_;
    }
    double level(double phase, double& slope) const noexcept {
        const double ramp = saw_ ? gSaw_ * volts_ : 0.;
        const double low = pulse_ && !wide_ ? gLow_ : 0.;
        double sum = ramp * phase + gNoise_ * noise_ + low * lowVolts_, through = gNoise_ + gGround_ + (saw_ ? gSaw_ : gSawOff_) + low;
        const auto draw = [&](bool on, double volts, double g) {
            if (on && sum > through * volts)
                sum += g * volts, through += g;
        };
        draw(pulse_ && wide_, pulseVolts_ + drop_, gPulse_);
        draw(high_, sub_, gSub_);
        const double share = 1. / (1. + through * rOut_);
        slope = ramp * share;
        return sum * share;
    }
    void turn(double fraction, double inc, double before, double after, bool wide, bool high) noexcept {
        double was, is;
        const double from = level(before, was);
        wide_ = wide, high_ = high;
        const double jump = level(after, is) - from;
        blep_.add(ring_.data(), at_, fraction, jump, (is - was) * inc);
    }

    Blep blep_;
    std::vector<double> ring_;
    double rate_ = 48000., hz_ = 0., volts_ = 0., pulseVolts_ = 0., subVolts_ = 0., drop_ = 0., rOut_ = 0., couple_ = 0.;
    double gSaw_ = 0., gSawOff_ = 0., gPulse_ = 0., gSub_ = 0., gNoise_ = 0., gGround_ = 0., gLow_ = 0., lowVolts_ = 0.;
    double phase_ = 0., held_ = 0., threshold_ = 0., noise_ = 0., sub_ = 0.;
    Held speed_;
    bool saw_ = false, pulse_ = false, wide_ = false, high_ = false;
    int at_ = 0;
};

} // namespace livewdf::voicelite
