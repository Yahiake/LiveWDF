#pragma once

// saw-vco (fit-tools/voicelite/modules/saw_vco.py): a falling ramp with its measured curvature from a phase accumulator,
// reset at the fractional crossing by scattering the measured, band-limited reset (and its integral for the ramp's slope
// change) into a ring buffer. The core runs `lead` samples ahead of its output so the step lands at its measured time.

#include "VoiceLite.h"

#include <array>
#include <cmath>

namespace livewdf::voicelite {

class SawVco final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pitch"}; }
    std::vector<std::string> outputs() const override { return {"saw"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        volts_ = numbers(p["volts"]);
        cents_ = numbers(p["cents"]);
        log2Hz_ = numbers(p["log2_hz"]);
        vbPoly_ = numbers(p["vb"]);
        dlPoly_ = numbers(p["dl"]);
        axPoly_ = numbers(p["ax"]);
        lcPoly_ = numbers(p["lc"]);
        events_.reserve(kEvents);
        step_ = numbers(p["table"]);
        ramp_ = numbers(p["ramp_table"]);
        oversample_ = p["table_os"].asInt();
        lead_ = p["lead"].asInt();
        rate_ = sampleRate;
        if (oversample_ <= 0 || step_.size() != ramp_.size() || (step_.size() - 1) % oversample_ || volts_.size() != cents_.size()
            || log2Hz_.size() != 2 || lead_ < 0)
            return false;
        taps_ = static_cast<int>((step_.size() - 1) / oversample_);
        const auto shape = numbers(p["shape"]);
        if (shape.size() < 2 || taps_ + lead_ + 2 > kRing)
            return false;
        double mean = 0.;
        for (size_t i = 0; i + 1 < shape.size(); ++i)
            mean += (shape[i] + shape[i + 1]) / 2;
        resetArea_ = (mean / double(shape.size() - 1) - 1.) * p["reset_us"].asDouble() * 1e-6;
        return true;
    }

    void reset(const double* in, const double*, double* out) noexcept override {
        ring_.fill(0.);
        at_ = 0;
        law(in[0]);
        phase_ = 0.;
        const double first = naive(inc_);
        for (int i = 0; i < lead_; ++i)
            ring_[i] = first;
        // the waveform's mean: ramp, curvature and the reset's share of the period
        const double c = std::exp(lc_), jump = dl_ + ax_ * (1. - std::exp(-1. / c));
        out[0] = vb_ + dl_ / 2 + ax_ * c * (1. - std::exp(-1. / c)) + jump * resetArea_ * inc_ * rate_;
    }

    void step(const double* in, const double*, double* out) noexcept override {
        law(in[0]);
        phase_ += inc_;
        const double ahead = static_cast<double>(at_ + lead_);
        if (phase_ >= 1.) {
            phase_ -= 1.;
            const double frac = phase_ / inc_, c = std::exp(lc_);
            const double jump = dl_ + ax_ * (1. - std::exp(-1. / c)), kink = -ax_ / c * (1. - std::exp(-1. / c)) * inc_;
            const double at = ahead - frac;
            const long long first = static_cast<long long>(std::ceil(at - lead_));
            for (int j = 0; j < taps_; ++j) {
                const double x = static_cast<double>(first + j) - at;
                ring_[static_cast<size_t>(first + j) & kMask] += jump * (lookup(step_, x) - (x >= 0. ? 1. : 0.))
                                                                + kink * (lookup(ramp_, x) - (x > 0. ? x : 0.));
            }
            if (events_.size() < kEvents)
                events_.push_back({0, frac, jump, kink});
        }
        ring_[static_cast<size_t>(at_ + lead_) & kMask] += naive(phase_);
        out[0] = ring_[static_cast<size_t>(at_) & kMask];
        ring_[static_cast<size_t>(at_) & kMask] = 0.;
        ++at_;
    }

    std::vector<Event>* events() noexcept override { return &events_; }

private:
    static constexpr int kRing = 64;
    static constexpr size_t kMask = kRing - 1, kEvents = 64;

    static std::vector<double> numbers(const wdf::json::Value& v) {
        std::vector<double> r;
        for (const auto& x : v.arrVal)
            r.push_back(x.asDouble());
        return r;
    }
    static double poly(const std::vector<double>& c, double x) noexcept {
        double r = 0.;
        for (const double k : c)
            r = r * x + k;
        return r;
    }
    void law(double volts) noexcept {
        if (volts == lastVolts_)
            return;
        lastVolts_ = volts;
        const double cents = table(volts_, cents_, volts);
        inc_ = std::exp2(log2Hz_[0] * volts + log2Hz_[1] + cents / 1200.) / rate_;
        vb_ = poly(vbPoly_, volts);
        dl_ = poly(dlPoly_, volts);
        ax_ = poly(axPoly_, volts);
        lc_ = poly(lcPoly_, volts);
    }
    double naive(double p) const noexcept { return vb_ + dl_ * (1. - p) + ax_ * std::exp(-p / std::exp(lc_)); }
    double lookup(const std::vector<double>& t, double x) const noexcept {
        const double u = (x + lead_) * oversample_;
        if (u <= 0.)
            return t.front();
        const auto i = static_cast<size_t>(u);
        if (i + 1 >= t.size())
            return t.back();
        const double w = u - static_cast<double>(i);
        return t[i] + (t[i + 1] - t[i]) * w;
    }

    std::vector<double> volts_, cents_, log2Hz_, vbPoly_, dlPoly_, axPoly_, lcPoly_, step_, ramp_;
    std::array<double, kRing> ring_{};
    std::vector<Event> events_;
    double rate_ = 48000., phase_ = 0., inc_ = 0., lastVolts_ = NAN, vb_ = 0., dl_ = 0., ax_ = 0., lc_ = 0., resetArea_ = 0.;
    int oversample_ = 64, lead_ = 0, taps_ = 0;
    long long at_ = 0;
};

} // namespace livewdf::voicelite
