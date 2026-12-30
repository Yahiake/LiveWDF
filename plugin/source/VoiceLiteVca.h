#pragma once

// vca: input coupling highpass, gain and bleed tables over the control volts, a
// tanh limit, output coupling highpass.

#include "VoiceLiteFilters.h"

#include <cmath>

namespace livewdf::voicelite {

class Vca final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "cv"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        const auto read = [](const wdf::json::Value& v) {
            std::vector<double> r;
            for (const auto& x : v.arrVal)
                r.push_back(x.asDouble());
            return r;
        };
        knots_ = read(p["knots"]);
        gain_ = read(p["gain"]);
        bleed_ = read(p["bleed"]);
        rest_ = p["rest"].asDouble();
        limit_ = p["limit"].asDouble();
        in_.set(p["in_tau_s"].asDouble(), sampleRate);
        out_.set(p["out_tau_s"].asDouble(), sampleRate);
        return knots_.size() >= 2 && gain_.size() == knots_.size() && bleed_.size() == knots_.size() && limit_ > 0.;
    }

    void reset(const double* in, const double*, double* out) noexcept override {
        in_.reset(in[0]);
        out_.reset(rest_);
        out[0] = 0.;
    }

    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1};
        block(each, out, 1);
    }

    void block(const double* const* in, double* out, int samples) noexcept {
        auto first = in_, last = out_; // on the stack: the core need not wait for memory between samples
        for (int n = 0; n < samples; ++n)
            out[n] = last.process(rest_ + heard(first.process(in[0][n]), in[1][n]));
        in_ = first, out_ = last;
    }

private:
    double heard(double h, double volts) noexcept {
        const double cv = std::clamp(volts, knots_.front(), knots_.back());
        while (cv < knots_[at_]) --at_;
        while (cv > knots_[at_ + 1]) ++at_;
        const double w = (cv - knots_[at_]) / (knots_[at_ + 1] - knots_[at_]);
        const auto of = [&](const std::vector<double>& t) { return t[at_] * (1. - w) + t[at_ + 1] * w; };
        return of(gain_) * h * filters::gain(h / limit_) + of(bleed_);
    }

    struct Highpass {
        double b0 = 1., a1 = 0., start = 0., z = 0.;
        void set(double tau, double rate) noexcept {
            const double k = 2. * tau * rate;
            b0 = k / (1. + k);
            a1 = (1. - k) / (1. + k);
        }
        void reset(double dc) noexcept { start = dc, z = 0.; }
        double process(double x) noexcept {
            const double u = x - start, y = b0 * u + z;
            z = -b0 * u - a1 * y;
            return y;
        }
    };
    std::vector<double> knots_, gain_, bleed_;
    size_t at_ = 0; // the control volts' last place in the knots
    double rest_ = 0., limit_ = 1e9;
    Highpass in_, out_;
};

} // namespace livewdf::voicelite
