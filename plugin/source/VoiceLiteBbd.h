#pragma once

// `bbd`: a bucket-brigade line as a delay the clock's control voltage stretches. What a chip does to the sound sits in two tables:
// its transfer curve, and a kernel that reads between samples through the chip's held output. It rests while the knob is at 0.

#include "VoiceLite.h"
#include "devices/BucketBrigade.h"

#include <numbers>

namespace livewdf::voicelite {

class Bbd final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "clock"}; }
    std::vector<std::string> knobs() const override { return {"on"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        wdf::BucketBrigadeModel m;
        m.stages = p["stages"].asInt(m.stages);
        for (auto [key, to] : {std::pair{"clock_hz", &m.clockHz}, {"period_s_per_volt", &m.periodSecondsPerVolt}, {"input_bias", &m.inputBias},
                               {"output_bias", &m.outputBias}, {"input_swing", &m.inputSwing}, {"gain", &m.gain}, {"transfer_loss", &m.transferLoss},
                               {"knee_width", &m.kneeWidth}, {"even_order", &m.evenOrder}, {"slow_clock_loss_db", &m.slowClockLossDb}})
            *to = p[key].asDouble(*to);
        if (!m.valid())
            return false;
        const double periods = .5 * m.stages + .5, hold = sampleRate / m.clockHz; // to the middle of the held step; the 1.1 is the sample later the circuit hears it, and the kernel's own
        delay_ = static_cast<float>(periods * hold + 1.1), perVolt_ = static_cast<float>(periods * m.periodSecondsPerVolt * sampleRate);
        size_ = static_cast<size_t>(3. * delay_) + 2 * kTaps, line_.resize(2 * size_);
        const double kept = std::pow(10., -.05 * m.slowClockLossDb * std::sqrt(1e3 / m.clockHz)), rest = m.outputVoltage(m.inputBias);
        low_ = static_cast<float>(m.inputBias - 3. * m.inputSwing), scale_ = static_cast<float>(kCurve / (6. * m.inputSwing));
        for (size_t i = 0; i < curve_.size(); ++i)
            curve_[i] = static_cast<float>(rest + kept * (m.outputVoltage(low_ + static_cast<double>(i) / scale_) - rest));
        rest_ = static_cast<float>(rest);
        for (size_t p1 = 0; p1 <= kPhases; ++p1) {
            double sum = 0.;
            std::array<double, kTaps> row{};
            for (size_t t = 0; t < kTaps; ++t) {
                const double x = static_cast<double>(t) - (.5 * kTaps - 1.) - static_cast<double>(p1) / kPhases, r = x / (.5 * kTaps);
                for (int k = 0; k < 16; ++k) {
                    const double at = std::numbers::pi * (x + hold * ((k + .5) / 16. - .5));
                    row[t] += std::abs(at) < 1e-9 ? 1. : std::sin(at) / at;
                }
                sum += row[t] *= std::abs(r) < 1. ? std::pow(std::cos(.5 * std::numbers::pi * r), 2.) : 0.;
            }
            for (size_t t = 0; t < kTaps; ++t)
                kernel_[p1][t] = static_cast<float>(row[t] / sum);
        }
        return true;
    }

    void setKnobs(const double* knob) noexcept override {
        if (!std::exchange(on_, knob[0] > 0.) && on_)
            std::ranges::fill(line_, rest_);
    }
    void reset(const double*, const double*, double* out) noexcept override { std::ranges::fill(line_, rest_), out[0] = 0.; }
    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1};
        block(each, out, 1);
    }

    void block(const double* const* in, double* out, int samples) noexcept {
        if (!on_)
            return void(std::fill_n(out, samples, 0.));
        for (int n = 0; n < samples; ++n) {
            const float at = std::clamp((static_cast<float>(in[0][n]) - low_) * scale_, 0.f, kCurve - 1e-3f);
            const auto i = static_cast<size_t>(at);
            newest_ = (newest_ ? newest_ : size_) - 1; // newest first, and all of it twice, so the kernel reads straight on
            line_[newest_] = line_[newest_ + size_] = curve_[i] + (at - static_cast<float>(i)) * (curve_[i + 1] - curve_[i]);
            const float back = std::clamp(delay_ + perVolt_ * static_cast<float>(in[1][n]), .5f * kTaps, static_cast<float>(size_ - kTaps));
            const auto whole = static_cast<size_t>(back);
            const float phase = (back - static_cast<float>(whole)) * kPhases;
            const auto row = static_cast<size_t>(phase);
            const float part = phase - static_cast<float>(row);
            const auto &a = kernel_[row], &b = kernel_[row + 1];
            const float* const heard = &line_[newest_ + whole + 1 - kTaps / 2];
            std::array<float, 4> sum{};
            for (size_t t = 0; t < kTaps; t += 4)
                for (size_t k = 0; k < 4; ++k)
                    sum[k] += (a[t + k] + part * (b[t + k] - a[t + k])) * heard[t + k];
            out[n] = sum[0] + sum[1] + sum[2] + sum[3];
        }
    }

private:
    static constexpr size_t kTaps = 12, kPhases = 64, kCurve = 1024;
    std::array<std::array<float, kTaps>, kPhases + 2> kernel_{};
    std::array<float, kCurve + 1> curve_{};
    std::vector<float> line_;
    size_t size_ = 0, newest_ = 0;
    float delay_ = 0.f, perVolt_ = 0.f, low_ = 0.f, scale_ = 1.f, rest_ = 0.f;
    bool on_ = false;
};

} // namespace livewdf::voicelite
