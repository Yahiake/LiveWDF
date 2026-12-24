#pragma once

// `bbd`: a bucket-brigade line, the circuit engine's own model, clocked by a control voltage. It rests while the knob is at 0.

#include "VoiceLite.h"
#include "devices/BucketBrigade.h"

#include <optional>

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
        period_ = 1. / sampleRate;
        line_.emplace(m);
        return true;
    }

    void reset(const double* in, const double*, double* out) noexcept override { line_->reset(in[0]), held_ = out[0] = 0., running_ = false; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const bool on = knob[0] > 0.;
        if (on && !running_)
            line_->reset(in[0]);
        running_ = on;
        out[0] = std::exchange(held_, on ? line_->step(in[0], in[1], period_) : 0.); // the circuit hears a sample's output in the next
    }

private:
    std::optional<wdf::BucketBrigadeState> line_;
    double period_ = 0., held_ = 0.;
    bool running_ = false;
};

} // namespace livewdf::voicelite
