#pragma once

// gain-sum: a panel's passive networks and op-amp summers. Each output is a sum of terms, a term one input (or 1 V where it
// names none) times a table over each knob in its `by`; a table's points sit evenly over the knob's travel, so a rotary
// switch lands on its throws. Inputs and knobs are the names the terms use.

#include "VoiceLite.h"

#include <algorithm>
#include <cmath>

namespace livewdf::voicelite {

class GainSum final : public Module {
public:
    std::vector<std::string> inputs() const override { return in_; }
    std::vector<std::string> knobs() const override { return knob_; }
    std::vector<std::string> outputs() const override { return out_; }

    bool load(const wdf::json::Value& block, double) override {
        const auto index = [](std::vector<std::string>& names, const std::string& name) {
            const auto at = std::ranges::find(names, name);
            const auto i = static_cast<size_t>(at - names.begin());
            if (at == names.end())
                names.push_back(name);
            return i;
        };
        for (const auto& output : block["params"]["outputs"].arrVal) {
            for (const auto& entry : output["terms"].arrVal) {
                Term term{out_.size(), entry["in"].isString() ? static_cast<int>(index(in_, entry["in"].asString())) : -1, {}};
                for (const auto& [name, points] : entry["by"].objVal) {
                    auto& [knob, values] = term.by.emplace_back(index(knob_, name), std::vector<double>{});
                    for (const auto& value : points.arrVal)
                        values.push_back(value.asDouble());
                    if (values.size() < 2)
                        return false;
                }
                terms_.push_back(std::move(term));
            }
            out_.push_back(output["name"].asString());
        }
        flat_.reserve(terms_.size()), still_.resize(out_.size());
        last_.assign(knob_.size(), NAN);
        return !out_.empty();
    }

    void reset(const double* in, const double* knob, double* out) noexcept override { step(in, knob, out); }

    void setKnobs(const double* knob) noexcept override {
        if (std::equal(last_.begin(), last_.end(), knob))
            return;
        std::copy_n(knob, last_.size(), last_.begin());
        flat_.clear();
        std::ranges::fill(still_, 0.);
        for (const auto& term : terms_) {
            double gain = 1.;
            for (const auto& [k, values] : term.by) {
                const double x = std::clamp(knob[k], 0., 1.) * static_cast<double>(values.size() - 1);
                const auto i = std::min(static_cast<size_t>(x), values.size() - 2);
                gain *= std::lerp(values[i], values[i + 1], x - static_cast<double>(i));
            }
            if (term.in < 0)
                still_[term.out] += gain;
            else if (gain != 0.)
                flat_.push_back({term.out, static_cast<size_t>(term.in), gain});
        }
    }

    void step(const double* in, const double*, double* out) noexcept override {
        std::copy(still_.begin(), still_.end(), out);
        for (const auto& [to, from, gain] : flat_)
            out[to] += gain * in[from];
    }
    void block(const double* const* in, double* out, int samples) const noexcept {
        for (size_t o = 0; o < still_.size(); ++o)
            std::fill_n(out + o * Factory::kRun, samples, still_[o]);
        for (const auto& [to, from, gain] : flat_)
            for (int n = 0; n < samples; ++n)
                out[to * Factory::kRun + static_cast<size_t>(n)] += gain * in[from][n];
    }

private:
    struct Term {
        size_t out;
        int in;
        std::vector<std::pair<size_t, std::vector<double>>> by;
    };
    std::vector<Term> terms_;
    std::vector<std::string> in_, knob_, out_;
    struct Flat {
        size_t to, from;
        double gain;
    };
    std::vector<Flat> flat_;            // the terms that hear an input, at these knobs
    std::vector<double> still_, last_;  // still_: the sum of the others, by output
};

} // namespace livewdf::voicelite
