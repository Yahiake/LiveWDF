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
        gain_.resize(terms_.size()), heard_.reserve(terms_.size());
        last_.assign(knob_.size(), NAN);
        return !out_.empty();
    }

    void reset(const double* in, const double* knob, double* out) noexcept override { step(in, knob, out); }

    void step(const double* in, const double* knob, double* out) noexcept override {
        if (!std::equal(last_.begin(), last_.end(), knob)) {
            std::copy_n(knob, last_.size(), last_.begin());
            heard_.clear();
            for (size_t t = 0; t < terms_.size(); ++t) {
                gain_[t] = 1.;
                for (const auto& [k, values] : terms_[t].by) {
                    const double x = std::clamp(knob[k], 0., 1.) * static_cast<double>(values.size() - 1);
                    const auto i = std::min(static_cast<size_t>(x), values.size() - 2);
                    gain_[t] *= std::lerp(values[i], values[i + 1], x - static_cast<double>(i));
                }
                if (gain_[t] != 0.)
                    heard_.push_back(t);
            }
        }
        std::fill_n(out, out_.size(), 0.);
        for (const size_t t : heard_)
            out[terms_[t].out] += gain_[t] * (terms_[t].in < 0 ? 1. : in[terms_[t].in]);
    }

private:
    struct Term {
        size_t out;
        int in;
        std::vector<std::pair<size_t, std::vector<double>>> by;
    };
    std::vector<Term> terms_;
    std::vector<std::string> in_, knob_, out_;
    std::vector<double> gain_, last_;
    std::vector<size_t> heard_; // the terms the knobs leave open
};

} // namespace livewdf::voicelite
