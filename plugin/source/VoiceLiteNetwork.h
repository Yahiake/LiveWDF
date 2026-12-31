#pragma once

// `network`: resistors, capacitors, pots and ideal op-amps between named nodes, solved by the trapezoid. The nodes are
// eliminated when a knob moves, so a sample costs one small matrix product. `high-pass`: two poles whose corner sits too near
// Nyquist for the trapezoid. `square-bank`: free-running square oscillators.

#include "VoiceLiteDrum.h"
#include "format/Document.h"

#include <complex>

namespace livewdf::voicelite {

class Network final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in1", "in2", "in3", "in4"}; }
    std::vector<std::string> knobs() const override { return {"knob1", "knob2"}; }
    std::vector<std::string> outputs() const override { return {"out", "out2", "load1"}; }

    /// `parts`: {"r" or "c": value, "a", "b"}, {"pot": knob, "side": "upper" or "lower", "ohms", "taper", "least", "a", "b"},
    /// {"switch": knob, "throw", "throws", "a", "b"} or {"opamp": out, "minus", "plus"}. `in1`..`in4` are the inputs, "" is ground.
    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        std::vector<std::string> names{"", "in1", "in2", "in3", "in4"};
        const auto node = [&](const wdf::json::Value& name) {
            const auto at = std::ranges::find(names, name.asString());
            const int index = static_cast<int>(at - names.begin());
            if (at == names.end())
                names.push_back(name.asString());
            return index;
        };
        for (const auto& part : p["parts"].arrVal) {
            if (part["opamp"].type == wdf::json::Type::String) {
                amps_.push_back({node(part["opamp"]), node(part["minus"]), node(part["plus"])});
                continue;
            }
            Branch branch{node(part["a"]), node(part["b"])};
            if (const double farads = part["c"].asDouble(); farads > 0.) {
                branch.g = 2. * farads * sampleRate, branch.state = caps_++;
            } else if (part["pot"].type == wdf::json::Type::Number) {
                branch.pot = static_cast<int>(pots_.size()), branch.lower = part["side"].asString() == "lower", branch.knob = part["pot"].asInt(), branch.least = part["least"].asDouble(1.);
                pots_.emplace_back().load(part);
            } else if (part["switch"].type == wdf::json::Type::Number) {
                branch.knob = part["switch"].asInt(), branch.last = part["throws"].asInt() - 1, branch.at = part["throw"].asInt(), branch.g = 1. / wdf::kSpdtOpenOhms;
            } else {
                branch.g = drum::conductance(part["r"].asDouble());
            }
            if (branch.pot < 0 ? branch.g <= 0. : pots_.back().ohms <= 0.)
                return false;
            branches_.push_back(branch);
            for (const int end : {branch.a, branch.b})
                if (end >= 1 && end <= 4)
                    wired_[static_cast<size_t>(end - 1)] = true;
        }
        out_[0] = node(p["out"]), out_[1] = p["out2"].type == wdf::json::Type::String ? node(p["out2"]) : 0;
        limit_ = p["limit"].asDouble(1e9), unknown_ = static_cast<int>(names.size()) - fixed;
        const int size = unknown_ + static_cast<int>(amps_.size());
        if (caps_ > maxCaps || size > maxNodes)
            return false;
        for (const auto& branch : branches_)
            if (branch.knob < 0 || branch.knob > 1)
                return false;
        const std::array<double, 2> middle{.5, .5};
        for (auto& pot : pots_)
            pot.moved(-1.);
        return solve(middle.data());
    }

    void setKnobs(const double* knob) noexcept override { solve(knob); }

    void reset(const double* in, const double*, double* out) noexcept override {
        state_ = {};
        std::fill(out, out + 3, 0.);
        std::copy_n(in, 4, first_.begin());
    }

    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1, in + 2, in + 3};
        run(each, out, 1, 1);
    }
    void block(const double* const* in, double* out, int samples) noexcept { run(in, out, samples, Factory::kRun); }

private:
    void run(const double* const* in, double* out, int samples, size_t apart) noexcept {
        caps_ <= 1 ? rows<4>(in, out, samples, apart) : caps_ <= 5 ? rows<8>(in, out, samples, apart) : caps_ <= 7 ? rows<10>(in, out, samples, apart) : rows<kRows>(in, out, samples, apart);
    }
    template <size_t Rows> void rows(const double* const* in, double* out, int samples, size_t apart) noexcept {
        const auto caps = std::min(static_cast<size_t>(caps_), Rows - 3);
        std::array<double, Rows> state{};
        std::copy_n(state_.begin(), caps, state.begin());
        for (int n = 0; n < samples; ++n) {
            // By column, so the rows' sums run beside each other.
            std::array<double, Rows> volts{};
            const auto add = [&](const auto& column, double from) {
                for (size_t r = 0; r < Rows; ++r)
                    volts[r] += column[r] * from;
            };
            for (size_t c = 0; c < 4; ++c)
                if (wired_[c])
                    add(solved_[c], in[c][n] - first_[c]);
            for (size_t c = 0; c < caps; ++c)
                add(solved_[4 + c], state[c]);
            for (size_t c = 0; c < caps; ++c)
                state[c] = 2. * volts[3 + c] - state[c];
            double* const to = out + n;
            to[0] = std::clamp(volts[0], -limit_, limit_), to[apart] = volts[1], to[2 * apart] = volts[2];
        }
        std::copy_n(state.begin(), caps, state_.begin());
    }

    struct Branch {
        int a = 0, b = 0;
        double g = 0., least = 1.; // `least`: ohms a pot's side keeps at its end
        int state = -1, pot = -1, knob = 0;
        bool lower = false;
        int last = 0, at = 0; // a switch: its last throw, and the one that closes this branch
    };
    struct Amp {
        int out = 0, minus = 0, plus = 0;
    };
    static constexpr int fixed = 5, maxCaps = 11, maxNodes = 24, columns = 4 + maxCaps;
    static constexpr size_t kRows = 16; // three outputs and the capacitors, in whole vectors

    /// Solves the nodes for every input and capacitor voltage, then keeps the rows the step needs.
    bool solve(const double* knob) noexcept {
        bool moved = false;
        for (auto& branch : branches_)
            if (branch.last > 0) {
                const double g = 1. / (std::lround(knob[branch.knob] * branch.last) == branch.at ? wdf::kSpdtClosedOhms : wdf::kSpdtOpenOhms);
                moved |= std::exchange(branch.g, g) != g;
            } else if (branch.pot >= 0)
                if (auto& pot = pots_[static_cast<size_t>(branch.pot)]; pot.moved(knob[branch.knob]))
                    branch.g = 1. / std::max(branch.lower ? pot.lower() : pot.upper(), branch.least), moved = true;
        if (!moved && solvedOnce_)
            return true;
        solvedOnce_ = true;
        std::array<std::array<double, maxNodes + columns>, maxNodes> m{};
        const int size = unknown_ + static_cast<int>(amps_.size());
        const auto stamp = [&](int row, int node, double g) {
            if (row < fixed || node == 0)
                return;
            if (node >= fixed)
                m[static_cast<size_t>(row - fixed)][static_cast<size_t>(node - fixed)] += g;
            else
                m[static_cast<size_t>(row - fixed)][static_cast<size_t>(size + node - 1)] -= g;
        };
        for (const auto& b : branches_) {
            stamp(b.a, b.a, b.g), stamp(b.a, b.b, -b.g), stamp(b.b, b.b, b.g), stamp(b.b, b.a, -b.g);
            if (b.state >= 0) {
                if (b.a >= fixed)
                    m[static_cast<size_t>(b.a - fixed)][static_cast<size_t>(size + 4 + b.state)] += b.g;
                if (b.b >= fixed)
                    m[static_cast<size_t>(b.b - fixed)][static_cast<size_t>(size + 4 + b.state)] -= b.g;
            }
        }
        for (size_t k = 0; k < amps_.size(); ++k) {
            const int row = fixed + unknown_ + static_cast<int>(k);
            if (amps_[k].out >= fixed)
                m[static_cast<size_t>(amps_[k].out - fixed)][static_cast<size_t>(row - fixed)] = 1.;
            stamp(row, amps_[k].plus, 1.), stamp(row, amps_[k].minus, -1.);
        }
        const auto n = static_cast<size_t>(size), wide = n + static_cast<size_t>(4 + caps_);
        for (size_t i = 0; i < n; ++i) {
            size_t best = i;
            for (size_t r = i + 1; r < n; ++r)
                if (std::abs(m[r][i]) > std::abs(m[best][i]))
                    best = r;
            if (std::abs(m[best][i]) < 1e-15)
                return false;
            std::swap(m[i], m[best]);
            for (size_t r = 0; r < n; ++r)
                if (const double f = m[r][i] / m[i][i]; r != i && f != 0.)
                    for (size_t c = i; c < wide; ++c)
                        m[r][c] -= f * m[i][c];
        }
        const auto volts = [&](int node, size_t column) {
            return node >= fixed ? m[static_cast<size_t>(node - fixed)][n + column] / m[static_cast<size_t>(node - fixed)][static_cast<size_t>(node - fixed)]
                                 : node > 0 && static_cast<size_t>(node - 1) == column ? 1. : 0.;
        };
        for (size_t c = 0; c < static_cast<size_t>(4 + caps_); ++c) {
            solved_[c][0] = volts(out_[0], c), solved_[c][1] = volts(out_[1], c), solved_[c][2] = 0.;
            for (const auto& b : branches_) {
                const double across = volts(b.a, c) - volts(b.b, c), stored = b.state >= 0 && c == static_cast<size_t>(4 + b.state) ? 1. : 0.;
                if (b.state >= 0)
                    solved_[c][3 + static_cast<size_t>(b.state)] = across;
                if (b.a == 1 || b.b == 1)
                    solved_[c][2] += (b.a == 1 ? b.g : -b.g) * (across - stored);
            }
        }
        return true;
    }

    std::vector<Branch> branches_;
    std::vector<Amp> amps_;
    std::vector<drum::Pot> pots_;
    std::array<std::array<double, kRows>, columns> solved_{}; // by column: an input or capacitor's share of each output and capacitor
    std::array<bool, 4> wired_{};
    std::array<double, maxCaps> state_{};
    std::array<double, 4> first_{}; // the inputs' rest, from which everything is measured
    std::array<int, 2> out_{};
    double limit_ = 0.; // the op-amp's swing at `out`
    int unknown_ = 0, caps_ = 0;
    bool solvedOnce_ = false;
};

/// The poles where the circuit rings, and the gain at the corner as drawn (Vicanek, Matched Second Order Digital Filters).
class HighPass final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        const double w = 2. * std::numbers::pi * p["hz"].asDouble() / sampleRate, damp = p["damp"].asDouble();
        if (!(w > 0. && damp > 0. && damp < 2.))
            return false;
        const double fall = std::exp(-.5 * damp * w), turn = w * std::sqrt(1. - .25 * damp * damp);
        a1_ = -2. * fall * std::cos(turn), a2_ = fall * fall;
        const std::complex<double> z = std::polar(1., -w);
        gain_ = std::abs(1. + a1_ * z + a2_ * z * z) / (std::norm(1. - z) * damp);
        return true;
    }
    void reset(const double* in, const double*, double* out) noexcept override { s1_ = -gain_ * in[0], s2_ = gain_ * in[0], out[0] = 0.; }
    void step(const double* in, const double*, double* out) noexcept override {
        const double x = gain_ * in[0], y = x + s1_;
        s1_ = s2_ - 2. * x - a1_ * y, s2_ = x - a2_ * y;
        out[0] = y;
    }

private:
    double a1_ = 0., a2_ = 0., gain_ = 0., s1_ = 0., s2_ = 0.;
};

/// Square oscillators that run on by themselves, each edge spread over the two samples around it.
class SquareBank final : public Module {
public:
    std::vector<std::string> inputs() const override { return {}; }
    std::vector<std::string> outputs() const override { return {"sum", "first", "second"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        const auto &hz = p["hz"].arrVal, &duty = p["duty"].arrVal, &volts = p["volts"].arrVal;
        if (hz.empty() || hz.size() > oscillators_.size() || duty.size() != hz.size() || volts.size() != hz.size())
            return false;
        count_ = hz.size(), tap_ = p["tap_volts"].asDouble();
        for (size_t i = 0; i < count_; ++i)
            oscillators_[i] = {hz[i].asDouble() / sampleRate, duty[i].asDouble(), volts[i].asDouble()};
        return true;
    }
    void reset(const double*, const double*, double* out) noexcept override {
        for (size_t i = 0; i < count_; ++i)
            oscillators_[i].phase = std::fmod(.37 * static_cast<double>(i), 1.);
        std::fill(out, out + 3, 0.);
    }
    void step(const double*, const double*, double* out) noexcept override {
        double sum = 0.;
        for (size_t i = 0; i < count_; ++i) {
            auto& o = oscillators_[i];
            if ((o.phase += o.step) >= 1.)
                o.phase -= 1.;
            const double fall = o.phase - o.duty, square = (fall < 0. ? 1. : 0.) + .5 * (edge(o.phase, o.step) - edge(fall < 0. ? fall + 1. : fall, o.step));
            sum += o.volts * square;
            if (i < 2)
                out[1 + i] = tap_ * square;
        }
        out[0] = sum;
    }

private:
    struct Oscillator {
        double step = 0., duty = .5, volts = 0., phase = 0.;
    };
    /// What a rise from -1 to 1 at phase 0 misses of its band-limited form (the usual polynomial).
    static double edge(double phase, double step) noexcept {
        if (phase < step)
            return -(1. - phase / step) * (1. - phase / step);
        if (phase > 1. - step)
            return (1. - (1. - phase) / step) * (1. - (1. - phase) / step);
        return 0.;
    }
    std::array<Oscillator, 6> oscillators_{};
    size_t count_ = 0;
    double tap_ = 0.;
};

} // namespace livewdf::voicelite
