#pragma once

// Drum voices struck by a trigger, each part's equations from the drawing's values (Werner, Abel and Smith, DAFx-14, "A
// Physically-Informed, Circuit-Bendable, Digital Model of the Roland TR-808 Bass Drum Circuit"): `strike`, the trigger
// pulse at the accent's height through its shaper; `sweep`, the switch that raises the pitch for a few milliseconds and
// kicks the resonator when it lets go; `bridged-t`, the ringing op-amp (including the toms' tuning and diode arm);
// `tone-level`, the output's low-pass and pot; `hit-env`, `square-bank`, `swing-vca` and `clap-burst`, the other voices.

#include "VoiceLite.h"
#include "devices/WrightOmega.h"
#include "spice/Circuit.h"

#include <algorithm>
#include <cmath>

namespace livewdf::voicelite {

namespace drum {
constexpr double vt = .02585;

struct Pot {
    double ohms = 0., mid = 0., at = -1.;
    wdf::PotTaper taper = wdf::PotTaper::Linear;
    void load(const wdf::json::Value& v) { ohms = v["ohms"].asDouble(), mid = v["mid"].asDouble(), taper = wdf::potTaperNamed(v["taper"].asString()); }
    bool moved(double position) noexcept { return std::exchange(at, position) != position; }
    double upper() const noexcept { return wdf::Pot::resistances(ohms, at, taper, mid).first; }
    double lower() const noexcept { return wdf::Pot::resistances(ohms, at, taper, mid).second; }
};
} // namespace drum

class Strike final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"trigger", "accent"}; }
    std::vector<std::string> knobs() const override { return {"accent"}; }
    std::vector<std::string> outputs() const override { return {"pulse", "shaped"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        width_ = static_cast<int>(std::lround(p["width_s"].asDouble() * sampleRate));
        plain_ = p["plain"].asDouble(), low_ = p["accent_low"].asDouble(), high_ = p["accent_high"].asDouble();
        gc_ = 2. * p["c"].asDouble() * sampleRate, gThrough_ = 1. / p["r_through"].asDouble(), gGround_ = 1. / p["r_ground"].asDouble();
        gLoad_ = 1. / p["r_load"].asDouble(), gOff_ = 1. / p["r_off"].asDouble(), offVolts_ = p["off_volts"].asDouble();
        is_ = p["diode_is"].asDouble(), nvt_ = p["diode_n"].asDouble() * drum::vt;
        return width_ > 0 && gc_ > 0. && is_ > 0. && nvt_ > 0.;
    }

    void reset(const double*, const double*, double* out) noexcept override { left_ = 0, was_ = false, y_ = current_ = pulse_ = out[0] = out[1] = 0.; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const bool high = in[0] > 2.5;
        if (high && !was_)
            left_ = width_, height_ = in[1] > 2.5 ? low_ + (high_ - low_) * knob[0] : plain_;
        was_ = high;
        if (left_ == 0 && std::abs(y_) < 1e-9) {
            y_ = current_ = pulse_ = out[0] = out[1] = 0.;
            return;
        }
        // The gate transistor holds the pulse; let go, it still drains the node through its reverse gain down to offVolts_.
        const bool on = left_ > 0, drains = !on && pulse_ > offVolts_;
        left_ -= on;
        const double g = on ? 1. : gLoad_ + drains * gOff_, j = on ? height_ : drains * offVolts_ * gOff_;
        const double sum = gc_ + gThrough_ + g, history = gc_ * y_ + current_;
        const double a = gGround_ + g - g * g / sum, b = g * (history + j) / sum - j + is_;
        const double shaped = nvt_ * wdf::wrightOmega(b / (a * nvt_) + std::log(is_ / (a * nvt_))) - b / a;
        y_ = (history + j - shaped * g) / sum;
        current_ = gc_ * y_ - history;
        out[0] = pulse_ = shaped + y_, out[1] = shaped;
    }

private:
    int width_ = 0, left_ = 0;
    bool was_ = false;
    double plain_ = 0., low_ = 0., high_ = 0., height_ = 0., gc_ = 0., gThrough_ = 0., gGround_ = 0., gLoad_ = 0., gOff_ = 0., offVolts_ = 0.;
    double is_ = 0., nvt_ = 0., y_ = 0., current_ = 0., pulse_ = 0.;
};

class Sweep final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pulse", "comm"}; }
    std::vector<std::string> outputs() const override { return {"env", "kick"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        const double rc = p["r_collector"].asDouble(), rb = p["r_base"].asDouble(), c = p["c_kick"].asDouble();
        on_ = p["on_volts"].asDouble(), supply_ = p["supply"].asDouble(), charge_ = 1. / (p["r_hold"].asDouble() * p["c_hold"].asDouble() * sampleRate);
        baseCharge_ = 1. / (p["c_hold"].asDouble() * sampleRate * p["bf"].asDouble()), is_ = p["is"].asDouble(), nvt_ = p["nf"].asDouble() * drum::vt;
        source_ = 1. / (1. / rc + 1. / rb), open_ = (supply_ / rc + vbe / rb) * source_;
        rise_ = 1. - std::exp(-1. / (source_ * c * sampleRate));
        kick_ = 1. / (p["r_kick"].asDouble() * c * sampleRate), leak_ = 1. / (p["r_leak"].asDouble() * c * sampleRate);
        return is_ > 0. && nvt_ > 0. && rise_ > 0.;
    }

    void reset(const double*, const double*, double* out) noexcept override { hold_ = saturated, stored_ = out[0] = rest, out[1] = 0.; }

    void step(const double* in, const double*, double* out) noexcept override {
        if (in[0] > on_)
            hold_ = 0.;
        double target = rest;
        if (hold_ < saturated) {
            const double collector = is_ * std::exp(hold_ / nvt_);
            target = std::max(open_ - collector * source_, rest);
            hold_ = std::min(hold_ + (supply_ - hold_) * charge_ - collector * baseCharge_, saturated);
        }
        // Rising, the switch charges the kick capacitor through its diode; falling, the capacitor takes the far side below ground.
        if (target >= stored_ + clamp) {
            stored_ += (target - clamp - stored_) * rise_;
            out[0] = stored_ + clamp, out[1] = clamp;
        } else {
            out[0] = target, out[1] = target - stored_;
            stored_ += (out[1] - in[1]) * kick_ + out[1] * leak_;
        }
    }

private:
    static constexpr double vbe = .62, saturated = .65, rest = .044, clamp = .5;
    double on_ = 0., supply_ = 0., charge_ = 0., baseCharge_ = 0., is_ = 0., nvt_ = 0., source_ = 0., open_ = 0., rise_ = 0., kick_ = 0., leak_ = 0.;
    double hold_ = saturated, stored_ = rest;
};

class BridgedT final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"plus", "env", "kick"}; }
    std::vector<std::string> knobs() const override { return {"decay", "tuning"}; }
    std::vector<std::string> outputs() const override { return {"out", "comm"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        dt_ = 1. / sampleRate, perC1_ = 1. / p["c1"].asDouble(), perC2_ = 1. / p["c2"].asDouble(), gBridge_ = 1. / p["r_bridge"].asDouble();
        plain_ = p["plain"].asBool(), tom_ = p["tom"].asBool();
        plusGain_ = p["plus_gain"].asDouble(1.);
        rShunt_ = p["r_shunt"].asDouble(), limit_ = p["limit"].asDouble(12.6);
        const auto conductance = [](double r) { return r > 0. ? 1. / r : 0.; };
        gShunt_ = conductance(rShunt_), gKick_ = conductance(p["r_kick"].asDouble()), gBack_ = conductance(p["r_back"].asDouble());
        gIn_ = conductance(p["r_in"].asDouble()), gFeedback_ = conductance(p["r_feedback"].asDouble());
        const double feedbackC = p["c_feedback"].asDouble();
        perCFeedback_ = feedbackC > 0. ? 1. / feedbackC : 0.;
        decay_.load(p["decay"]), tuning_.load(p["tuning"]);
        diodeIs_ = p["diode_is"].asDouble(), diodeNvt_ = p["diode_n"].asDouble() * drum::vt;
        const double rg = p["r_ground"].asDouble(), rb = p["r_base"].asDouble();
        const double is = p["is"].asDouble(), bf = p["bf"].asDouble(), br = p["br"].asDouble(), nf = p["nf"].asDouble(), nr = p["nr"].asDouble();
        drive_ = rb > 0. ? bf / rb : 0., parallel_ = rg > 0. ? 1. / (gShunt_ + 1. / rg) : 0.;
        // Below ground the switch's transistor conducts backwards out of its resting base and shortens the resistance to
        // ground: the pitch's fall as the ringing dies (its Ebers-Moll law stepped over the base voltage).
        if (!plain_ && !tom_) {
            if (!(rg > 0. && rb > 0. && is > 0. && bf > 0. && br > 0. && nf > 0. && nr > 0.))
                return false;
            std::vector<double> volts, current;
            for (double drop = 20.; drop > 1e-10; drop *= .94) {
                const double base = .044 - drop, forward = is * std::expm1(base / (nf * drum::vt)), reverse = br * (drop / rb - forward / bf);
                const double collector = base - nr * drum::vt * std::log1p(reverse / is), i = collector / rg + forward - reverse * (1. + 1. / br);
                const double at = collector + i / gShunt_;
                if (at >= 0.)
                    break;
                volts.push_back(at), current.push_back(i);
            }
            volts.push_back(0.), current.push_back(0.);
            if (!std::ranges::is_sorted(volts))
                return false;
            for (size_t k = 0; k < law_.size(); ++k)
                law_[k] = table(volts, current, (static_cast<double>(k) - cells) / perVolt);
        }
        return perC1_ > 0. && perC2_ > 0. && rShunt_ > 0. && limit_ > 0.;
    }

    void reset(const double* in, const double* knob, double* out) noexcept override {
        x_ = {}, plus_ = plusGain_ * in[0], env_ = in[1], out[0] = out[1] = 0.;
        turn(knob);
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        turn(knob);
        const double input = plusGain_ * in[0], plus = .5 * (plus_ + input), env = .5 * (env_ + in[1]), kick = in[2];
        const auto a = slope(x_, plus_, env_, kick), b = slope(moved(a, .5), plus, env, kick);
        const auto c = slope(moved(b, .5), plus, env, kick), d = slope(moved(c, 1.), input, in[1], kick);
        for (size_t i = 0; i < x_.size(); ++i)
            x_[i] += dt_ / 6. * (a[i] + 2. * (b[i] + c[i]) + d[i]);
        plus_ = input, env_ = in[1];
        out[0] = std::clamp(plus_ - x_[0] - x_[1], -limit_, limit_);
        out[1] = out[0] + x_[1];
    }

private:
    using State = std::array<double, 3>; // the volts on the two arms' capacitors and on the decay's
    static constexpr int cells = 1024, perVolt = 128;

    void turn(const double* knob) noexcept {
        if (perCFeedback_ > 0. && decay_.moved(knob[0]))
            gDecay_ = 1. / decay_.lower(), backOhms_ = 1. / (gFeedback_ + gDecay_);
        if (tom_ && tuning_.moved(knob[1]))
            gShunt_ = 1. / (rShunt_ + tuning_.upper());
    }
    State moved(const State& by, double share) const noexcept { return {x_[0] + share * dt_ * by[0], x_[1] + share * dt_ * by[1], x_[2] + share * dt_ * by[2]}; }
    double shunt(double volts, double env) const noexcept {
        if (plain_)
            return volts * gShunt_;
        if (tom_) {
            const double v = std::abs(volts), r = tuning_.ohms;
            const double diode = diodeIs_ > 0. && diodeNvt_ > 0. && r > 0.
                ? diodeNvt_ / r * wdf::wrightOmega(std::log(diodeIs_ * r / diodeNvt_) + (v + diodeIs_ * r) / diodeNvt_) - diodeIs_ : 0.;
            return volts * gShunt_ + std::copysign(diode, volts);
        }
        const double collector = drive_ * std::max(env - .62, 0.);
        if (volts >= 0.)
            return (volts - std::max((volts * gShunt_ - collector) * parallel_, 0.)) * gShunt_;
        if (collector > 0.)
            return volts * gShunt_;
        const double at = std::max((volts * perVolt) + cells, 0.);
        const auto k = std::min(static_cast<size_t>(at), law_.size() - 2);
        return law_[k] + (at - static_cast<double>(k)) * (law_[k + 1] - law_[k]);
    }
    State slope(const State& x, double plus, double env, double kick) const noexcept {
        const double out = std::clamp(plus - x[0] - x[1], -limit_, limit_), comm = out + x[1];
        const double back = tom_ ? -out : perCFeedback_ > 0. ? -(out * gIn_ + x[2] * gDecay_) * backOhms_ : 0.;
        const double bridge = -(x[0] + x[1]) * gBridge_;
        return {bridge * perC1_, (bridge - shunt(comm, env) - (comm - kick) * gKick_ - (comm - back) * gBack_) * perC2_, -(back + x[2]) * gDecay_ * perCFeedback_};
    }

    drum::Pot decay_, tuning_;
    std::array<double, cells + 1> law_{};
    State x_{};
    double dt_ = 0., perC1_ = 0., perC2_ = 0., gBridge_ = 0., gShunt_ = 0., parallel_ = 0., drive_ = 0., gKick_ = 0., gBack_ = 0., gIn_ = 0., gFeedback_ = 0.;
    bool plain_ = false, tom_ = false;
    double rShunt_ = 0., diodeIs_ = 0., diodeNvt_ = 0.;
    double gDecay_ = 0., backOhms_ = 0., perCFeedback_ = 0., limit_ = 0., plusGain_ = 1., plus_ = 0., env_ = 0.;
};

class ToneLevel final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in"}; }
    std::vector<std::string> knobs() const override { return {"tone", "level"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        half_ = .5 / sampleRate, series_ = p["r_series"].asDouble(), across_ = p["r_across"].asDouble(), rest_ = p["rest"].asDouble();
        cTone_ = p["c_tone"].asDouble(), cIn_ = p["c_in"].asDouble(), cOut_ = p["c_out"].asDouble(), rOut_ = p["r_out"].asDouble(), rLoad_ = p["r_load"].asDouble();
        tone_.load(p["tone"]), level_.load(p["level"]);
        return cTone_ > 0. && cIn_ > 0. && cOut_ > 0.;
    }
    void reset(const double*, const double* knob, double* out) noexcept override { low_ = in_ = out_ = 0., turn(knob), out[0] = rest_; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        turn(knob);
        const double toned = pole(low_, in[0] * divide_, kTone_);
        const double wiper = (toned - pole(in_, toned, kIn_)) * tap_;
        out[0] = rest_ + (wiper - pole(out_, wiper, kOut_)) * rLoad_ / (rOut_ + rLoad_);
    }

private:
    static double pole(double& state, double x, double k) noexcept {
        const double v = (x - state) * k, y = v + state;
        state = y + v;
        return y;
    }
    void turn(const double* knob) noexcept {
        if (!(static_cast<int>(tone_.moved(knob[0])) | static_cast<int>(level_.moved(knob[1]))))
            return;
        const double track = tone_.ohms - tone_.lower(), from = series_ + track * across_ / (track + across_);
        const double low = level_.lower(), top = level_.ohms - low, end = rOut_ + rLoad_, bottom = low * end / (low + end), load = top + bottom;
        const auto k = [&](double ohms, double farads) { return half_ / (ohms * farads + half_); };
        divide_ = load / (from + load), tap_ = bottom / load;
        kTone_ = k(from * divide_, cTone_), kIn_ = k(load, cIn_), kOut_ = k(end + top * low / level_.ohms, cOut_);
    }

    drum::Pot tone_, level_;
    double half_ = 0., series_ = 0., across_ = 0., rest_ = 0., cTone_ = 0., cIn_ = 0., cOut_ = 0., rOut_ = 0., rLoad_ = 0.;
    double divide_ = 0., tap_ = 0., kTone_ = 0., kIn_ = 0., kOut_ = 0., low_ = 0., in_ = 0., out_ = 0.;
};

class HitEnv final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pulse", "choke"}; }
    std::vector<std::string> knobs() const override { return {"decay"}; }
    std::vector<std::string> outputs() const override { return {"out", "slow"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        rate_ = sampleRate, drop_ = p["drop"].asDouble(), charge_ = p["charge"].asDouble(1.);
        c_ = p["c"].asDouble(), r_ = p["r"].asDouble(), slowC_ = p["slow_c"].asDouble(), slowR_ = p["slow_r"].asDouble();
        decay_.load(p["decay"]);
        return rate_ > 0. && c_ > 0. && r_ > 0.;
    }

    void reset(const double*, const double* knob, double* out) noexcept override { env_ = slow_ = 0., turn(knob[0]), out[0] = out[1] = 0.; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        turn(knob[0]);
        if (in[0] > drop_)
            env_ = std::max(env_, charge_ * (in[0] - drop_));
        else
            env_ *= release_;
        if (in[1] > drop_)
            env_ = 0.;
        slow_ += (env_ - slow_) * slowK_;
        out[0] = env_, out[1] = slow_;
    }

private:
    void turn(double position) noexcept {
        if (!decay_.moved(position))
            return;
        release_ = std::exp(-1. / (rate_ * c_ * (r_ + decay_.lower())));
        slowK_ = slowC_ > 0. && slowR_ > 0. ? -std::expm1(-1. / (rate_ * slowC_ * slowR_)) : 1.;
    }
    drum::Pot decay_;
    double rate_ = 0., drop_ = 0., charge_ = 1., c_ = 0., r_ = 0., slowC_ = 0., slowR_ = 0.;
    double release_ = 0., slowK_ = 1., env_ = 0., slow_ = 0.;
};

class SquareBank final : public Module {
public:
    std::vector<std::string> inputs() const override { return {}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        high_ = p["high"].asDouble(), low_ = p["low"].asDouble();
        const auto& periods = p["periods_s"].arrVal;
        const auto& weights = p["weights"].arrVal;
        if (periods.empty() || periods.size() > phase_.size() || weights.size() != periods.size())
            return false;
        count_ = periods.size();
        for (size_t i = 0; i < count_; ++i)
            increment_[i] = 1. / (sampleRate * periods[i].asDouble()), weight_[i] = weights[i].asDouble();
        return std::ranges::all_of(increment_.begin(), increment_.begin() + static_cast<std::ptrdiff_t>(count_), [](double x) { return x > 0. && x < .5; });
    }

    void reset(const double*, const double*, double* out) noexcept override { phase_.fill(0.), out[0] = 0.; }

    void step(const double*, const double*, double* out) noexcept override {
        double sum = 0.;
        for (size_t i = 0; i < count_; ++i) {
            const double p = phase_[i], next = p + increment_[i], edge = p < .5 ? .5 : 1.;
            const double before = p < .5 ? high_ : low_, after = p < .5 ? low_ : high_;
            const double fraction = next < edge ? 1. : (edge - p) / increment_[i];
            sum += weight_[i] * (before * fraction + after * (1. - fraction));
            phase_[i] = next >= 1. ? next - 1. : next;
        }
        out[0] = sum;
    }

private:
    std::array<double, 6> increment_{}, weight_{}, phase_{};
    size_t count_ = 0;
    double high_ = 0., low_ = 0.;
};

class SwingVca final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "env"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double) override {
        const auto read = [](const wdf::json::Value& from, std::vector<double>& to) {
            to.clear();
            for (const auto& value : from.arrVal)
                to.push_back(value.asDouble());
        };
        const auto& p = block["params"];
        read(p["input"], input_), read(p["env"], env_), read(p["table"], table_);
        const auto rises = [](const std::vector<double>& x) {
            return std::adjacent_find(x.begin(), x.end(), std::greater_equal{}) == x.end();
        };
        return input_.size() >= 2 && env_.size() >= 2 && rises(input_) && rises(env_) && table_.size() == input_.size() * env_.size();
    }

    void reset(const double* in, const double* knob, double* out) noexcept override { step(in, knob, out); }

    void step(const double* in, const double*, double* out) noexcept override {
        const auto cell = [](const std::vector<double>& knots, double x, size_t& at, double& mix) {
            const auto upper = std::upper_bound(knots.begin(), knots.end(), std::clamp(x, knots.front(), knots.back()));
            at = std::clamp<size_t>(static_cast<size_t>(upper - knots.begin()), 1, knots.size() - 1) - 1;
            mix = (std::clamp(x, knots.front(), knots.back()) - knots[at]) / (knots[at + 1] - knots[at]);
        };
        size_t x = 0, e = 0;
        double wx = 0., we = 0.;
        cell(input_, in[0], x, wx), cell(env_, in[1], e, we);
        const auto at = [&](size_t ee, size_t xx) { return table_[ee * input_.size() + xx]; };
        out[0] = (at(e, x) * (1. - wx) + at(e, x + 1) * wx) * (1. - we)
               + (at(e + 1, x) * (1. - wx) + at(e + 1, x + 1) * wx) * we;
    }

private:
    std::vector<double> input_, env_, table_;
};

class ClapBurst final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"trigger"}; }
    std::vector<std::string> outputs() const override { return {"burst", "tail"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        for (const auto& time : p["times_s"].arrVal)
            times_.push_back(static_cast<int>(std::lround(time.asDouble() * sampleRate)));
        burstDecay_ = std::exp(-1. / (p["burst_tau_s"].asDouble() * sampleRate));
        tailDecay_ = std::exp(-1. / (p["tail_tau_s"].asDouble() * sampleRate));
        height_ = p["height"].asDouble(1.);
        return !times_.empty() && std::ranges::is_sorted(times_) && burstDecay_ > 0. && tailDecay_ > 0.;
    }

    void reset(const double*, const double*, double* out) noexcept override { at_ = -1, next_ = 0, was_ = false, burst_ = tail_ = out[0] = out[1] = 0.; }

    void step(const double* in, const double*, double* out) noexcept override {
        const bool high = in[0] > 2.5;
        if (high && !was_)
            at_ = 0, next_ = 0, tail_ = height_;
        was_ = high;
        if (at_ >= 0) {
            if (next_ < times_.size() && at_ == times_[next_])
                burst_ = height_, ++next_;
            ++at_;
        }
        out[0] = burst_, out[1] = tail_;
        burst_ *= burstDecay_, tail_ *= tailDecay_;
    }

private:
    std::vector<int> times_;
    int at_ = -1;
    size_t next_ = 0;
    bool was_ = false;
    double burstDecay_ = 0., tailDecay_ = 0., height_ = 1., burst_ = 0., tail_ = 0.;
};

} // namespace livewdf::voicelite
