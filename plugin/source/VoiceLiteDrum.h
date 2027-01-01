#pragma once

// Drum voices struck by a trigger, each part's equations from the drawing's values (Werner, Abel and Smith, DAFx-14, "A
// Physically-Informed, Circuit-Bendable, Digital Model of the Roland TR-808 Bass Drum Circuit"): `strike`, the trigger
// pulse at the accent's height through its shaper; `sweep`, the switch that raises the pitch for a few milliseconds and
// kicks the resonator when it lets go; `bridged-t`, its ringing op-amp; `tone-level`, the output's low-pass and pot;
// `resonator`, the other voices' bridged-T; `hit-env`, a capacitor the pulse charges; `hold-env`, one that holds a second down; `noise-gate`, the transistor that
// chops noise with it; `two-pole`, a filter of two resistors and two capacitors; `sum-amp`, the summing op-amp with the
// level pot in its feedback.

#include "VoiceLite.h"
#include "devices/WrightOmega.h"
#include "spice/Circuit.h"

#include <algorithm>
#include <cmath>
#include <numbers>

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

inline double conductance(double ohms) { return ohms > 0. ? 1. / ohms : 0.; } // a resistor left out of the profile is not there

/// wdf::wrightOmega's values and slopes, eight cells to the unit up to 56 and whole ones above.
inline constexpr int kFine = 768, kCoarse = 544;
inline const auto omegas = [] {
    std::array<std::array<double, 2>, kFine + kCoarse + 2> table;
    for (int i = 0; i < static_cast<int>(table.size()); ++i) {
        const bool fine = i <= kFine;
        const double w = wdf::wrightOmega(fine ? i / 8. - 40. : i - kFine - 1 + 56.);
        table[static_cast<size_t>(i)] = {w, w / (1. + w) * (fine ? .125 : 1.)};
    }
    return table;
}();
/// The solution of w + ln(w) = z, within a millionth of itself.
inline double omega(double z) noexcept {
    const bool fine = z < 56.;
    const double at = fine ? (z + 40.) * 8. : z - 56.;
    if (!(at > 0.))
        return 0.;
    if (!fine && at >= kCoarse)
        return wdf::wrightOmega(z);
    const int i = static_cast<int>(at);
    const double t = at - i;
    const auto* const near = &omegas[static_cast<size_t>(fine ? i : i + kFine + 1)];
    const auto [a, rise] = near[0];
    const auto [b, end] = near[1];
    return a + t * (rise + t * (3. * (b - a) - 2. * rise - end + t * (rise + end - 2. * (b - a))));
}

/// Current of a junction behind a resistor: is (exp(v / nvt) - 1), solved in closed form.
struct Junction {
    double is = 0., perVolt = 0., scale = 0., shift = 0.;
    void load(double ohms, double saturation, double nvt) noexcept {
        is = saturation, perVolt = 1. / nvt, scale = nvt / ohms, shift = std::log(is / scale) + is / scale;
    }
    double current(double volts) const noexcept { return scale * omega(shift + volts * perVolt) - is; }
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
        gc_ = 2. * p["c"].asDouble() * sampleRate, gThrough_ = drum::conductance(p["r_through"].asDouble()), gGround_ = 1. / p["r_ground"].asDouble();
        gBeyond_ = drum::conductance(p["r_beyond"].asDouble());
        gLoad_ = 1. / p["r_load"].asDouble(), gOff_ = drum::conductance(p["r_off"].asDouble()), offVolts_ = p["off_volts"].asDouble();
        is_ = p["diode_is"].asDouble(), nvt_ = p["diode_n"].asDouble() * drum::vt, most_ = p["most"].asDouble(15.);
        return width_ > 0 && gc_ > 0. && (is_ == 0. || nvt_ > 0.);
    }

    void reset(const double*, const double*, double* out) noexcept override { left_ = 0, was_ = false, y_ = current_ = pulse_ = out[0] = out[1] = 0.; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const bool high = in[0] > 2.5;
        if (high && !was_)
            left_ = width_, height_ = std::min(in[1] > 2.5 ? low_ + (high_ - low_) * knob[0] : plain_, most_);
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
        double shaped = (is_ > 0. ? nvt_ * drum::omega(b / (a * nvt_) + std::log(is_ / (a * nvt_))) : 0.) - b / a;
        if (shaped > diodeDrop)
            shaped = (diodeDrop * gBeyond_ - b) / (a + gBeyond_);
        y_ = (history + j - shaped * g) / sum;
        current_ = gc_ * y_ - history;
        out[0] = pulse_ = shaped + y_, out[1] = shaped;
    }

private:
    int width_ = 0, left_ = 0;
    bool was_ = false;
    double plain_ = 0., low_ = 0., high_ = 0., most_ = 0., height_ = 0., gc_ = 0., gThrough_ = 0., gGround_ = 0., gLoad_ = 0., gOff_ = 0., offVolts_ = 0.;
    static constexpr double diodeDrop = .45;
    double gBeyond_ = 0., is_ = 0., nvt_ = 0., y_ = 0., current_ = 0., pulse_ = 0.; // gBeyond_: what a diode adds above its drop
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
    std::vector<std::string> knobs() const override { return {"decay", "mod", "tune"}; }
    std::vector<std::string> outputs() const override { return {"out", "comm"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        dt_ = 1. / sampleRate, perC1_ = 1. / p["c1"].asDouble(), perC2_ = 1. / p["c2"].asDouble(), gBridge_ = 1. / p["r_bridge"].asDouble();
        gShunt_ = 1. / p["r_shunt"].asDouble(), gKick_ = 1. / p["r_kick"].asDouble(), gBack_ = 1. / p["r_back"].asDouble(), limit_ = p["limit"].asDouble();
        gIn_ = 1. / p["r_in"].asDouble(), gFeedback_ = 1. / p["r_feedback"].asDouble(), perCFeedback_ = 1. / p["c_feedback"].asDouble();
        decay_.load(p["decay"]), tune_.load(p["tune"]);
        rGround_ = p["r_ground"].asDouble();
        const double rb = p["r_base"].asDouble();
        const double is = p["is"].asDouble(), bf = p["bf"].asDouble(), br = p["br"].asDouble(), nf = p["nf"].asDouble(), nr = p["nr"].asDouble();
        drive_ = bf / rb;
        // Below ground the switch's transistor conducts backwards out of its resting base and shortens the resistance to
        // ground: the pitch's fall as the ringing dies (its Ebers-Moll law stepped over the base voltage).
        backward_.clear();
        for (double drop = 20.; drop > 1e-10; drop *= .94) {
            const double base = .044 - drop, forward = is * std::expm1(base / (nf * drum::vt)), reverse = br * (drop / rb - forward / bf);
            backward_.push_back({base - nr * drum::vt * std::log1p(reverse / is), forward, reverse * (1. + 1. / br)});
        }
        ground(rGround_);
        return perC1_ > 0. && perC2_ > 0. && perCFeedback_ > 0. && limit_ > 0.;
    }

    void reset(const double* in, const double* knob, double* out) noexcept override {
        x_ = {}, plus_ = in[0], env_ = in[1], out[0] = out[1] = 0.;
        turn(knob);
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        turn(knob);
        const double plus = .5 * (plus_ + in[0]), env = .5 * (env_ + in[1]), kick = in[2];
        const auto a = slope(x_, plus_, env_, kick), b = slope(moved(a, .5), plus, env, kick);
        const auto c = slope(moved(b, .5), plus, env, kick), d = slope(moved(c, 1.), in[0], in[1], kick);
        for (size_t i = 0; i < x_.size(); ++i)
            x_[i] += dt_ / 6. * (a[i] + 2. * (b[i] + c[i]) + d[i]);
        plus_ = in[0], env_ = in[1];
        out[0] = std::clamp(plus_ - x_[0] - x_[1], -limit_, limit_);
        out[1] = out[0] + x_[1];
    }

private:
    using State = std::array<double, 3>; // the volts on the two arms' capacitors and on the decay's
    static constexpr int cells = 1024, perVolt = 128;

    void turn(const double* knob) noexcept {
        if (decay_.moved(knob[0]))
            gDecay_ = 1. / decay_.lower(), backOhms_ = 1. / (gFeedback_ + gDecay_);
        const bool tuned = knob[1] > .5;
        if (static_cast<int>(tune_.moved(knob[2])) | static_cast<int>(std::exchange(tuned_, tuned) != tuned))
            ground(tuned ? tune_.upper() : rGround_);
    }
    /// The currents to ground with `ohms` behind the switch.
    void ground(double ohms) noexcept {
        parallel_ = 1. / (gShunt_ + 1. / ohms);
        const auto point = [&](size_t n) {
            if (n >= backward_.size())
                return std::pair{0., 0.};
            const auto& [collector, forward, back] = backward_[n];
            const double i = collector / ohms + forward - back, at = collector + i / gShunt_;
            return at < 0. ? std::pair{at, i} : std::pair{0., 0.};
        };
        auto low = point(0), high = low;
        size_t next = 0;
        for (size_t k = 0; k < law_.size(); ++k) {
            const double at = (static_cast<double>(k) - cells) / perVolt;
            while (high.first <= at && high.first < 0.)
                low = high, high = point(++next);
            const double w = high.first > low.first ? std::clamp((at - low.first) / (high.first - low.first), 0., 1.) : 0.;
            law_[k] = low.second * (1. - w) + high.second * w;
        }
    }
    State moved(const State& by, double share) const noexcept { return {x_[0] + share * dt_ * by[0], x_[1] + share * dt_ * by[1], x_[2] + share * dt_ * by[2]}; }
    double shunt(double volts, double env) const noexcept {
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
        const double back = -(out * gIn_ + x[2] * gDecay_) * backOhms_, bridge = -(x[0] + x[1]) * gBridge_;
        return {bridge * perC1_, (bridge - shunt(comm, env) - (comm - kick) * gKick_ - (comm - back) * gBack_) * perC2_, -(back + x[2]) * gDecay_ * perCFeedback_};
    }

    struct Backward {
        double collector, forward, back;
    };
    std::vector<Backward> backward_; // the switch's transistor below ground: its volts, and the two currents it passes
    drum::Pot decay_, tune_;
    bool tuned_ = false;
    std::array<double, cells + 1> law_{};
    State x_{};
    double dt_ = 0., perC1_ = 0., perC2_ = 0., gBridge_ = 0., gShunt_ = 0., parallel_ = 0., drive_ = 0., gKick_ = 0., gBack_ = 0., gIn_ = 0., gFeedback_ = 0.;
    double gDecay_ = 0., backOhms_ = 0., perCFeedback_ = 0., limit_ = 0., plus_ = 0., env_ = 0., rGround_ = 0.;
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

class Resonator final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"plus", "in"}; }
    std::vector<std::string> knobs() const override { return {"tuning", "mod", "bridge"}; }
    std::vector<std::string> outputs() const override { return {"out", "inverted"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        k1_ = .5 / (p["c1"].asDouble() * sampleRate), k2_ = .5 / (p["c2"].asDouble() * sampleRate), rBridge_ = p["r_bridge"].asDouble(), rSeries_ = p["r_series"].asDouble();
        bridge_.load(p["bridge"]), bridge(rBridge_);
        rShunt_ = p["r_shunt"].asDouble(), gShunt_ = 1. / rShunt_, gBack_ = drum::conductance(p["r_back"].asDouble());
        drop_ = p["drop"].asDouble(), divide_ = p["divide"].asDouble(1.), limit_ = p["limit"].asDouble();
        lag_ = sampleRate / (std::numbers::pi * p["gbw"].asDouble()), share_ = 1. / (1. + lag_);
        tuning_.load(p["tuning"]), is_ = p["diode_is"].asDouble(), nvt_ = p["diode_n"].asDouble() * drum::vt;
        if (is_ > 0. && (nvt_ <= 0. || tuning_.ohms <= 0.))
            return false;
        return k1_ > 0. && k2_ > 0. && gBridge_ > 0. && rShunt_ > 0. && limit_ > 0. && lag_ > 0.;
    }
    void reset(const double*, const double*, double* out) noexcept override { h1_ = h2_ = comm_ = y_ = error_ = out[0] = out[1] = 0.; }

    // Both capacitors by the trapezoid as in the circuit's engine. The op-amp's finite bandwidth costs its output the slope
    // over 2 pi gbw; at its rail it no longer drives its input.
    void step(const double* in, const double* knob, double* out) noexcept override {
        if (tuning_.ohms > 0. && tuning_.moved(knob[0])) {
            const double upper = tuning_.upper();
            gShunt_ = 1. / (rShunt_ + upper), past_ = rShunt_ * gShunt_, rPast_ = tuning_.lower() + past_ * upper, diode_.load(rPast_, is_, nvt_);
        }
        if (const bool modded = knob[1] > .5; bridge_.ohms > 0. && (static_cast<int>(bridge_.moved(knob[2])) | static_cast<int>(std::exchange(modded_, modded) != modded)))
            bridge(modded ? rSeries_ + bridge_.upper() : rBridge_);
        const double plus = divide_ * (drop_ > 0. ? std::max(in[0] - drop_, 0.) : in[0]), open = (plus + lag_ * y_ + error_) * share_;
        double x1 = 0., x2 = 0., y = 0.;
        const double b = k1_ * gBridge_, a = 1. + b, c = h1_ + k1_ * in[1];
        for (bool again = true; again;) {
            double g = gShunt_ + gBack_, j = 0.;
            if (is_ > 0.) {
                // The diode pair bridges r_shunt into the tuning pot, so a loud hit starts higher: its tangent at `comm_`.
                const double forward = diode_.current(past_ * std::abs(comm_)), pair = 1. + is_ / (forward + is_);
                const double slope = past_ * past_ * pair / (rPast_ + nvt_ / (forward + is_));
                j = std::copysign(past_ * forward * pair, comm_) - slope * comm_, g += slope;
            }
            if (std::exchange(solved_, g) != g) {
                const auto row = [&](double d, double e) { return Row{d, 1. / (a * e - b * d)}; };
                free_ = row(k2_ * (gBridge_ - (g + gBack_) * share_), 1. + k2_ * (gBridge_ + g * (1. - share_) - gBack_ * share_));
                railed_ = row(k2_ * gBridge_, 1. + k2_ * (gBridge_ + g));
            }
            const auto solve = [&](const Row& row, double f) { x2 = (a * f - row.d * c) * row.scale, x1 = (c - b * x2) * perA_; };
            solve(free_, h2_ + k2_ * (in[1] - j - (g + gBack_) * open));
            if (y = open - (x1 + x2) * share_; std::abs(y) > limit_) {
                y = std::copysign(limit_, y);
                solve(railed_, h2_ + k2_ * (in[1] - j - (g + gBack_) * y));
            }
            again = is_ > 0. && std::abs(y + x2 - comm_) > .05; // a strike's jump takes a new tangent
            comm_ = y + x2;
        }
        h1_ = 2. * x1 - h1_, h2_ = 2. * x2 - h2_;
        error_ = std::abs(y) < limit_ ? lag_ * (y - y_) - error_ : 0., y_ = y;
        out[0] = y, out[1] = -y;
    }

private:
    struct Row {
        double d = 0., scale = 1.;
    };
    void bridge(double ohms) noexcept { gBridge_ = 1. / ohms, perA_ = 1. / (1. + k1_ * gBridge_), solved_ = NAN; }
    drum::Pot tuning_, bridge_;
    bool modded_ = false;
    drum::Junction diode_;
    Row free_, railed_; // the second capacitor's equation at the conductance `solved_`, the op-amp free and at its rail
    double solved_ = NAN, perA_ = 1.;
    double k1_ = 0., k2_ = 0., gBridge_ = 0., rBridge_ = 0., rSeries_ = 0., rShunt_ = 0., gShunt_ = 0., gBack_ = 0., drop_ = 0., divide_ = 1., limit_ = 0.;
    double is_ = 0., nvt_ = 0., past_ = 0., rPast_ = 0., h1_ = 0., h2_ = 0., comm_ = 0.;
    double lag_ = 0., share_ = 0., y_ = 0., error_ = 0.;
};

class HitEnv final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pulse", "load", "slow_load", "share", "choke"}; }
    std::vector<std::string> knobs() const override { return {"amount", "decay"}; }
    std::vector<std::string> outputs() const override { return {"out", "slow"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        const double c = p["c"].asDouble();
        perC_ = 1. / (c * sampleRate), perSlow_ = drum::conductance(p["c_slow"].asDouble() * sampleRate), gSlow_ = drum::conductance(p["r_slow"].asDouble());
        charge_ = 1. - std::exp(-1. / (p["r_charge"].asDouble() * c * sampleRate)), drop_ = p["drop"].asDouble(), full_ = p["full"].asDouble();
        rLeak_ = p["r_leak"].asDouble(), gLeak_ = drum::conductance(rLeak_), rEnd_ = p["r_end"].asDouble();
        gFollower_ = drum::conductance(p["r_follower"].asDouble()), perHold_ = drum::conductance(p["c_hold"].asDouble() * sampleRate);
        gDischarge_ = drum::conductance(p["r_discharge"].asDouble()), gShare_ = drum::conductance(p["r_share"].asDouble());
        amount_.load(p["amount"]), decay_.load(p["decay"]);
        return perC_ > 0. && charge_ > 0.;
    }
    void reset(const double*, const double*, double* out) noexcept override { v_ = slow_ = out[0] = out[1] = 0., hold_ = turnOn; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        if (amount_.ohms > 0. && amount_.moved(knob[0]))
            share_ = (amount_.lower() + rEnd_) / (amount_.ohms + rEnd_);
        if (decay_.ohms > 0. && decay_.moved(knob[1]))
            (perHold_ > 0. ? gHold_ : gLeak_) = 1. / (rLeak_ + decay_.lower());
        double leak = v_ * gLeak_; // `share`: another capacitor on the same trigger, through the diodes' leakage
        if (perHold_ > 0.) {
            // The decay's timer: struck to zero, it lets the envelope go when it has crept up to a transistor's threshold. `choke` turns on a second one.
            hold_ = in[0] > drop_ ? 0. : std::min(hold_ + (supply - hold_) * gHold_ * perHold_, turnOn);
            leak = in[4] > turnOn ? v_ * gDischarge_ : std::min(v_ * gDischarge_, 3.577e-14 * std::exp(hold_ / (1.01 * drum::vt)));
        }
        const double held = gFollower_ > 0. ? std::max(v_ - vbe, 0.) : v_, across = (held - slow_) * gSlow_;
        const double to = full_ > 0. ? (in[0] > drop_) * full_ : share_ * in[0] - drop_;
        v_ += std::max(to - v_, 0.) * charge_ - (leak + (v_ - in[3]) * gShare_ + in[1] + (gFollower_ > 0. ? held * gFollower_ : across)) * perC_;
        slow_ += (across - in[2]) * perSlow_;
        out[0] = gFollower_ > 0. ? std::max(v_ - vbe, 0.) : v_, out[1] = slow_;
    }

private:
    static constexpr double vbe = .6, turnOn = .65, supply = 15.;
    drum::Pot amount_, decay_;
    double perC_ = 0., perSlow_ = 0., gSlow_ = 0., charge_ = 0., drop_ = 0., full_ = 0., rLeak_ = 0., gLeak_ = 0., rEnd_ = 0., share_ = 1.;
    double gFollower_ = 0., perHold_ = 0., gHold_ = 0., gDischarge_ = 0., gShare_ = 0., hold_ = turnOn, v_ = 0., slow_ = 0.;
};

/// A struck capacitor that keeps a transistor on; while it is on a second one runs down, and out is how far it is below the supply.
class HoldEnv final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pulse"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        const double c = p["c"].asDouble() * sampleRate, hold = p["c_hold"].asDouble() * sampleRate;
        leak_ = std::exp(-1. / (p["r_leak"].asDouble() * c)), perC_ = 1. / c, drop_ = p["drop"].asDouble(), outDrop_ = p["out_drop"].asDouble();
        rCollector_ = p["r_collector"].asDouble(), bf_ = p["bf"].asDouble();
        fall_ = 1. / (p["r_hold"].asDouble() * hold), rise_ = 1. / (rCollector_ * hold);
        base_.load(p["r_base"].asDouble(), p["is"].asDouble() / bf_, p["nf"].asDouble() * drum::vt);
        return c > 0. && hold > 0. && rCollector_ > 0.;
    }
    void reset(const double*, const double*, double* out) noexcept override { v_ = out[0] = 0., held_ = supply; }

    void step(const double* in, const double*, double* out) noexcept override {
        const double base = base_.current(v_), collector = std::max(supply - bf_ * base * rCollector_, 0.);
        v_ = std::max(v_ * leak_ - base * perC_, in[0] - drop_);
        held_ += collector > held_ + drop_ ? (collector - drop_ - held_) * rise_ : (collector - held_) * fall_;
        out[0] = std::max(supply - held_ - outDrop_, 0.);
    }

private:
    static constexpr double supply = 15.;
    drum::Junction base_;
    double leak_ = 0., perC_ = 0., drop_ = 0., outDrop_ = 0., rCollector_ = 0., bf_ = 0., fall_ = 0., rise_ = 0., v_ = 0., held_ = supply;
};

class NoiseGate final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "env", "in2", "load"}; }
    std::vector<std::string> outputs() const override { return {"out", "load", "collector"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        const double is = p["is"].asDouble(), br = p["br"].asDouble(), nvt = p["nf"].asDouble() * drum::vt;
        bf_ = p["bf"].asDouble();
        perCin_ = 1. / (p["c_in"].asDouble() * sampleRate), gIn_ = 1. / (perCin_ + p["r_in"].asDouble()), gBias_ = 1. / p["r_bias"].asDouble();
        bias_ = p["bias"].asDouble(), supply_ = p["supply"].asDouble(), drop_ = p["drop"].asDouble();
        share_ = p["share"].asDouble(1.), share2_ = p["share2"].asDouble();
        rNode_ = 1. / (gIn_ + gBias_), re_ = p["r_emitter"].asDouble();
        gLoad_ = 1. / p["r_load"].asDouble(), gHold_ = p["c_load"].asDouble() * sampleRate, gOut_ = drum::conductance(p["r_out"].asDouble()), rOut_ = 1. / (gLoad_ + gHold_ + gOut_);
        perCout_ = gOut_ * drum::conductance(p["c_out"].asDouble() * sampleRate);
        if (!(is > 0. && bf_ > 0. && br > 0. && nvt > 0. && gHold_ >= 0.))
            return false;
        const double rb = p["r_base"].asDouble() + re_, starved = is * (1. / bf_ + 1. / br);
        active_.load(rNode_ + rb + bf_ * re_, is / bf_, nvt), starved_.load(rNode_ + rb, starved, nvt);
        drum::Junction still;
        still.load(1. / gBias_ + rb, starved, nvt), rest_ = still.current(bias_) / gBias_ - bias_ + p["rest_in"].asDouble();
        if (const double diode = p["diode_is"].asDouble(); diode > 0.)
            feed_.load(rOut_, diode, p["diode_n"].asDouble() * drum::vt);
        return true;
    }
    void reset(const double*, const double*, double* out) noexcept override {
        cap_ = rest_, v_ = supply_, coupled_ = gOut_ > 0. ? v_ : 0., out[0] = v_ - coupled_, out[1] = 0., out[2] = supply_;
    }

    // The noise reaches the base through its capacitor; the collector is fed from the envelope, or from the supply with only
    // the bias coming from the envelope.
    void step(const double* in, const double*, double* out) noexcept override {
        const double bias = bias_ > 0. ? bias_ : in[1], supply = supply_ > 0. ? supply_ : in[1];
        const double input = share_ * in[0] + share2_ * in[2], open = (gIn_ * (input - cap_) + gBias_ * bias) * rNode_;
        double base = active_.current(open), collector = bf_ * base;
        // Out of current the collector sits on its floor and the base junction takes what is left.
        const double unloaded = (gHold_ * v_ + supply * gLoad_ + gOut_ * coupled_) * rOut_;
        if (const double most = feed_.is > 0. ? feed_.current(unloaded) : std::max((unloaded - drop_ - saturated) / rOut_, 0.); collector > most)
            collector = most, base = starved_.current(open - most * re_);
        v_ = unloaded - collector * rOut_;
        const double at = open - base * rNode_;
        cap_ += (input - cap_ - at) * gIn_ * perCin_;
        coupled_ += (v_ - coupled_) * perCout_;
        out[0] = v_ - coupled_, out[1] = (supply - v_) * gLoad_ + in[3], out[2] = std::max(v_ - drop_, 0.);
    }

private:
    static constexpr double saturated = .05;
    drum::Junction active_, starved_, feed_;
    double bf_ = 0., perCin_ = 0., gIn_ = 0., gBias_ = 0., bias_ = 0., supply_ = 0., drop_ = 0., rNode_ = 0., re_ = 0.;
    double rest_ = 0., gLoad_ = 0., gHold_ = 0., rOut_ = 0., share_ = 1., share2_ = 0., cap_ = 0., v_ = 0.;
    double gOut_ = 0., perCout_ = 0., coupled_ = 0.; // a capacitor and resistor the collector drives
};

class TwoPole final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in"}; }
    std::vector<std::string> outputs() const override { return {"low", "band", "high"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        g_ = std::numbers::pi * p["hz"].asDouble() / sampleRate, damp_ = p["damp"].asDouble(), gain_ = p["gain"].asDouble(1.);
        solve_ = 1. / (1. + g_ * (g_ + damp_));
        return g_ > 0. && damp_ > 0.;
    }
    void reset(const double* in, const double*, double* out) noexcept override { band_ = out[1] = out[2] = 0., low_ = in[0], out[0] = gain_ * in[0]; }
    void step(const double* in, const double*, double* out) noexcept override {
        const double high = (in[0] - low_ - (g_ + damp_) * band_) * solve_, band = band_ + g_ * high, low = low_ + g_ * band;
        band_ = band + g_ * high, low_ = low + g_ * band;
        out[0] = gain_ * low, out[1] = gain_ * band, out[2] = gain_ * high;
    }

private:
    double g_ = 0., damp_ = 0., solve_ = 0., gain_ = 1., band_ = 0., low_ = 0.;
};

// source1, source2: what drives the sum, in siemens; over 2 pi gbw it slows the op-amp like more c_feedback.
class SumAmp final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in1", "in2", "in3", "mute", "source1", "source2"}; }
    std::vector<std::string> knobs() const override { return {"blend", "level"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        half_ = .5 / sampleRate, gFeedback_ = 1. / p["r_feedback"].asDouble(), cFeedback_ = p["c_feedback"].asDouble();
        const auto &r = p["r"].arrVal, &c = p["c"].arrVal;
        if (r.size() != legs || c.size() != legs)
            return false;
        for (size_t i = 0; i < legs; ++i)
            c_[i] = c[i].asDouble(), leg(i, r[i].asDouble());
        rBlend_ = p["r_blend"].asDouble(), blend_.load(p["blend"]), level_.load(p["level"]);
        perGbw_ = drum::conductance(2. * std::numbers::pi * p["gbw"].asDouble());
        limit_ = p["limit"].asDouble(), beta_ = p["mute_beta"].asDouble(), pinch_ = p["mute_vto"].asDouble();
        return cFeedback_ > 0. && level_.ohms > 0. && limit_ > 0.;
    }
    void reset(const double*, const double*, double* out) noexcept override { state_ = {}, out_ = out[0] = 0.; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        if (blend_.ohms > 0. && blend_.moved(knob[0])) {
            // the pot joins two legs and its wiper goes on through r_blend: each leg's transfer resistance to the sum
            const double a = blend_.lower(), b = blend_.upper(), across = a + b;
            leg(0, a + rBlend_ * across / b), leg(1, b + rBlend_ * across / a);
        }
        if (level_.moved(knob[1]))
            gLevel_ = 1. / level_.lower();
        double current = 0.;
        for (size_t i = 0; i < legs; ++i)
            if (g_[i] > 0.) {
                const double v = (in[i] - state_[i]) * k_[i];
                current += (in[i] - v - state_[i]) * g_[i];
                state_[i] += 2. * v;
            }
        const double g = gFeedback_ + gLevel_ + 2. * beta_ * std::max(pinch_ - in[3], 0.), a = half_ / (cFeedback_ + (in[4] + in[5]) * perGbw_);
        const double y = std::clamp((out_ - a * current) / (1. + a * g), -limit_, limit_);
        out_ = 2. * y - out_;
        out[0] = y;
    }

private:
    static constexpr size_t legs = 3;
    void leg(size_t i, double ohms) { g_[i] = drum::conductance(ohms), k_[i] = c_[i] > 0. ? half_ / (ohms * c_[i] + half_) : 0.; }
    drum::Pot blend_, level_;
    std::array<double, legs> c_{}, g_{}, k_{}, state_{};
    double half_ = 0., rBlend_ = 0., gFeedback_ = 0., cFeedback_ = 0., gLevel_ = 0., perGbw_ = 0., limit_ = 0., beta_ = 0., pinch_ = 0., out_ = 0.;
};

} // namespace livewdf::voicelite
