#pragma once

// The Roland TB-303's own modules. Their parameters are the sheet's part values under their designators.
// `tb303-vco`: the slide capacitor, the exponential pair, the falling sawtooth on C33 and the square Q8 slices from it.
// `tb303-env`: the gate and trigger drivers, the main and volume envelopes, the accent sweep and the cutoff's exponential
// converter; out come the ladder's tail current and the VCA's bias current.
// `tb303-vcf`: the diode ladder with its resonance loop, then the VCA. Capacitors only join the two columns, so every level
// carries the whole tail current and the ladder is four differential states. Tim Stinchcombe's analysis of this filter gives
// the coupling high-passes inside the loop, Robin Whittle's of the accent the sweep circuit.

#include "VoiceLiteOsc.h"

#include <array>
#include <numbers>

namespace livewdf::voicelite {

namespace tb303 {
constexpr double kVt = .02585, kIs = 3.841e-14, kBeta = 283., kBetaDual = 447.;
constexpr double kP12 = 12., kRef = 5.333;
constexpr double kIsOta = 5.95e-16, kOtaSense = 100., kOtaInput = 26e3; // the sheet's OTA part
constexpr double kDiodeIs = 2.37e-9, kDiodeVt = 1.905 * kVt;

inline double audioTaper(double position) noexcept { return std::clamp((std::pow(10., position) - 1.) / 9., 1e-4, 1. - 1e-4); }
inline double parallel(double a, double b) noexcept { return a * b / (a + b); }

/// Every number of a module's params by name; false when one is missing.
inline bool read(const wdf::json::Value& params, std::initializer_list<std::pair<const char*, double*>> into) {
    for (const auto& [name, value] : into) {
        if (params[name].type != wdf::json::Type::Number)
            return false;
        *value = params[name].asDouble();
    }
    return true;
}

/// The current `volts` drives through `ohms` and junctions of `slope` volts per e-fold, from the last sample's.
struct Junction {
    double is = kDiodeIs, slope = kDiodeVt, x = 0.;
    double current(double volts, double ohms) noexcept {
        for (int k = 0; k < 2; ++k) {
            const double e = is * std::exp(x);
            x -= std::clamp((ohms * (e - is) + slope * x - volts) / (ohms * e + slope), -2., 2.);
        }
        return std::max(is * std::expm1(x), 0.);
    }
};
} // namespace tb303

class Tb303Vco final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pitch", "slide"}; }
    std::vector<std::string> knobs() const override { return {"tuning", "waveform"}; }
    std::vector<std::string> outputs() const override { return {"wave"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        double rDac, c35, c33, r34, r35, c10, c11;
        if (!tb303::read(block["params"], {{"R74_90", &rDac}, {"C35", &c35}, {"C33", &c33}, {"TM5", &tm5_}, {"R106", &r106_}, {"R100", &r100_},
                                          {"VR2", &vr2_}, {"R118", &r118_}, {"R103", &r103_}, {"TM4", &tm4_}, {"TM4_pos", &tm4Pos_},
                                          {"R102", &r102_}, {"R105", &r105_}, {"R34", &r34}, {"R35", &r35}, {"C10", &c10}, {"R45", &r45_},
                                          {"C11", &c11}, {"R36", &r36_}, {"top", &top_}, {"swing", &swing_}})
            || !blep_.load(block["tables"]["blep"]))
            return false;
        glide_ = -std::expm1(-1. / (rDac * c35 * sampleRate));
        perAmp_ = 1. / (c33 * swing_ * sampleRate);
        off_ = std::exp(-1. / ((r34 + r35) * c10 * sampleRate)), on_ = std::exp(-1. / (r34 * c10 * sampleRate));
        share_ = r35 / (r34 + r35);
        hold_ = 1. / (c11 * sampleRate);
        high_ = source(top_), low_ = source(top_ - swing_);
        delay_ = static_cast<int>(blep_.delay); // whole samples: the naive waveform waits in the ring
        saw_.resize(static_cast<size_t>(blep_.taps)), square_.resize(saw_.size());
        return delay_ == blep_.delay && delay_ < blep_.taps;
    }

    void reset(const double* in, const double* knob, double* out) noexcept override {
        cv_ = in[0], phase_ = c10_ = 0., emitter_ = 9., current_ = 0., volts_ = NAN, conducts_ = false, pos_ = 0;
        out[0] = knob[1] > .5 ? tb303::kRef + 1. : source(top_ - swing_ / 2.);
        std::ranges::fill(saw_, 0.), std::ranges::fill(square_, 0.);
        std::fill_n(saw_.begin(), delay_, out[0]), std::fill_n(square_.begin(), delay_, out[0]);
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        cv_ = in[1] > 3. ? cv_ + (in[0] - cv_) * glide_ : in[0];
        const double inc = std::min(collector(knob[0]) * perAmp_, .45);
        const double base = emitter_ - .62, level = emitter_ - .06 - tb303::kRef;
        double at = 0.;
        for (;;) {
            // Q8 turns on where the ramp passes its base, and off at the reset
            const double crossing = conducts_ ? 1. : std::clamp((high_ - (base + share_ * c10_)) / (high_ - low_), phase_, 1.);
            const double next = at + (crossing - phase_) / inc;
            if (next > 1.) {
                phase_ += (1. - at) * inc;
                break;
            }
            at = std::max(next, 1e-9), phase_ = crossing;
            if (crossing < 1.) {
                conducts_ = true, blep_.add(square_.data(), pos_, at, level, 0.);
            } else {
                phase_ = 0., blep_.add(saw_.data(), pos_, at, high_ - low_, 0.);
                if (std::exchange(conducts_, false))
                    blep_.add(square_.data(), pos_, at, -level, 0.);
            }
        }
        const double saw = source(top_ - swing_ * phase_);
        c10_ = conducts_ ? (saw - base) + (c10_ - (saw - base)) * on_ : c10_ * off_;
        emitter_ += hold_ * ((tb303::kP12 - emitter_) / r45_ - (conducts_ ? level / r36_ : 0.));
        const auto later = static_cast<size_t>((pos_ + delay_) % blep_.taps), now = static_cast<size_t>(pos_);
        saw_[later] += saw, square_[later] += tb303::kRef + (conducts_ ? level : 0.);
        const double s = std::exchange(saw_[now], 0.), q = std::exchange(square_[now], 0.);
        out[0] = knob[1] > .5 ? q : s;
        pos_ = (pos_ + 1) % blep_.taps;
    }

private:
    /// Q26B's collector current: IC11A holds the pair's other half at the reference current.
    double collector(double tuning) noexcept {
        const double span = tb303::kP12 - tb303::kRef;
        const double reference = span / r103_ + tm4Pos_ * span / (r102_ + tm4_ * tm4Pos_ * (1. - tm4Pos_));
        const double a = 1. / (tm5_ + r106_), b = 1. / r100_, c = 1. / (r118_ + vr2_ * tuning * (1. - tuning));
        const double volts = (a * (cv_ - tb303::kRef) - c * tb303::kRef * (1. - tuning)) / (a + b + 1. / (r118_ + .25 * vr2_)); // the knob only offsets: one volt stays one octave
        return std::exchange(volts_, volts) == volts ? current_ : current_ = reference * std::exp(volts / tb303::kVt);
    }
    /// Q28's source for a gate voltage: the 2SK30A-O's square law into R105.
    double source(double gate) const noexcept {
        const double k = .92e-3 * r105_, over = gate + 1.;
        return over - (std::sqrt(1. + 4. * k * over) - 1.) / (2. * k);
    }

    Blep blep_;
    std::vector<double> saw_, square_;
    double tm5_ = 0., r106_ = 0., r100_ = 0., vr2_ = 0., r118_ = 0., r103_ = 0., tm4_ = 0., tm4Pos_ = 0., r102_ = 0., r105_ = 0., r45_ = 0., r36_ = 0.;
    double top_ = 0., swing_ = 1., high_ = 0., low_ = 0., volts_ = NAN, glide_ = 1., perAmp_ = 0., off_ = 0., on_ = 0., share_ = 1., hold_ = 0.;
    double cv_ = 0., phase_ = 0., c10_ = 0., emitter_ = 0., current_ = 0.;
    bool conducts_ = false;
    int delay_ = 0, pos_ = 0;
};

/// Steps every kEvery samples, at once when the gate moves, and slides its outputs to each new value.
class Tb303Env final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"gate", "accent"}; }
    std::vector<std::string> knobs() const override { return {"cutoff", "resonance", "env_mod", "decay", "accent"}; }
    std::vector<std::string> outputs() const override { return {"tail", "bias"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        dt_ = kEvery / sampleRate;
        double c54, r148, r149;
        if (!tb303::read(block["params"], {{"R142", &r142_}, {"R143", &r143_}, {"C72", &c72_}, {"R147", &r147_}, {"R145", &r145_}, {"C54", &c54},
                                          {"R148", &r148}, {"R149", &r149}, {"R150", &r150_}, {"R152", &r152_}, {"C62", &c62_}, {"R138", &r138_},
                                          {"VR6", &vr6_}, {"R117", &r117_}, {"VR7", &vr7_}, {"R119", &r119_}, {"C36", &c36_}, {"R120", &r120_},
                                          {"R133", &r133_}, {"R131", &r131_}, {"C42", &c42_}, {"R123", &r123_}, {"R130", &r130_}, {"R132", &r132_},
                                          {"R46", &r46_}, {"VR4", &vr4_}, {"C13", &c13_}, {"R72", &r72_}, {"VR5", &vr5_}, {"R61", &r61_},
                                          {"R63", &r63_}, {"R71", &r71_}, {"VR3", &vr3_}, {"R47", &r47_}, {"R73", &r73_}, {"TM3", &tm3_},
                                          {"R64", &r64_}, {"R65", &r65_}, {"R69", &r69_}}))
            return false;
        // Q38 conducts until C54 has charged to where R148 carries no more than R149 takes at its base
        trigger_ = r148 * c54 * std::log((tb303::kP12 - .65) / (.65 * r148 / r149));
        return true;
    }

    void reset(const double*, const double* knob, double* out) noexcept override {
        drive_ = meg_ = n36_ = bias_ = 0., mega_ = 1.4, veg_ = tb303::kP12 - 1., sweep_ = q9_ = 3.3, vbe_ = .55, pulse_ = 0., gate_ = false, wait_ = 0;
        decay_ = {}, sweepDiode_ = {}, accentDiode_ = {};
        gateDiode_ = {std::exp((tb303::kDiodeVt * std::log(tb303::kDiodeIs) + tb303::kVt * std::log(tb303::kIs)) / (tb303::kDiodeVt + tb303::kVt)),
                      tb303::kDiodeVt + tb303::kVt, 0.};
        for (int i = 0; i < 4000; ++i)
            advance(false, false, knob);
        now_ = to_, slope_ = {};
        std::ranges::copy(now_, out);
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const bool gate = in[0] > 3.;
        if (gate && !gate_)
            pulse_ = trigger_;
        if (std::exchange(gate_, gate) != gate)
            wait_ = 0;
        if (wait_ == 0) {
            now_ = to_;
            advance(gate, in[1] < 3., knob);
            for (size_t i = 0; i < slope_.size(); ++i)
                slope_[i] = (to_[i] - now_[i]) / kEvery;
            wait_ = kEvery;
        }
        --wait_;
        for (size_t i = 0; i < slope_.size(); ++i)
            out[i] = now_[i] += slope_[i];
    }

private:
    static constexpr int kEvery = 8;
    static constexpr std::array<size_t, 3> kLog{0, 2, 3}; // Cut Off Freq, Env Mod, Decay

    void advance(bool gate, bool accented, const double* knob) noexcept {
        using namespace tb303;
        for (size_t i = 0; i < taper_.size(); ++i)
            if (std::exchange(turned_[i], knob[kLog[i]]) != knob[kLog[i]])
                taper_[i] = audioTaper(knob[kLog[i]]);
        const auto charge = [&](double& volts, double target, double tau) { volts += (target - volts) * -std::expm1(-dt_ / tau); };
        // C72 holds Q36 off for some milliseconds after a gate starts and on for some after it ends
        const double on = kIs * std::exp((drive_ - r147_ * emitter36_) / kVt);
        emitter36_ += (on - emitter36_) / (1. + on * r147_ / kVt);
        const double most = kP12 / r145_, base = emitter36_ / kBeta + std::max(emitter36_ - most, 0.);
        drive_ = std::max(drive_ + dt_ / c72_ * ((gate ? (kP12 - drive_) / r143_ : 0.) - drive_ / r142_ - base), 0.);
        const double driver = std::min(emitter36_, most) * r145_;

        // the main envelope: C62 charged by the trigger, emptied through DECAY, which an accent shorts, into three diodes
        if (pulse_ > 0.) {
            charge(mega_, kP12 - .1 - .35, (r152_ + r150_) * c62_);
            charge(veg_, .02, (r130_ + r132_) * c42_);
            pulse_ -= dt_;
        }
        const double low = kDiodeVt * std::log((kRef - .56) / r117_ / kDiodeIs);
        decay_.slope = 2. * kDiodeVt;
        mega_ -= dt_ / c62_ * decay_.current(mega_ - low, r138_ + (accented ? 200. : vr6_ * taper_[2]));
        const double open = std::clamp(1. - meg_ / 1.437, 0., 1.), sink = 1.9e-3 * (1. - open * open) + 1e-9;
        meg_ = std::max(.5 * meg_ + .5 * (mega_ - kVt * (2. * std::log(sink / kIs) - std::log(kBeta))), 0.);

        // the accent: MEG on the ACCENT pot feeds the VCA through C36 and, past D24, the sweep on C13 behind RESONANCE's second gang
        const double turned = std::clamp(knob[4], 1e-4, 1. - 1e-4), track = vr7_ * turned * (accented ? 1. - turned : 1.);
        const double divide = 1. + track / r119_, wiper = ((accented ? meg_ * turned : 0.) + track * n36_ / r119_) / divide;
        const double r = std::clamp(knob[1], 1e-4, 1. - 1e-4), toCap = vr4_ * (1. - r), toDiode = vr4_ * r + r46_ + track / divide;
        const double base10 = q9_ + node10_, load = 1. / toCap + 1. / r72_, rest = (sweep_ / toCap + base10 / r72_) / load;
        const double sweepIn = sweepDiode_.current(wiper - rest, toDiode + 1. / load), accent = wiper - track / divide * sweepIn;
        wiper_ = rest + sweepIn / load;
        charge(sweep_, (base10 / r72_ + sweepIn) * r72_, (toCap + r72_) * c13_);
        const double pin = kVt * std::log(std::max(bias_, 1e-9) / kIsOta) + kOtaSense * bias_, pushed = accentDiode_.current(n36_ - pin, r120_);
        n36_ += (dt_ / c36_) * ((accent - n36_) / r119_ - pushed) / (1. + dt_ / c36_ * (1. / r119_ + 1. / r120_));

        // the volume envelope: C42 recharging through R123 closes Q31, which feeds the VCA while the gate driver is on
        const double held = gateDiode_.current(driver - veg_, r133_ + r131_);
        // and with C42 near empty Q31 saturates: its collector junction takes part of both currents back into C42
        const double back = kIs / kIsOta * std::exp((kOtaSense * bias_ - veg_) / kVt);
        bias_ = (held + pushed) / (1. + back);
        veg_ += dt_ / c42_ * ((kP12 - veg_) / r123_ + held / kBeta + bias_ * back);

        // Q9 sets the emitters, CUT OFF FREQ gives Q10 its current, ENV MOD and the sweep its base: Q11 is their exponential
        const double x = taper_[1], up = vr5_ * (1. - x), down = vr5_ * x + r61_, m = meg_ - q9_;
        const double c = taper_[0], above = vr3_ * (1. - c), below = vr3_ * c + r47_, supply = kP12 - q9_;
        const double knobAmps = std::max((supply * below / (above + below) - vbe_) / (parallel(above, below) + r73_ + tm3_), 1e-9);
        const double env = parallel(up, down) + r63_, g = 1. / r71_ + 1. / env + 1. / r72_;
        node10_ = (m * down / (up + down) / env + (wiper_ - q9_) / r72_ + knobAmps / kBeta) / g;
        const double held10 = std::max(knobAmps - tail_ / kBeta, 1e-10);
        const double drawn = held10 * std::exp(node10_ / kVt), full = (4.68 - q9_ - .1) / r69_;
        tail_ = drawn / (1. + drawn / full);
        vbe_ = kVt * std::log(tail_ / kIs + 1.);
        const double sunk = tail_ + supply / (above + below) + m / (up + down) + (wiper_ - q9_) / r72_;
        q9_ += .5 * (kRef * r64_ / (r64_ + r65_) + kVt * std::log(std::max(sunk, 1e-6) / kIs) + std::max(sunk, 0.) / kBeta * parallel(r64_, r65_) - q9_);
        to_ = {tail_, bias_};
    }

    double r142_ = 0., r143_ = 0., c72_ = 0., r147_ = 0., r145_ = 0., r150_ = 0., r152_ = 0., c62_ = 0., r138_ = 0., vr6_ = 0., r117_ = 0., vr7_ = 0.;
    double r119_ = 0., c36_ = 0., r120_ = 0., r133_ = 0., r131_ = 0., c42_ = 0., r123_ = 0., r130_ = 0., r132_ = 0., r46_ = 0., vr4_ = 0., c13_ = 0.;
    double r72_ = 0., vr5_ = 0., r61_ = 0., r63_ = 0., r71_ = 0., vr3_ = 0., r47_ = 0., r73_ = 0., tm3_ = 0., r64_ = 0., r65_ = 0., r69_ = 0.;
    double dt_ = 0., trigger_ = 0., pulse_ = 0., drive_ = 0., emitter36_ = 0., mega_ = 0., meg_ = 0., veg_ = 0., n36_ = 0., sweep_ = 0., wiper_ = 0.;
    double q9_ = 3.3, node10_ = 0., vbe_ = .55, tail_ = 0., bias_ = 0.;
    tb303::Junction decay_, sweepDiode_, accentDiode_, gateDiode_;
    std::array<double, 2> now_{}, to_{}, slope_{};
    std::array<double, 3> taper_{}, turned_{NAN, NAN, NAN};
    bool gate_ = false;
    int wait_ = 0;
};

class Tb303Vcf final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "tail", "bias"}; }
    std::vector<std::string> knobs() const override { return {"resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        double r62, c17, r70, c25, r113, r116, r112, r109, r108, r110, c14, r121, c21, r122, c22, r124, r129, r127, r128, c23, r97, r98;
        std::array<double, 4> c{};
        if (!tb303::read(block["params"], {{"R62", &r62}, {"C17", &c17}, {"R70", &r70}, {"C18", &c[0]}, {"C19", &c[1]}, {"C24", &c[2]}, {"C26", &c[3]},
                                          {"C25", &c25}, {"R113", &r113}, {"R116", &r116}, {"R112", &r112}, {"R109", &r109}, {"R108", &r108},
                                          {"R110", &r110}, {"C14", &c14}, {"VR4", &vr4_}, {"C15", &c15_}, {"R67", &r67_}, {"R99", &r99_}, {"C23", &c23},
                                          {"R97", &r97}, {"R98", &r98}, {"C21", &c21}, {"R121", &r121}, {"C22_VCA", &c22}, {"R122", &r122},
                                          {"R124", &r124}, {"R129", &r129}, {"R127", &r127}, {"R128", &r128}}))
            return false;
        rate_ = sampleRate;
        for (size_t i = 0; i < 4; ++i)
            step_[i] = 1. / (4. * c[i] * sampleRate);
        scale_ = 2. * std::numbers::pi * tb303::kVt * c[3] * 4.;
        const auto pole = [&](double ohms, double farads) { return 1. / (2. * ohms * farads * sampleRate); };
        in_.set(pole(r62 + r70, c17)), inGain_ = r70 / (r62 + r70);
        const double divider = tb303::kRef * r109 / (r116 + r112 + r109);
        double tail = 5e-4;
        for (int i = 0; i < 20; ++i)
            tail = (divider - tb303::kVt * std::log(tail / tb303::kIs)) / r108;
        amp_ = r110 * tail / 2.;
        const double side = parallel(r113, 2. * tb303::kBetaDual * tb303::kVt / tail); // each half couples through its own capacitor
        pair_.set(pole(side, c25)), drain_ = step_[3] / side;
        output_.set(pole(1. / (1. / vr4_ + 1. / r121 + 1. / r122), c14));
        return_.set(pole(r97 + r98, c23)), returnGain_ = r98 / (r97 + r98);
        vca_[0].set(pole(r121 + r124, c21)), vca_[1].set(pole(r122 + r124, c22));
        const double across = tb303::kOtaInput / (tb303::kOtaInput + 2. * r124);
        vcaGain_ = {across * r124 / (r121 + r124), across * r124 / (r122 + r124)};
        load_ = parallel(r129 + r127, r128);
        return true;
    }

    void reset(const double* in, const double*, double* out) noexcept override {
        for (auto* filter : {&in_, &pair_, &output_, &wiper_, &return_, &vca_[0], &vca_[1]})
            filter->s = 0.;
        in_.s = in[0];
        state_ = {}, last_ = before_ = {}, out[0] = tb303::kRef, resonance_ = NAN;
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        if (std::exchange(resonance_, knob[0]) != knob[0]) {
            const double r = std::clamp(knob[0], 1e-4, 1. - 1e-4), source = vr4_ * r * (1. - r) + r67_;
            wiper_.set(1. / (2. * (source + r99_) * c15_ * rate_)), wiperGain_ = r * r99_ / (source + r99_);
        }
        // the ladder's own frequency, matched where the trapezoidal rule bends it
        const double tail = in[1], bent = std::min(std::numbers::pi / rate_ * tail / scale_ * std::numbers::sqrt2, 1.4);
        const double warp = (15. - bent * bent) / (15. - 6. * bent * bent); // tan(x) / x
        const double x = in_.process(in[0]) * inGain_;
        // one pass, each tanh's slope taken where the last two samples lead
        std::array<float, 8> bend;
        for (size_t k = 0; k < bend.size(); ++k)
            bend[k] = gain(2.f * last_[k] - before_[k]);
        before_ = last_;
        const double unit = tail / (2. * tb303::kVt);
        // The levels' tridiagonal equations, C dw/dt = (g (w[k+1] - w[k]) - below) / 2 with below = gBelow (w[k] - w[k-1]) or
        // the input pair's current, by their continuants, so nothing is divided on the way up:
        // whole[k] w[k] = own[k] + drawn[k] * (current drawn at the bottom) + up[k] * whole[k-1] * w[k+1]
        std::array<double, 4> own, drawn, up;
        std::array<double, 5> whole{1.}; // from k = -1
        for (size_t k = 0; k < 4; ++k) {
            const double h = step_[k] * warp, below = k ? h * unit * bend[k] : 0.;
            // Q21's input takes its share from the top
            const double taken = k == 3 ? drain_ * warp * pair_.gain() : 0.;
            up[k] = h * unit * bend[k + 1];
            whole[k + 1] = (1. + up[k] + below + taken) * whole[k] - (k ? below * up[k - 1] * whole[k - 1] : 0.);
            own[k] = (state_[k] + taken * pair_.s) * whole[k] + (k ? below * own[k - 1] : 0.);
            drawn[k] = k ? below * drawn[k - 1] : -h;
        }
        // the current drawn is tail * tanh(x - fed back); the loop's high-passes are each gain * input - what they hold
        const double g0 = unit * bend[0];
        const double through = -amp_ / (2. * tb303::kVt) * bend[5];
        const double lift = through * output_.gain() * wiperGain_ * wiper_.gain() * returnGain_ * return_.gain() * pair_.gain();
        const double held = -(((through * pair_.gain() * pair_.s + output_.s) * output_.gain() * wiperGain_ + wiper_.s) * wiper_.gain() * returnGain_
                              + returnGain_ * return_.s) * return_.gain();
        std::array<double, 4> w;
        w[3] = (own[3] + drawn[3] * g0 * (x - held)) / (whole[4] + drawn[3] * g0 * lift);
        const double input = x - lift * w[3] - held, current = g0 * input;
        for (size_t k = 3; k-- > 0;)
            w[k] = (own[k] + drawn[k] * current + up[k] * whole[k] * w[k + 1]) * (1. / whole[k + 1]);
        const double pair = pair_.gain() * (w[3] - pair_.s), driven = through * pair;
        constexpr double unit2 = 1. / (2. * tb303::kVt);
        const auto turned = [](double volts) { return static_cast<float>(volts * unit2); };
        last_ = {turned(input), turned(w[1] - w[0]), turned(w[2] - w[1]), turned(w[3] - w[2]), turned(-w[3]), turned(pair)};
        for (size_t k = 0; k < 4; ++k)
            state_[k] = 2. * w[k] - state_[k];
        pair_.process(w[3]);
        const double vcf = output_.process(driven);
        return_.process(wiper_.process(vcf * wiperGain_));
        const double v = vca_[0].process(vcf) * vcaGain_[0] + vca_[1].process(vcf) * vcaGain_[1];
        const double u = v * unit2;
        out[0] = tb303::kRef + in[2] * load_ * u * gain(u);
    }

private:
    /// tanh(x) / x: Lambert's fraction, within 1e-4 over the range it is used in
    template <class T> static T gain(T x) noexcept {
        const T q = x * x, over = 135135 + q * (17325 + q * (378 + q)), under = 135135 + q * (62370 + q * (3150 + 28 * q));
        return (q > 24 ? T(1) : over) / (q > 24 ? std::abs(x) : under);
    }
    static double parallel(double a, double b) noexcept { return tb303::parallel(a, b); }
    struct Highpass {
        double g = 0., k = 1., s = 0.;
        void set(double pole) noexcept { g = pole, k = 1. / (1. + pole); }
        double gain() const noexcept { return k; }
        double process(double x) noexcept {
            const double y = (x - s) * k;
            s += 2. * g * y;
            return y;
        }
    };
    Highpass in_, pair_, output_, wiper_, return_;
    std::array<Highpass, 2> vca_;
    std::array<double, 2> vcaGain_{};
    std::array<double, 4> step_{}, state_{};
    std::array<float, 8> last_{}, before_{}; // the last two idle: a whole register is quicker
    double rate_ = 48000., scale_ = 1., inGain_ = 0., amp_ = 0., vr4_ = 0., c15_ = 0., r67_ = 0., r99_ = 0., returnGain_ = 0., load_ = 0., drain_ = 0.;
    double resonance_ = NAN, wiperGain_ = 0.;
};

} // namespace livewdf::voicelite
