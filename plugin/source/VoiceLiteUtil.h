#pragma once

// Utility module Lites: the players of `contour`, `glide`, `sample-hold`, `mixer`, `noise` and `lfo`.

#include "VoiceLiteOsc.h"

#include "spice/Circuit.h"

#include <cstdint>

namespace livewdf::voicelite {

namespace detail {
inline std::vector<double> vec(const wdf::json::Value& v) {
    std::vector<double> out;
    for (const auto& x : v.arrVal) out.push_back(x.asDouble());
    return out;
}
inline double logRheostat(double pos, double maxR, double mid = 0.) noexcept {
    return maxR * std::clamp(wdf::taperFraction(pos, wdf::PotTaper::Log, mid), 1e-4, 1.);
}
} // namespace detail

class Contour final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"gate"}; }
    std::vector<std::string> knobs() const override { return {"attack", "decay", "sustain", "decay_sw"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        fs = sampleRate;
        for (auto [k, dst] : {std::pair{"ca", &ca}, {"ra", &ra}, {"va", &va}, {"vth", &vth}, {"cd", &cd}, {"rd", &rd}, {"cr", &cr}, {"rr", &rr},
                              {"s0", &s0}, {"s1", &s1}, {"s2", &s2}, {"on_delay", &onDelay}, {"taper_mid", &mid}, {"off_delay", &offDelay}, {"tau_off", &tauOff}})
            *dst = p[k].asDouble();
        vr = detail::vec(p["vr"]), map = detail::vec(p["map"]);
        return vr.size() == 4 && map.size() == 4 && ca > 0 && cd > 0 && cr > 0;
    }

    void reset(const double*, const double* knob, double* out) noexcept override {
        c = rest(knob), stage = 0, gate = 0., timer = -1., target = 0;
        out[0] = c;
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const bool on = in[0] > 2.5;
        if (on != (gate > 2.5)) timer = (on ? onDelay : offDelay) * fs, target = on ? 1 : 3;
        gate = in[0];
        if (timer >= 0) {
            timer -= 1;
            if (timer < 0 && (target == 1 || stage != 0)) stage = target;
        }
        if (stage == 1) {
            c = va + (c - va) * up(knob[0], [&](double k) { return std::exp(-1. / (ca * (detail::logRheostat(k, 1e6, mid) + ra) * fs)); });
            if (c >= vth) stage = 2;
        } else if (stage == 2) {
            const double tgt = s0 + s1 * knob[2] + s2 * knob[2] * knob[2];
            c = tgt + (c - tgt) * down(knob[1], [&](double k) { return std::exp(-1. / (cd * (detail::logRheostat(k, 1e6, mid) + rd) * fs)); });
        } else if (stage == 3) {
            const double r = rest(knob);
            c = r + (c - r) * off(knob[3] > 0.5 ? knob[1] : -1., [&](double k) { return std::exp(-1. / ((k < 0. ? tauOff : cr * (detail::logRheostat(k, 1e6, mid) + rr)) * fs)); });
        } else {
            c = rest(knob);
        }
        out[0] = map[0] + c * (map[1] + c * (map[2] + c * map[3]));
    }

private:
    double rest(const double* knob) noexcept {
        const auto decades = [this](double k) { return std::log10(detail::logRheostat(k, 1e6, mid)); };
        return vr[0] + vr[1] * knob[2] + vr[2] * attackLog(knob[0], decades) + vr[3] * decayLog(knob[1], decades);
    }
    Held up, down, off, attackLog, decayLog;
    std::vector<double> vr, map;
    double fs = 48000., ca = 0., ra = 0., va = 0., vth = 0., cd = 0., rd = 0., cr = 0., rr = 0., s0 = 0., s1 = 0., s2 = 0.;
    double mid = 0., onDelay = 0., offDelay = 0., tauOff = 0., c = 0., gate = 0., timer = -1.;
    int stage = 0, target = 0;
};

/// `glide` (inputs pitch, gate; knobs glide, glide_sw) and `sample-hold` (inputs in, clock) share the S/H cap law.
class Glide final : public Module {
public:
    explicit Glide(bool sampleHold = false) : hold(sampleHold) {}
    std::vector<std::string> inputs() const override { return hold ? std::vector<std::string>{"in", "clock"} : std::vector<std::string>{"pitch", "gate"}; }
    std::vector<std::string> knobs() const override { return hold ? std::vector<std::string>{} : std::vector<std::string>{"glide", "glide_sw"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        hold = p["mode"].asString() == "sample-hold";
        fs = sampleRate;
        for (auto [k, dst] : {std::pair{"c", &cu}, {"r0", &r0}, {"tau_off", &tauOff}, {"cd", &cdn}, {"r0d", &r0d}, {"vd", &vd},
                              {"tau_off_d", &tauOffD}, {"gain", &gain}, {"offset", &offset}, {"step", &holdStep}, {"droop", &droop}})
            *dst = p[k].asDouble();
        return tauOff > 0 && tauOffD > 0 && gain != 0;
    }
    void reset(const double* in, const double*, double* out) noexcept override { c = in[0], g0 = in[1], out[0] = in[0]; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const bool on = !hold && knob[1] > 0.5;
        const double ohms = on ? rheostat(knob[0], [](double k) { return detail::logRheostat(k, 5e6); }) : -1.;
        if (in[1] > 0 && in[0] >= c) {
            c = in[0] + (c - in[0]) * up(ohms, [&](double r) { return std::exp(-1. / ((r >= 0. ? cu * (r + r0) : tauOff) * fs)); });
        } else if (in[1] > 0) {
            c = std::max(in[0], vd + (c - vd) * down(ohms, [&](double r) { return std::exp(-1. / ((r >= 0. ? cdn * (r + r0d) : tauOffD) * fs)); }));
        } else {
            if (g0 > 0) c += holdStep;
            c += droop / fs;
        }
        g0 = in[1];
        out[0] = gain * c + offset;
    }

private:
    bool hold;
    double fs = 48000., cu = 0., r0 = 0., tauOff = 0., cdn = 0., r0d = 0., vd = 0., tauOffD = 0., gain = 1., offset = 0., holdStep = 0., droop = 0.;
    double c = 0., g0 = 0.;
    Held rheostat, up, down;
};

/// Millman sum of four sources through their VOLUME pots and mix resistors, and a fifth without a pot, into the filter input, then the odd curve.
class Mixer final : public Module {
public:
    static constexpr double kPot = 25e3;
    static constexpr size_t kPots = 4, kSources = 5;
    std::vector<std::string> inputs() const override { return {"in1", "in2", "in3", "in4", "in5"}; }
    std::vector<std::string> knobs() const override { return {"vol1", "vol2", "vol3", "vol4", "on1", "on2", "on3", "on4", "on5"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double) override {
        const auto& p = block["params"];
        rs = detail::vec(p["rs"]), rm = detail::vec(p["rm"]);
        rload = p["rload"].asDouble(), vk = p["vk"].asDouble(), a = p["a"].asDouble(2.);
        return rs.size() <= kSources && rm.size() == rs.size() && rload > 0;
    }
    void setKnobs(const double* knob) noexcept override {
        den = 1. / rload;
        for (size_t i = 0; i < rs.size(); ++i) {
            const double p = std::clamp(i < kPots ? knob[i] : 1., 1e-6, 1. - 1e-6);
            const double ra = rs[i] + kPot * (1 - p);
            rb[i] = kPot * p, total[i] = ra + rb[i];
            rth[i] = ra * rb[i] / total[i] + rm[i];
            den += knob[kPots + i] / rth[i];
        }
    }
    void reset(const double* in, const double* knob, double* out) noexcept override { step(in, knob, out); }

    void step(const double* in, const double* knob, double* out) noexcept override {
        double num = 0.;
        for (size_t i = 0; i < rs.size(); ++i)
            if (knob[kPots + i] != 0.)
                num += knob[kPots + i] * in[i] * rb[i] / total[i] / rth[i];
        const double x = num / den;
        out[0] = vk <= 0 ? x : x / std::pow(1 + std::pow(std::abs(x / vk), a), 1 / a);
    }

private:
    std::vector<double> rs, rm;
    double rload = 1., vk = 0., a = 2., den = 1.;
    double rb[kSources]{}, total[kSources]{}, rth[kSources]{};
};

/// The external input: its volume pot into the preamp's coupling cap, the gain, the hard rails, the output's coupling cap.
/// One sample late, for the polyBLAMP that keeps the rails' corners from aliasing.
class Preamp final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in"}; }
    std::vector<std::string> knobs() const override { return {"volume", "on"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        for (auto [k, dst] : {std::pair{"pot", &pot}, {"rin", &rin}, {"cin", &cin}, {"gain", &gain}, {"lo", &lo}, {"hi", &hi}, {"taper_mid", &mid}})
            *dst = p[k].asDouble();
        fs = sampleRate, keepOut = std::exp(-1. / (p["out_tau_s"].asDouble() * fs));
        return pot > 0. && rin > 0. && cin > 0. && lo < 0. && hi > 0. && keepOut < 1.;
    }
    void setKnobs(const double* knob) noexcept override {
        const double low = detail::logRheostat(knob[0], pot, mid), source = low * (pot - low) / pot;
        level = gain * low / pot * rin / (source + rin);
        keepIn = std::exp(-1. / (cin * (source + rin) * fs));
    }
    void reset(const double*, const double*, double* out) noexcept override { dcIn = dcOut = last = held = out[0] = 0.; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        if (knob[1] == 0.) {
            dcIn = dcOut = last = held = out[0] = 0.;
            return;
        }
        dcIn = in[0] + (dcIn - in[0]) * keepIn;
        const double x = level * (in[0] - dcIn);
        double y = std::clamp(x, lo, hi);
        for (const double rail : {lo, hi})
            if ((last < rail) != (x < rail)) {
                const double bend = std::abs(x - last) * (rail == lo ? 1. : -1.) / 6., after = (x - rail) / (x - last), before = 1. - after;
                y += bend * before * before * before, held += bend * after * after * after;
            }
        last = x;
        dcOut = held + (dcOut - held) * keepOut;
        out[0] = held - dcOut;
        held = y;
    }

private:
    double pot = 0., rin = 0., cin = 0., gain = 0., lo = 0., hi = 0., mid = 0., fs = 48000., keepOut = 0.;
    double level = 0., keepIn = 0., dcIn = 0., dcOut = 0., last = 0., held = 0.;
};

/// The noise source contract's generator through one SOS cascade per output.
class Noise final : public Module {
public:
    std::vector<std::string> inputs() const override { return {}; }
    std::vector<std::string> knobs() const override { return {"on", "mix", "wheel", "to_osc", "to_filter"}; }
    std::vector<std::string> outputs() const override { return {"white", "pink", "red"}; }

    bool load(const wdf::json::Value& block, double) override {
        const auto& p = block["params"];
        sigma = p["sigma"].asDouble(), seed = static_cast<uint64_t>(p["seed"].asDouble(1.)), flat = p["flat"].asBool();
        for (int o = 0; o < 3; ++o) {
            sos[o].clear();
            for (const auto& row : p[outputs()[o]].arrVal) sos[o].push_back(detail::vec(row));
            for (const auto& s : sos[o])
                if (s.size() != 6) return false;
            z[o].assign(2 * sos[o].size(), 0.);
        }
        return sigma > 0;
    }

    /// Heard through the mixer's switch or the modulation path; a drum's noise names no knobs and always runs.
    void setKnobs(const double* knob) noexcept override {
        heard = knob[0] > 0. || (std::min(knob[1], knob[2]) > 1e-3 && knob[3] + knob[4] > 0.);
    }

    void reset(const double*, const double*, double* out) noexcept override {
        std::fill(out, out + 3, 0.);
        uint64_t x = seed + 0x9E3779B97F4A7C15ull;
        x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
        x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
        state = (x ^ (x >> 31)) ? (x ^ (x >> 31)) : 1;
        for (auto& v : z) std::fill(v.begin(), v.end(), 0.);
    }

    void step(const double*, const double*, double* out) noexcept override {
        if (!heard) {
            std::fill(out, out + 3, 0.);
            return;
        }
        // `flat` is the engine's own white source: evenly spread, the same rms
        const double u1 = uniform();
        const double x = flat ? sigma * std::sqrt(3.) * (2. * u1 - 1.) : sigma * std::sqrt(-2 * std::log(u1)) * std::cos(2 * M_PI * uniform());
        for (int o = 0; o < 3; ++o) {
            double y = x;
            for (size_t s = 0; s < sos[o].size(); ++s) {
                const auto& c = sos[o][s];
                double* zz = &z[o][2 * s];
                const double v = c[0] * y + zz[0];
                zz[0] = c[1] * y - c[4] * v + zz[1];
                zz[1] = c[2] * y - c[5] * v;
                y = v;
            }
            out[o] = y;
        }
    }

private:
    double uniform() noexcept {
        state ^= state >> 12;
        state ^= state << 25;
        state ^= state >> 27;
        return (static_cast<double>((state * 0x2545F4914F6CDD1Dull) >> 11) + 0.5) / 9007199254740992.;
    }
    std::vector<std::vector<double>> sos[3];
    std::vector<double> z[3];
    double sigma = 0.;
    bool flat = false, heard = true;
    uint64_t seed = 1, state = 1;
};

/// Integrator + Schmitt LFO: phase core on the RATE table, square steps and triangle corners band-limited (Blep); `sine` is
/// the triangle through an OTA's tanh.
class Lfo final : public Module {
public:
    std::vector<std::string> inputs() const override { return {}; }
    std::vector<std::string> knobs() const override { return {"rate"}; }
    std::vector<std::string> outputs() const override { return {"tri", "square", "sine"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        fs = sampleRate;
        rateK = detail::vec(p["rate_k"]), log2Period = detail::vec(p["log2_period"]);
        c = p["c"].asDouble(), hi = p["hi"].asDouble(), lo = p["lo"].asDouble(), thi = p["thi"].asDouble(), tlo = p["tlo"].asDouble();
        sine = p["sine"].asDouble(), drive = p["sine_drive"].asDouble();
        if (!blep.load(block["tables"]["blep"]) || rateK.size() < 2 || rateK.size() != log2Period.size() || c <= 0 || c >= 1) return false;
        ring.assign(2 * static_cast<size_t>(blep.taps), 0.);
        return true;
    }
    void reset(const double*, const double*, double* out) noexcept override {
        phase = 0., pos = 0, std::fill(ring.begin(), ring.end(), 0.), out[0] = out[1] = out[2] = 0.;
    }

    void step(const double*, const double* knob, double* out) noexcept override {
        const double inc = speed(knob[0], [&](double k) { return std::exp2(-table(rateK, log2Period, k)) / fs; });
        const double s1 = (tlo - thi) / c, s2 = (thi - tlo) / (1 - c);
        const int T = blep.taps;
        double* rt = ring.data();
        double* rq = rt + T;
        double p = phase + inc;
        if (phase < c && p >= c) {
            const double d = (c - phase) / inc;
            blep.add(rt, pos, d, 0., (s2 - s1) * inc);
            blep.add(rq, pos, d, lo - hi, 0.);
        }
        if (p >= 1.) {
            const double d = (1. - phase) / inc;
            blep.add(rt, pos, d, 0., (s1 - s2) * inc);
            blep.add(rq, pos, d, hi - lo, 0.);
            p -= 1.;
        }
        phase = p;
        double pd = p - blep.delay * inc;
        pd -= std::floor(pd);
        out[0] = (pd < c ? thi + s1 * pd : tlo + s2 * (pd - c)) + rt[pos];
        out[1] = (pd < c ? hi : lo) + rq[pos];
        out[2] = sine * std::tanh(drive * out[0]);
        rt[pos] = rq[pos] = 0.;
        pos = (pos + 1) % T;
    }

private:
    Blep blep;
    std::vector<double> rateK, log2Period, ring;
    Held speed;
    double fs = 48000., c = 0.5, hi = 0., lo = 0., thi = 0., tlo = 0., sine = 0., drive = 0., phase = 0.;
    int pos = 0;
};

/// Static diode-ring map out = F(x, y): bilinear table on a square grid.
class RingMod final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"x", "y"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double) override {
        const auto& p = block["params"];
        grid = detail::vec(p["grid"]), tab = detail::vec(p["table"]);
        return grid.size() >= 2 && tab.size() == grid.size() * grid.size();
    }
    void reset(const double* in, const double* knob, double* out) noexcept override { step(in, knob, out); }

    void step(const double* in, const double*, double* out) noexcept override {
        const auto n = static_cast<int>(grid.size());
        const double h = grid[1] - grid[0];
        const double ix = std::clamp((in[0] - grid[0]) / h, 0., n - 1.000001), iy = std::clamp((in[1] - grid[0]) / h, 0., n - 1.000001);
        const int i = static_cast<int>(ix), j = static_cast<int>(iy);
        const double wx = ix - i, wy = iy - j;
        auto at = [&](int a, int b) { return tab[static_cast<size_t>(a * n + b)]; };
        out[0] = at(i, j) * (1 - wx) * (1 - wy) + at(i + 1, j) * wx * (1 - wy) + at(i, j + 1) * (1 - wx) * wy + at(i + 1, j + 1) * wx * wy;
    }

private:
    std::vector<double> grid, tab;
};

} // namespace livewdf::voicelite
