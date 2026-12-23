#pragma once

// Oscillator module Lites: the player side of `wave-shapers`.
// Per sample: phase core on the fitted pitch law, naive waveforms evaluated DELAY samples late, and the minBLEP / minBLAMP
// residuals of each reset and width edge scattered into a TAPS-long ring at their fractional times.

#include "VoiceLite.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace livewdf::voicelite {

/// Minimum-phase step and ramp tables shipped in the profile, with the lag the naive waveform is delayed by.
struct Blep {
    std::vector<double> step, ramp;
    int taps = 0, over = 0;
    double delay = 0.;

    /// Without tables: a Blackman-windowed sinc's step and ramp, flat to about 15 kHz at 48 kHz.
    void design() {
        taps = 16, over = 64, delay = 8.;
        const int size = taps * over;
        step.assign(static_cast<size_t>(size), 0.), ramp = step;
        double last = 0.;
        for (int i = 1; i < size; ++i) {
            const double x = M_PI * (static_cast<double>(i) / over - delay), w = 2. * M_PI * i / size;
            const double pulse = (std::abs(x) < 1e-9 ? 1. : std::sin(x) / x) * (.42 - .5 * std::cos(w) + .08 * std::cos(2. * w));
            step[static_cast<size_t>(i)] = step[static_cast<size_t>(i - 1)] + .5 * (pulse + std::exchange(last, pulse)) / over;
        }
        for (int i = 1; i < size; ++i)
            ramp[static_cast<size_t>(i)] = ramp[static_cast<size_t>(i - 1)] + .5 * (step[static_cast<size_t>(i)] + step[static_cast<size_t>(i - 1)]) / (over * step.back());
        const double total = step.back();
        for (auto& v : step) v /= total;
    }

    bool load(const wdf::json::Value& p) {
        taps = static_cast<int>(p["taps"].asDouble());
        over = static_cast<int>(p["over"].asDouble());
        delay = p["delay"].asDouble();
        for (auto [key, dst] : {std::pair{"step", &step}, std::pair{"ramp", &ramp}})
            for (const auto& v : p[key].arrVal) dst->push_back(v.asDouble());
        return taps > 0 && over > 0 && step.size() == static_cast<size_t>(taps * over) && ramp.size() == step.size();
    }
    double look(const std::vector<double>& t, double tau) const noexcept {
        const double x = std::clamp(tau * over, 0., static_cast<double>(t.size()) - 1.000001);
        const auto i = static_cast<size_t>(x);
        const double w = x - static_cast<double>(i);
        return t[i] * (1 - w) + t[std::min(i + 1, t.size() - 1)] * w;
    }
    /// Adds an event at fraction d after the previous sample (jump h, slope change m per sample) to ring[pos..].
    void add(double* ring, int pos, double d, double h, double m) const noexcept {
        for (int k = 0; k < taps; ++k) {
            const double tau = k + 1 - d;
            ring[(pos + k) % taps] += h * (look(step, tau) - (tau >= delay ? 1. : 0.)) + m * (look(ramp, tau) - std::max(tau - delay, 0.));
        }
    }
};

class WaveShapers final : public Module {
public:
    static constexpr int kBins = 512;
    std::vector<std::string> inputs() const override { return {"pitch", "width"}; }
    std::vector<std::string> knobs() const override { return {"range"}; }
    std::vector<std::string> outputs() const override { return {"saw", "tri", "pulse", "shark"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        fs = sampleRate;
        auto vec = [&](const char* k) {
            std::vector<double> v;
            for (const auto& x : p[k].arrVal) v.push_back(x.asDouble());
            return v;
        };
        lawV = vec("law_v"), lawL = vec("law_l2f"), grid = vec("grid");
        for (auto [k, dst] : {std::pair{"saw_j", &sawJ}, {"saw_k", &sawK}, {"tri_j", &triJ}, {"tri_k", &triK}, {"pul_hi", &hi},
                              {"pul_lo", &lo}, {"pw0", &pw0}, {"pw1", &pw1}})
            *dst = vec(k);
        for (auto [k, dst] : {std::pair{"saw_u", &sawU}, std::pair{"tri_u", &triU}}) {
            dst->clear();
            for (const auto& row : p[k].arrVal)
                for (const auto& x : row.arrVal) dst->push_back(x.asDouble());
        }
        sharkTri = p["shark_tri"].asDouble(), sharkSaw = p["shark_saw"].asDouble();
        if (!blep.load(block["tables"]["blep"]) || lawV.size() < 2 || grid.size() < 2 || sawU.size() != grid.size() * kBins || triU.size() != sawU.size())
            return false;
        ring.assign(3 * static_cast<size_t>(blep.taps), 0.);
        ev.reserve(1);
        gridIndex.resize(grid.size());
        for (size_t i = 0; i < grid.size(); ++i) gridIndex[i] = static_cast<double>(i);
        return true;
    }

    void reset(const double*, const double*, double* out) noexcept override {
        std::fill(out, out + 4, 0.);
        phase = 0., pos = 0, prevW = -1.;
        std::fill(ring.begin(), ring.end(), 0.);
        ev.clear();
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        static constexpr double kRanges[] = {-6.3, -2., -1., 0., 1., 2.};
        const double vt = in[0] + kRanges[std::clamp(static_cast<int>(std::lround(knob[0] * 5)), 0, 5)];
        if (vt != shape.vt)
            shape = shapeAt(vt);
        const auto [last, inc, row, w0, w1, sj, sk, tj, tk, h, l] = shape;
        const double w = std::clamp(w0 + w1 * in[1], 0.02, 0.98);
        const int T = blep.taps;
        double* rs = ring.data();
        double* rt = rs + T;
        double* rp = rt + T;
        const double a = phase - (prevW < 0 ? w : prevW);
        double p = phase + inc;
        if (p >= 1.) {
            const double d = (1. - phase) / inc;
            blep.add(rs, pos, d, sj, 0.);
            blep.add(rt, pos, d, tj, tk * inc);
            blep.add(rp, pos, d, h - l, 0.);
            ev.push_back({d, sj, 0.});
        }
        const double b = p - w;
        if (std::floor(b) > std::floor(a)) blep.add(rp, pos, std::clamp((std::floor(b) - a) / (b - a), 1e-9, 1.), l - h, 0.);
        prevW = w;
        double pd = p - blep.delay * inc;
        pd -= std::floor(pd);
        if (p >= 1.) p -= 1.;
        phase = p;
        const double saw = sj * (0.5 - pd) - sk / 2 * (pd * pd - pd + 1. / 6) + res(sawU, row, pd) + rs[pos];
        const double tri = tj * (0.5 - pd) - tk / 2 * (pd * pd - pd + 1. / 6) + res(triU, row, pd) + rt[pos];
        out[0] = saw, out[1] = tri, out[2] = (pd < w ? h : l) + rp[pos], out[3] = sharkTri * tri + sharkSaw * saw;
        rs[pos] = rt[pos] = rp[pos] = 0.;
        pos = (pos + 1) % T;
    }

    std::vector<Event>* events() noexcept override { return &ev; }

private:
    /// What the tables give at a pitch voltage, looked up again only when it moves; `row` is the residuals' fractional row.
    struct Shape { double vt = NAN, inc = 0., row = 0., w0 = 0., w1 = 0., sj = 0., sk = 0., tj = 0., tk = 0., h = 0., l = 0.; };
    Shape shapeAt(double vt) const noexcept {
        const auto at = [&](const std::vector<double>& values) { return table(grid, values, vt); };
        return {vt, std::exp2(table(lawV, lawL, vt)) / fs, at(gridIndex), at(pw0), at(pw1), at(sawJ), at(sawK), at(triJ), at(triK), at(hi), at(lo)};
    }

    double res(const std::vector<double>& tab, double x, double ph) const noexcept {
        const int gi = std::clamp(static_cast<int>(std::floor(x)), 0, static_cast<int>(grid.size()) - 2);
        const double gw = std::clamp(x - gi, 0., 1.);
        const double q = ph * kBins - 0.5;
        const int pi = static_cast<int>(std::floor(q));
        const double pw = q - pi;
        const int i0 = (pi % kBins + kBins) % kBins, i1 = (i0 + 1) % kBins;
        auto at = [&](int g) { return tab[g * kBins + i0] * (1 - pw) + tab[g * kBins + i1] * pw; };
        return at(gi) * (1 - gw) + at(gi + 1) * gw;
    }

    Blep blep;
    std::vector<double> lawV, lawL, grid, gridIndex, sawJ, sawK, triJ, triK, hi, lo, pw0, pw1, sawU, triU, ring;
    std::vector<Event> ev;
    Shape shape;
    double fs = 48000., sharkTri = 0., sharkSaw = 0., phase = 0., prevW = -1.;
    int pos = 0;
};

} // namespace livewdf::voicelite
