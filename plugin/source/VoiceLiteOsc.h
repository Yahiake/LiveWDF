#pragma once

// Oscillator module Lites: the player side of `wave-shapers`.
// Per sample: phase core tuned to exact octaves, naive waveforms evaluated DELAY samples late, and the minBLEP / minBLAMP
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
    /// Adds an event at fraction d after the previous sample (jump h, slope change m per sample) to ring[pos..].
    void add(double* ring, int pos, double d, double h, double m) const noexcept {
        const double last = static_cast<double>(step.size()) - 1.000001;
        for (int k = 0; k < taps; ++k) {
            const double tau = k + 1 - d, x = std::clamp(tau * over, 0., last);
            const auto i = static_cast<size_t>(x);
            const double w = x - static_cast<double>(i);
            const auto at = [&](const std::vector<double>& t) { return t[i] * (1 - w) + t[i + 1] * w; };
            double residual = h * (at(step) - (tau >= delay ? 1. : 0.));
            if (m != 0.)
                residual += m * (at(ramp) - std::max(tau - delay, 0.));
            ring[pos + k < taps ? pos + k : pos + k - taps] += residual;
        }
    }
};

class WaveShapers final : public Module {
public:
    static constexpr int kBins = 512;
    std::vector<std::string> inputs() const override { return {"pitch", "width", "self"}; }
    std::vector<std::string> knobs() const override { return {"range", "wave", "on", "mix", "wheel", "to_osc", "to_filter"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        fs = sampleRate;
        auto vec = [&](const char* k) {
            std::vector<double> v;
            for (const auto& x : p[k].arrVal) v.push_back(x.asDouble());
            return v;
        };
        grid = vec("grid");
        for (auto [k, dst] : {std::pair{"saw_j", &sawJ}, {"saw_k", &sawK}, {"tri_j", &triJ}, {"tri_k", &triK}, {"pul_hi", &hi},
                              {"pul_lo", &lo}, {"pw0", &pw0}, {"pw1", &pw1}})
            *dst = vec(k);
        for (auto [k, dst] : {std::pair{"saw_u", &sawU}, std::pair{"tri_u", &triU}}) {
            dst->clear();
            for (const auto& row : p[k].arrVal)
                for (const auto& x : row.arrVal) dst->push_back(x.asDouble());
        }
        for (const auto& row : p["select"].arrVal)
            for (const auto& x : row.arrVal) select.push_back(x.asDouble());
        modulates = p["modulates"].asBool(), rangeStep = p["range_step"].asDouble(1.), perSample = p["hz0"].asDouble() / fs;
        if (!blep.load(block["tables"]["blep"]) || !(perSample > 0.) || grid.size() < 2 || sawU.size() != grid.size() * kBins || triU.size() != sawU.size() || select.size() < 6 || select.size() % 3)
            return false;
        ring.assign(static_cast<size_t>(blep.taps), 0.), waveU.resize(sawU.size());
        gridIndex.resize(grid.size());
        for (size_t i = 0; i < grid.size(); ++i) gridIndex[i] = static_cast<double>(i);
        return true;
    }

    /// The selector's throw makes one wave of the core's, and an oscillator nobody hears only keeps its phase.
    void setKnobs(const double* knob) noexcept override {
        static constexpr double kRanges[] = {-6.3, -2., -1., 0., 1., 2.};
        range = kRanges[std::clamp(static_cast<int>(std::lround(knob[0] * 5)), 0, 5)] * rangeStep;
        const auto throws = static_cast<double>(select.size() / 3 - 1);
        const double* const to = &select[3 * static_cast<size_t>(std::lround(std::clamp(knob[1], 0., 1.) * throws))];
        if (to != wave) {
            wave = to, shape.vt = NAN;
            for (size_t i = 0; i < waveU.size(); ++i)
                waveU[i] = to[0] * sawU[i] + to[1] * triU[i];
        }
        audible = knob[2] > 0. || (modulates && std::min(1. - knob[3], knob[4]) > 1e-3 && knob[5] + knob[6] > 0.);
        if (!audible)
            core.width = -1., std::fill(ring.begin(), ring.end(), 0.);
    }

    void reset(const double*, const double*, double* out) noexcept override {
        out[0] = 0., core = {};
        std::fill(ring.begin(), ring.end(), 0.);
    }

    double cycles() const noexcept override { return audible ? shape.inc : 0.; }
    void skip(long long samples) noexcept override { core.phase += static_cast<double>(samples) * shape.inc, core.phase -= std::floor(core.phase); }

    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1, in + 2};
        block(each, out, 1);
    }

    void block(const double* const* in, double* out, int samples) noexcept {
        if (!audible)
            return skip(samples), void(std::fill_n(out, samples, 0.));
        auto z = core;
        auto s = shape;
        double* const r = ring.data();
        for (int n = 0; n < samples; ++n) {
            const double vt = in[0][n] + range + in[2][n] * z.last;
            if (vt != s.vt)
                s = shapeAt(vt);
            double p = z.phase + s.inc, pd = p - blep.delay * s.inc;
            pd -= pd >= 1. ? 1. : pd < 0. ? -1. : 0.;
            const double turn = p >= 1. ? (1. - z.phase) / s.inc : 0.;
            double y;
            if (wave[2] != 0.) {
                const double w = std::clamp(s.w0 + s.w1 * in[1][n], 0.02, 0.98), a = z.phase - (z.width < 0 ? w : z.width), b = p - w;
                if (p >= 1.) blep.add(r, z.pos, turn, s.h - s.l, 0.);
                if (std::floor(b) > std::floor(a)) blep.add(r, z.pos, std::clamp((std::floor(b) - a) / (b - a), 1e-9, 1.), s.l - s.h, 0.);
                z.width = w, y = pd < w ? s.h : s.l;
            } else {
                if (p >= 1.) blep.add(r, z.pos, turn, s.j, s.m * s.inc);
                y = s.j * (0.5 - pd) - s.k / 2 * (pd * pd - pd + 1. / 6) + res(s.row, pd);
            }
            z.phase = p >= 1. ? p - 1. : p;
            out[n] = z.last = y + std::exchange(r[z.pos], 0.);
            z.pos = z.pos + 1 < blep.taps ? z.pos + 1 : 0;
        }
        core = z, shape = s;
    }

private:
    /// What the tables give at a pitch voltage, looked up again only when it moves; `row` is the residuals' fractional row.
    struct Shape { double vt = NAN, inc = 0., row = 0., w0 = 0., w1 = 0., j = 0., k = 0., m = 0., h = 0., l = 0.; }; // m: the slope's jump
    Shape shapeAt(double vt) const noexcept {
        const auto at = [&](const std::vector<double>& values) { return table(grid, values, vt); };
        const double slope = wave[1] * at(triK);
        return {vt, std::min(std::exp2(vt / rangeStep) * perSample, .45), at(gridIndex), at(pw0), at(pw1), wave[0] * at(sawJ) + wave[1] * at(triJ), wave[0] * at(sawK) + slope, slope, wave[2] * at(hi), wave[2] * at(lo)};
    }

    double res(double x, double ph) const noexcept {
        const auto gi = static_cast<size_t>(std::min(x, static_cast<double>(grid.size()) - 2.));
        const double gw = x - static_cast<double>(gi), q = ph * kBins + kBins - 0.5;
        const auto pi = static_cast<size_t>(q);
        const double pw = q - static_cast<double>(pi);
        const double *const a = &waveU[gi * kBins], *const b = a + kBins;
        const size_t i0 = pi % kBins, i1 = (i0 + 1) % kBins;
        return (a[i0] * (1 - pw) + a[i1] * pw) * (1 - gw) + (b[i0] * (1 - pw) + b[i1] * pw) * gw;
    }

    Blep blep;
    std::vector<double> grid, gridIndex, sawJ, sawK, triJ, triK, hi, lo, pw0, pw1, sawU, triU, waveU, select, ring;
    Shape shape;
    double fs = 48000., perSample = 0., rangeStep = 1., range = 0.;
    const double* wave = nullptr; // how much of saw, triangle and pulse
    bool modulates = false, audible = true;
    struct Core { double phase = 0., width = -1., last = 0.; int pos = 0; }; // width: the pulse's a sample ago, -1 for none
    Core core;
};

} // namespace livewdf::voicelite
