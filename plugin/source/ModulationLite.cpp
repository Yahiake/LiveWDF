#include "ModulationLite.h"

#include "format/Json.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace livewdf {
namespace {

std::vector<double> numbers(const wdf::json::Value& list) {
    std::vector<double> out;
    for (const auto& value : list.arrVal)
        out.push_back(value.asDouble());
    return out;
}

} // namespace

double ModulationLite::Biquad::process(double x) noexcept {
    const double y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
}

bool ModulationLite::load(const std::string& json, double rate) {
    wdf::json::Value parsed;
    std::string error;
    if (!wdf::json::Value::parse(json, parsed, error))
        return false;
    if (parsed["kind"].asString() != "modulation-lite")
        return false;
    ModulationLite next;
    for (const auto& part : parsed["lfo"]["parts"].arrVal)
        next.lfoParts.push_back(part.asString());
    next.lfoOutput = parsed["lfo"]["output"].asString();
    next.colorSwitch = parsed["lfo"]["color"].asString();
    next.lo_ = parsed["control"]["lo"].asDouble();
    next.hi_ = parsed["control"]["hi"].asDouble();
    next.knots_ = numbers(parsed["control"]["knots_log2_hz"]);
    next.attackSeconds_ = parsed["control"]["attack_s"].asDouble();
    next.releaseSeconds_ = parsed["control"]["release_s"].asDouble();
    next.lagGamma_ = parsed["control"]["lag_gamma"].asDouble(1.);
    next.offsets_ = numbers(parsed["stages"]["offset_log2"]);
    next.nyquist_ = numbers(parsed["stages"]["nyquist_gain"]);
    next.signalK_ = numbers(parsed["stages"]["signal_k"]);
    next.signalQ_ = numbers(parsed["stages"]["signal_q"]);
    next.signalK_.resize(next.offsets_.size());
    next.signalQ_.resize(next.offsets_.size());
    const auto& loop = parsed["loop"];
    next.tap_ = loop["tap"].asInt();
    const auto pair = [](const wdf::json::Value& list) { return std::array{list[0].asDouble(), list[list.arrVal.size() - 1].asDouble()}; };
    next.g_ = pair(loop["g"]);
    next.inputGain_ = pair(loop["input_gain"]);
    next.thumpGain_ = pair(parsed["thump"]["gain"]);
    next.highPassHz_ = loop["highpass_hz_gain"][0].asDouble();
    next.highPassGain_ = loop["highpass_hz_gain"][1].asDouble();
    // a switch only in the audio path (a vibe's Vibrato/Chorus) changes the dry blend: one value per throw
    const auto& dry = parsed["dry"];
    next.dry_ = dry.isArray() ? pair(dry) : std::array{dry.asDouble(), dry.asDouble()};
    const auto biquad = [](const wdf::json::Value& list) {
        return Biquad{list[0].asDouble(), list[1].asDouble(), list[2].asDouble(), list[3].asDouble(), list[4].asDouble()};
    };
    next.outKnob_ = parsed["out_knob"]["part"].asString();
    next.outCurve_ = numbers(parsed["out_knob"]["curve"]);
    next.outDefault_ = parsed["out_knob"]["default"].asDouble(.5);
    next.in_ = biquad(parsed["in_biquad"]);
    next.out_ = biquad(parsed["out_biquad"]);
    for (size_t i = 0; i < next.thump_.size(); ++i)
        next.thump_[i] = biquad(parsed["thump"]["biquads"][i]);
    if (rate != fittedRate)
        for (auto* section : {&next.in_, &next.out_, &next.thump_[0], &next.thump_[1], &next.thump_[2]})
            moveBiquad(*section, rate);
    if (next.lfoParts.empty() || next.hi_ <= next.lo_ || next.knots_.size() < 2 || next.offsets_.empty()
        || next.nyquist_.size() != next.offsets_.size() || (!next.outKnob_.empty() && next.outCurve_.size() < 2) || next.tap_ < 1 || next.tap_ > static_cast<int>(next.offsets_.size()))
        return false;
    *this = std::move(next);
    return true;
}

void ModulationLite::bindKnob(const std::string& part, const std::atomic<float>* position) {
    if (!outKnob_.empty() && part == outKnob_)
        outPosition_ = position;
}

// Every stage's all-pass coefficient over the control, so a sample costs a table blend instead of exp2 and tan.
void ModulationLite::prepare(double sampleRate) {
    const auto stages = offsets_.size();
    table_.assign(stages * tableSize, 0.);
    tableSlope_.assign(stages * tableSize, 0.);
    for (int t = 0; t < tableSize; ++t) {
        const double q = static_cast<double>(t) / (tableSize - 1) * static_cast<double>(knots_.size() - 1);
        const auto i = std::min(static_cast<size_t>(q), knots_.size() - 2);
        const double log2Hz = knots_[i] + (knots_[i + 1] - knots_[i]) * (q - static_cast<double>(i));
        for (size_t j = 0; j < stages; ++j) {
            const double hz = std::clamp(std::exp2(log2Hz + offsets_[j]), 5., 20000.);
            const double w = std::tan(std::numbers::pi * hz / sampleRate);
            table_[j * tableSize + static_cast<size_t>(t)] = (w - 1.) / (w + 1.);
            tableSlope_[j * tableSize + static_cast<size_t>(t)] =
                hz > 5. && hz < 20000. ? 2. / ((w + 1.) * (w + 1.)) * std::numbers::pi / sampleRate * (1. + w * w) * hz * std::numbers::ln2 : 0.;
        }
    }
    const auto keep = [&](double seconds) { return seconds > 0. ? std::exp(-1. / (seconds * sampleRate)) : 0.; };
    attackKeep_ = keep(attackSeconds_);
    releaseKeep_ = keep(releaseSeconds_);
    const double pole = std::exp(-2. * std::numbers::pi * highPassHz_ / sampleRate);
    d_.assign(stages + 1, highPassGain_);
    f_.assign(stages + 1, -highPassGain_ * (1. - pole));
    h_.assign(stages + 1, pole);
    s_.assign(stages + 1, 0.);
    m_.assign(stages + 1, 0.);
    reset();
}

void ModulationLite::reset() noexcept {
    std::fill(s_.begin(), s_.end(), 0.);
    std::fill(m_.begin(), m_.end(), 0.);
    light_ = 0.;
    for (auto* biquad : {&in_, &out_, &thump_[0], &thump_[1], &thump_[2]})
        biquad->z1 = biquad->z2 = 0.;
}

double ModulationLite::lag(double control) noexcept {
    if (attackKeep_ <= 0. && releaseKeep_ <= 0.)
        return (control - lo_) / (hi_ - lo_);
    // a photocell's conductance follows its lamp's light, the sense volts to the gamma, rising with attack and falling with release
    const double light = std::pow(std::max(control, 0.), lagGamma_);
    light_ = light + (light > light_ ? attackKeep_ : releaseKeep_) * (light_ - light);
    return (std::pow(light_, 1. / lagGamma_) - lo_) / (hi_ - lo_);
}

// the stage's JFET also follows its own node (in + out) / 2, last sample's so the loop solve stays explicit
ModulationLite::Sweep ModulationLite::sweep(size_t stage, double c, double m) const noexcept {
    const double p = c + signalK_[stage] * m + signalQ_[stage] * m * m, q = std::clamp(p, 0., 1.) * (tableSize - 1);
    const int i = std::min(static_cast<int>(q), tableSize - 2);
    const double r = q - i;
    const double* row = &table_[stage * tableSize + static_cast<size_t>(i)];
    return {row[0] + (row[1] - row[0]) * r, r, p > 0. && p < 1. ? (row[1] - row[0]) * (tableSize - 1) : 0., stage * tableSize + static_cast<size_t>(i)};
}

// tape per sample: x, c, lfo, lfo^2, in biquad out, three thump outs, out biquad in and out, then per stage its in, state and node
double ModulationLite::step(double x, double c, double control, int color) noexcept {
    const size_t width = 10 + 3 * d_.size();
    double* rec = nullptr;
    if (tape != nullptr) {
        tape->resize(tape->size() + width);
        rec = tape->data() + tape->size() - width;
    }
    for (size_t j = 1; j < d_.size(); ++j) {
        const double a = sweep(j - 1, c, m_[j]).a, nyquist = nyquist_[j - 1] * (1. - a);
        const double b0 = (1. + a + nyquist) / 2., b1 = (1. + a - nyquist) / 2.;
        if (rec != nullptr)
            rec[12 + 3 * j] = m_[j];
        d_[j] = b0;
        f_[j] = b1 - a * b0;
        h_[j] = -a;
    }
    const double e = in_.process(x), u = inputGain_[static_cast<size_t>(color)] * e, g = g_[static_cast<size_t>(color)];
    double gain = 1., held = 0.;
    for (size_t j = 0; j <= static_cast<size_t>(tap_); ++j) {
        gain *= d_[j];
        held = d_[j] * held + s_[j];
    }
    double v = u + g * (gain * u + held) / (1. - g * gain), dry = 0.;
    for (size_t j = 0; j < d_.size(); ++j) {
        if (rec != nullptr)
            rec[10 + 3 * j] = v, rec[11 + 3 * j] = s_[j];
        const double y = d_[j] * v + s_[j];
        s_[j] = f_[j] * v + h_[j] * s_[j];
        m_[j] = (v + y) / 2.;
        dry = j == 0 ? y : dry;
        v = y;
    }
    const double lfo = (control - (lo_ + hi_) / 2.) / (hi_ - lo_);
    const double t0 = thump_[0].process(lfo), t1 = thump_[1].process(lfo), t2 = thump_[2].process(lfo * lfo);
    const double w = v + dry_[static_cast<size_t>(color)] * dry + thumpGain_[static_cast<size_t>(color)] * (t0 + t1 + t2), y = out_.process(w);
    if (rec != nullptr)
        for (const double value : {x, c, lfo, lfo * lfo, e, t0, t1, t2, w, y})
            *rec++ = value;
    if (outCurve_.empty())
        return y;
    const double position = outPosition_ != nullptr ? outPosition_->load(std::memory_order_relaxed) : outDefault_;
    const double at = std::clamp(position, 0., 1.) * static_cast<double>(outCurve_.size() - 1);
    const auto i = std::min(static_cast<size_t>(at), outCurve_.size() - 2);
    return y * (outCurve_[i] + (outCurve_[i + 1] - outCurve_[i]) * (at - static_cast<double>(i)));
}

void ModulationLite::backward(const double* gy, std::vector<double>& gradient) const {
    const size_t stages = d_.size(), width = 10 + 3 * stages, n = tape->size() / width, last = stages - 1, k = knots_.size();
    const auto col = [&](size_t t, size_t c) { return (*tape)[t * width + c]; };
    double *gOffsets = gradient.data() + k, *gNyquist = gOffsets + last, *gK = gNyquist + last, *gQ = gK + last, *gScalar = gQ + last, *gBiquad = gScalar + 6;
    // a biquad over the piece (LiteFit.cpp biquadBackward): g holds dL/dy and gets dL/dx; x, y its tape columns
    const auto biquad = [&](const Biquad& b, size_t x, size_t y, std::vector<double>& g, double* gc) {
        double u1 = 0., u2 = 0.;
        for (size_t t = n; t-- > 0;) {
            const double u = g[t] - b.a1 * u1 - b.a2 * u2;
            g[t] = b.b0 * u + b.b1 * u1 + b.b2 * u2;
            gc[0] += u * col(t, x);
            if (t >= 1)
                gc[1] += u * col(t - 1, x), gc[3] -= u * col(t - 1, y);
            if (t >= 2)
                gc[2] += u * col(t - 2, x), gc[4] -= u * col(t - 2, y);
            u2 = u1;
            u1 = u;
        }
    };
    std::vector<double> g(gy, gy + n);
    if (!outCurve_.empty()) {
        const double position = outPosition_ != nullptr ? outPosition_->load(std::memory_order_relaxed) : outDefault_;
        const double at = std::clamp(position, 0., 1.) * static_cast<double>(outCurve_.size() - 1);
        const auto i = std::min(static_cast<size_t>(at), outCurve_.size() - 2);
        const double r = at - static_cast<double>(i), scale = outCurve_[i] + (outCurve_[i + 1] - outCurve_[i]) * r;
        double sum = 0.;
        for (size_t t = 0; t < n; ++t)
            sum += g[t] * col(t, 9), g[t] *= scale;
        gBiquad[25 + i] += sum * (1. - r);
        gBiquad[26 + i] += sum * r;
    }
    biquad(out_, 8, 9, g, gBiquad + 5);
    std::vector<double> thump(n);
    for (size_t t = 0; t < n; ++t) {
        gScalar[2] += g[t] * col(t, 13);
        gScalar[3] += g[t] * (col(t, 5) + col(t, 6) + col(t, 7));
        thump[t] = thumpGain_[0] * g[t];
    }
    for (size_t i = 0; i < 3; ++i) {
        auto each = thump;
        biquad(thump_[i], i == 2 ? 3 : 2, 5 + i, each, gBiquad + 10 + 5 * i);
    }
    // the stages back through time: lamS, lamM the adjoints of the next sample's states and nodes
    std::vector<double> lamS(stages), lamM(stages), d(d_), f(f_), h(h_), gd(stages), gf(stages), gh(stages), gs(stages), held(stages), table(table_.size());
    std::vector<Sweep> at(stages);
    const double u0 = inputGain_[0], loop = g_[0];
    const auto tap = static_cast<size_t>(tap_);
    for (size_t t = n; t-- > 0;) {
        for (size_t j = 1; j < stages; ++j) {
            at[j] = sweep(j - 1, col(t, 1), col(t, 12 + 3 * j));
            const double a = at[j].a, nyquist = nyquist_[j - 1] * (1. - a);
            d[j] = (1. + a + nyquist) / 2.;
            f[j] = (1. + a - nyquist) / 2. - a * d[j];
            h[j] = -a;
        }
        double gv = g[t];
        for (size_t j = stages; j-- > 0;) {
            const double v = col(t, 10 + 3 * j), gyj = gv + (j == 0 ? dry_[0] * g[t] : 0.) + lamM[j] / 2.;
            gd[j] = gyj * v;
            gf[j] = lamS[j] * v;
            gh[j] = lamS[j] * col(t, 11 + 3 * j);
            gs[j] = gyj + lamS[j] * h[j];
            gv = gyj * d[j] + lamS[j] * f[j] + lamM[j] / 2.;
        }
        // the loop solve v0 = u + g (gain u + held) / (1 - g gain), gain and held over stages 0..tap
        const double u = u0 * col(t, 4);
        double gain = 1., before = 1.;
        for (size_t j = 0; j <= tap; ++j)
            gain *= d[j], held[j] = d[j] * (j > 0 ? held[j - 1] : 0.) + col(t, 11 + 3 * j);
        const double den = 1. - loop * gain, gGain = gv * loop * (u + loop * held[tap]) / (den * den);
        gScalar[0] += gv * (gain * u + held[tap]) / (den * den);
        for (size_t j = 0; j <= tap; before *= d[j++]) {
            double after = 1.;
            for (size_t i = j + 1; i <= tap; ++i)
                after *= d[i];
            gd[j] += gGain * before * after;
        }
        double gHeld = gv * loop / den;
        for (size_t j = tap; j > 0; gHeld *= d[j--])
            gs[j] += gHeld, gd[j] += gHeld * held[j - 1];
        gs[0] += gHeld;
        const double gu = gv * (1. + loop * gain / den);
        gScalar[1] += gu * col(t, 4);
        g[t] = u0 * gu;
        for (size_t j = 1; j < stages; ++j) {
            const double a = at[j].a, nyquist = nyquist_[j - 1], m = col(t, 12 + 3 * j);
            const double ga = gd[j] * (1. - nyquist) / 2. + gf[j] * ((1. + nyquist) / 2. - d[j] - a * (1. - nyquist) / 2.) - gh[j];
            gNyquist[j - 1] += (1. - a) / 2. * (gd[j] - gf[j] * (1. + a));
            table[at[j].at] += ga * (1. - at[j].r);
            table[at[j].at + 1] += ga * at[j].r;
            const double gp = ga * at[j].slope;
            gK[j - 1] += gp * m;
            gQ[j - 1] += gp * m * m;
            lamM[j] = gp * (signalK_[j - 1] + 2. * signalQ_[j - 1] * m);
        }
        gScalar[4] += gf[0] * highPassGain_ + gh[0];
        gScalar[5] += gd[0] - gf[0] * (1. - h_[0]);
        lamS = gs;
    }
    biquad(in_, 0, 4, g, gBiquad);
    for (size_t j = 0; j < last; ++j)
        for (size_t i = 0; i < tableSize; ++i) {
            const double gl = table[j * tableSize + i] * tableSlope_[j * tableSize + i], q = static_cast<double>(i) / (tableSize - 1) * static_cast<double>(k - 1);
            const auto knot = std::min(static_cast<size_t>(q), k - 2);
            gOffsets[j] += gl;
            gradient[knot] += gl * (1. - (q - static_cast<double>(knot)));
            gradient[knot + 1] += gl * (q - static_cast<double>(knot));
        }
}

} // namespace livewdf
