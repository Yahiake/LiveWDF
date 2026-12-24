#pragma once

// The `ota4-fast` module Lite: ota4's four OTA stages and resonance OTA in
// single precision, up to four voices side by side. Each tanh is a gain at an
// argument carried on from the last two samples, so one pass does what takes
// ota4 two, and the numbers are tuned against Full in this arithmetic.

#include "VoiceLiteFilters.h"

namespace livewdf::voicelite {

namespace fast {
#ifdef __GNUC__
typedef float F4 __attribute__((vector_size(16)));
#endif

template <class T> inline LIVEWDF_INLINE T exp2(T x) noexcept {
  x = x < -20.f ? T{} - 20.f : x > 20.f ? T{} + 20.f : x;
  const auto parts = [&](auto whole) {
    T f;
    if constexpr (std::is_same_v<T, float>)
      f = x - static_cast<float>(whole);
#ifdef __GNUC__
    else
      f = x - __builtin_convertvector(whole, T);
#endif
    const T series =
        1.f + f * (.693147181f +
                   f * (.240226507f +
                        f * (.0555041087f +
                             f * (.00961812911f +
                                  f * (.00133335581f + f * .000154035304f)))));
    return series * std::bit_cast<T>((whole + 127) << 23);
  };
  if constexpr (std::is_same_v<T, float>)
    return parts(static_cast<int>(x + 20.5f) - 20);
#ifdef __GNUC__
  else {
    typedef int Whole __attribute__((vector_size(sizeof(T))));
    return parts(__builtin_convertvector(x + 20.5f, Whole) - 20);
  }
#endif
}

/// tan(x) up to 1.42.
template <class T> inline LIVEWDF_INLINE T tan(T x) noexcept {
  const T y = x * x;
  return x * (10395.f - y * (1260.f - y * 21.f)) /
         (10395.f - y * (4725.f - y * (210.f - y)));
}

/// What the knobs and the tuning set, one lane per voice.
template <class T> struct Law {
  T hz, gr, ga, gb, kr, kg, limit, vs, kVs, c1, open, rail, lead, kLead;
};

template <class T> struct State {
  T s[4], d[4], was[4], y4, y4Was;
};

template <class T> struct Gain {
  T over, under;
};
template <class T> inline LIVEWDF_INLINE Gain<T> gain(T v) noexcept {
  const T q = v * v;
  return {q > 36.f
              ? T{} + 1.f
              : 34459425.f + q * (4729725.f + q * (135135.f + q * (990.f + q))),
          q > 36.f
              ? (v < 0.f ? -v : v)
              : 34459425.f + q * (16216200.f +
                                  q * (945945.f + q * (13860.f + q * 45.f)))};
}

/// One sample: `hz` is over the sample rate, times pi; `vs` and `kVs` are one
/// over the volts.
template <class T>
inline LIVEWDF_INLINE T step(const Law<T> &law, State<T> &z, T x,
                             T cv) noexcept {
  T g = law.hz * exp2(cv);
  g = tan(g > 1.41f ? T{} + 1.41f : g);
  const T most = g > 3.f ? T{} + 3.f : g;
  g = g * (law.gr + most * (law.ga + most * law.gb));
  const T from = z.y4 + law.kLead * (z.y4 - z.y4Was),
          size = from < 0.f ? -from : from;
  const auto held = gain(from * law.kVs);
  const T over = (law.kr + law.kg * most) * held.over;
  const auto clips = over * size > law.limit * held.under;
  const T k = (clips ? law.limit : over) / (clips ? size : held.under);
  T G[4], S[4], y[4];
  for (int i = 0; i < 4; ++i) {
    const auto at = gain((z.d[i] + law.lead * (z.d[i] - z.was[i])) * law.vs);
    const T n = g * at.over,
            share = 1.f / (at.under * law.open + (i ? n : n * law.c1));
    G[i] = n * share, S[i] = z.s[i] * at.under * share;
  }
  const T A = G[0] * G[1] * G[2] * G[3],
          B = ((S[0] * G[1] + S[1]) * G[2] + S[2]) * G[3] + S[3];
  y[3] = (A * x + B) / (1.f + k * A);
  const T u = x - k * y[3];
  y[0] = G[0] * u + S[0], y[1] = G[1] * y[0] + S[1], y[2] = G[2] * y[1] + S[2];
  std::copy(z.d, z.d + 4, z.was);
  z.d[0] = u - law.c1 * y[0];
  for (int i = 1; i < 4; ++i)
    z.d[i] = y[i - 1] - y[i];
  for (int i = 0; i < 4; ++i)
    z.s[i] = 2.f * (y[i] > law.rail    ? law.rail
                    : y[i] < -law.rail ? -law.rail
                                       : y[i]) -
             z.s[i];
  z.y4Was = z.y4, z.y4 = y[3];
  return y[3];
}

/// The module's numbers, and the law they make of a resonance knob.
struct Numbers {
  double hz = 0., vs = 1., kVs = 1., limit = 1., c1 = 1., leak = 0., rail = 1e9,
         lead = 1., kLead = 0., gin = 1., gout = 1.;
  std::vector<double> resKnots, k, gMap,
      kMap; // corrections: g by g, g^2, r and r g; k by r, r^2 and g, with r
            // the share of the full feedback

  bool load(const wdf::json::Value &p) {
    using filters::read;
    return read(p["hz"], hz) && read(p["vs"], vs) && read(p["k_vs"], kVs) &&
           read(p["k_limit"], limit) && read(p["c1"], c1) &&
           read(p["leak_s"], leak) && read(p["rail"], rail) &&
           read(p["lead"], lead) && read(p["k_lead"], kLead) &&
           read(p["gin"], gin) && read(p["gout"], gout) &&
           read(p["resKnots"], resKnots, 11) && read(p["k"], k, 11) &&
           read(p["g_map"], gMap, 4) && read(p["k_map"], kMap, 3);
  }
  Law<float> law(double knob, double fs) const noexcept {
    const double k0 = table(resKnots, k, knob), r = k0 / k.back();
    const auto f = [](double v) { return static_cast<float>(v); };
    return {f(std::numbers::pi * hz / fs),
            f(1. + gMap[2] * r),
            f(gMap[0] + gMap[3] * r),
            f(gMap[1]),
            f(k0 * (1. + r * (kMap[0] + r * kMap[1]))),
            f(k0 * kMap[2]),
            f(limit),
            f(1. / vs),
            f(1. / kVs),
            f(c1),
            f(1. + .5 / (leak * fs)),
            f(rail),
            f(lead),
            f(kLead)};
  }
};
} // namespace fast

class Ota4Fast final : public Module {
public:
  std::vector<std::string> inputs() const override { return {"in", "cv"}; }
  std::vector<std::string> knobs() const override { return {"resonance"}; }
  std::vector<std::string> outputs() const override { return {"out"}; }

  bool load(const wdf::json::Value &block, double sampleRate) override {
    fs_ = sampleRate;
    return numbers_.load(block["params"]);
  }
  void setKnobs(const double *knob) noexcept override {
    law_ = numbers_.law(knob[0], fs_);
  }
  void reset(const double *, const double *, double *out) noexcept override {
    state_ = {}, out[0] = 0.;
  }
  void step(const double *in, const double *, double *out) noexcept override {
    out[0] = numbers_.gout *
             fast::step(law_, state_, drive(in[0]), static_cast<float>(in[1]));
  }

#ifdef __GNUC__
  /// Up to four voices over a run, a null module where there is none.
  static void four(Module *const *modules, const double *const *const *in,
                   double *const *out, int samples) noexcept {
    using fast::F4;
    fast::Law<F4> law{};
    fast::State<F4> state{};
    constexpr size_t laws = sizeof(fast::Law<float>) / sizeof(float),
                     states = sizeof(fast::State<float>) / sizeof(float);
    const auto each = [&](auto &&take) {
      for (int v = 0; v < 4; ++v)
        if (modules[v])
          take(*static_cast<Ota4Fast *>(modules[v]), v);
    };
    each([&](Ota4Fast &own, int v) {
      for (size_t i = 0; i < laws; ++i)
        reinterpret_cast<F4 *>(&law)[i][v] =
            reinterpret_cast<const float *>(&own.law_)[i];
      for (size_t i = 0; i < states; ++i)
        reinterpret_cast<F4 *>(&state)[i][v] =
            reinterpret_cast<const float *>(&own.state_)[i];
    });
    for (int n = 0; n < samples; ++n) {
      F4 x{}, cv{};
      each([&](Ota4Fast &own, int v) {
        x[v] = own.drive(in[v][0][n]), cv[v] = static_cast<float>(in[v][1][n]);
      });
      const F4 y = fast::step(law, state, x, cv);
      each([&](Ota4Fast &own, int v) { out[v][n] = own.numbers_.gout * y[v]; });
    }
    each([&](Ota4Fast &own, int v) {
      for (size_t i = 0; i < states; ++i)
        reinterpret_cast<float *>(&own.state_)[i] =
            reinterpret_cast<const F4 *>(&state)[i][v];
    });
  }
#endif

private:
  // the OTA's offset: from exact silence no loop would start to whistle
  float drive(double in) const noexcept {
    return static_cast<float>(numbers_.gin * in) + 1e-3f;
  }
  fast::Numbers numbers_;
  fast::Law<float> law_{};
  fast::State<float> state_{};
  double fs_ = 48000.;
};

} // namespace livewdf::voicelite
