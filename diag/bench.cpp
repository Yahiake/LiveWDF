#include "DynamicsLight.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <random>
#include <xmmintrin.h>
using namespace livewdf;
// NUDGE=1e-12 scales the input by 1 + that
// bench <lite.json> <in.f32> <out.f32> : every setting x level, both lanes (the right one 6 dB down), left lane written; ns per sample to stdout
int main(int, char** v) {
    _mm_setcsr(_mm_getcsr() | 0x8040);
    std::ifstream j(v[1]); std::string json(std::istreambuf_iterator<char>(j), {});
    std::ifstream f(v[2], std::ios::binary); std::vector<char> raw(std::istreambuf_iterator<char>(f), {});
    std::vector<float> in(reinterpret_cast<float*>(raw.data()), reinterpret_cast<float*>(raw.data() + raw.size()));
    if (const char* nudge = std::getenv("NUDGE")) for (auto& x : in) x = std::nextafter(x, x * (1.f + float(std::atof(nudge)) * 1e9f));
    std::ofstream out(v[3], std::ios::binary); double ns = 1e9, total = 0; int runs = 0;
    // steps: 1 kHz, 17 levels from -60 to +20 dBV a quarter second each, then -30, +10 for half a second and -30 dBV for a second
    std::vector<float> steps; std::ofstream shaped(std::string(v[3]) + ".steps", std::ios::binary);
    const auto tone = [&](double db, int n) { for (int i = 0; i < n; ++i) steps.push_back(float(std::pow(10., db / 20.) * std::sin(2. * std::numbers::pi * double(steps.size()) / 48.))); };
    for (int i = 0; i < 17; ++i) tone(-60 + 5 * i, 12000);
    tone(-30, 12000), tone(10, 24000), tone(-30, 48000);
    steps.resize(steps.size() / 128 * 128);
    for (int setting = 0; setting < 6; ++setting)
        for (double volts : {.1, 1., 10.}) {
            DynamicsLight l, r; if (!l.load(json) || !r.load(json)) return 1;
            l.prepare(48000); r.prepare(48000); std::mt19937 rng(setting);
            const size_t n = l.whole() ? l.controls.size() : 0;
            for (size_t c = 0; c < n; ++c) {
                const int t = l.controls[c].throws; double p = l.controls[c].defaultPosition;
                if (setting) { p = std::uniform_real_distribution<>(0, 1)(rng); if (t > 1) p = std::round(p * (t - 1)) / (t - 1); }
                l.setKnob(int(c), float(p)); r.setKnob(int(c), float(p));
            }
            std::vector<float> a(in), b(in); for (auto& x : a) x *= float(volts); for (auto& x : b) x *= float(volts / 2);
            if (l.whole() && volts == 1.) {
                auto one = steps; DynamicsLight c = l;
                for (size_t i = 0; i < one.size(); i += 128) c.processWhole(&one[i], 128);
                shaped.write(reinterpret_cast<char*>(one.data()), std::streamsize(one.size() * 4));
            }
            const auto t0 = std::chrono::steady_clock::now();
            for (size_t i = 0; i + 128 <= a.size(); i += 128)
                if (!l.whole()) { for (size_t k = i; k < i + 128; ++k) a[k] = float(l.process(a[k])), b[k] = float(r.process(b[k])); }
                else {
#ifdef STEP
                    l.processWhole(&a[i], 128, &r, &b[i], false);
#else
                    l.processWhole(&a[i], 128); r.processWhole(&b[i], 128);
#endif
                }
            const double took = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / double(a.size());
            ns = std::min(ns, took), total += took, ++runs;
            if (setting == 0 && volts == 1.) std::printf("default@1V %.0f ", took);
            out.write(reinterpret_cast<char*>(a.data()), std::streamsize(a.size() * 4));
        }
    std::printf("mean %.0f min %.0f ns/sample both channels\n", total / runs, ns);
}
