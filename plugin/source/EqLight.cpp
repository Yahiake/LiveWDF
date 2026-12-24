#include <cstdlib>
#include "EqLight.h"

#include "format/Document.h"
#include "format/Json.h"
#include "wdf/Engine.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <functional>
#include <limits>
#include <numbers>
#include <set>
#include <span>

namespace livewdf {
namespace {

using Complex = std::complex<double>;
using Roots = std::vector<Complex>;

// The row-major n x n matrix in Hessenberg form (EISPACK elmhes), with an input column and an output row carried along.
void hessenberg(std::vector<double>& matrix, int n, std::vector<double>* in = nullptr, std::vector<double>* out = nullptr) {
    const auto a = [&](int i, int j) -> double& { return matrix[static_cast<size_t>(i * n + j)]; };
    for (int m = 1; m < n - 1; ++m) {
        double x = 0.;
        int pivot = m;
        for (int j = m; j < n; ++j)
            if (std::abs(a(j, m - 1)) > std::abs(x)) {
                x = a(j, m - 1);
                pivot = j;
            }
        if (pivot != m) {
            for (int j = m - 1; j < n; ++j) std::swap(a(pivot, j), a(m, j));
            for (int j = 0; j < n; ++j) std::swap(a(j, pivot), a(j, m));
            if (in) std::swap((*in)[static_cast<size_t>(pivot)], (*in)[static_cast<size_t>(m)]);
            if (out) std::swap((*out)[static_cast<size_t>(pivot)], (*out)[static_cast<size_t>(m)]);
        }
        if (std::abs(x) <= 0.)
            continue;
        for (int i = m + 1; i < n; ++i) {
            const double y = a(i, m - 1) / x;
            a(i, m - 1) = 0.;
            if (std::abs(y) <= 0.)
                continue;
            for (int j = m; j < n; ++j) a(i, j) -= y * a(m, j);
            for (int j = 0; j < n; ++j) a(j, m) += y * a(j, i);
            if (in) (*in)[static_cast<size_t>(i)] -= y * (*in)[static_cast<size_t>(m)];
            if (out) (*out)[static_cast<size_t>(m)] += y * (*out)[static_cast<size_t>(i)];
        }
    }
}

// Eigenvalues of the row-major n x n matrix: balance, reduce to Hessenberg form, then shifted QR
// (EISPACK balanc, elmhes and hqr, as in Numerical Recipes). Empty when QR does not converge.
Roots eigenvalues(std::vector<double> matrix, int n) {
    const auto a = [&](int i, int j) -> double& { return matrix[static_cast<size_t>(i * n + j)]; };
    for (bool balanced = false; !balanced;) {
        balanced = true;
        for (int i = 0; i < n; ++i) {
            double r = 0., c = 0.;
            for (int j = 0; j < n; ++j)
                if (j != i) {
                    c += std::abs(a(j, i));
                    r += std::abs(a(i, j));
                }
            if (c <= 0. || r <= 0.)
                continue;
            double g = r / 2., f = 1.;
            const double s = c + r;
            for (; c < g; c *= 4.) f *= 2.;
            for (g = r * 2.; c > g; c /= 4.) f /= 2.;
            if ((c + r) / f < .95 * s) {
                balanced = false;
                for (int j = 0; j < n; ++j) a(i, j) /= f;
                for (int j = 0; j < n; ++j) a(j, i) *= f;
            }
        }
    }
    hessenberg(matrix, n);

    Roots roots(static_cast<size_t>(n));
    const auto root = [&](int i) -> Complex& { return roots[static_cast<size_t>(i)]; };
    const auto sign = [](double magnitude, double of) { return of >= 0. ? std::abs(magnitude) : -std::abs(magnitude); };
    constexpr double eps = std::numeric_limits<double>::epsilon();
    double norm = 0., t = 0.;
    for (int i = 0; i < n; ++i)
        for (int j = std::max(i - 1, 0); j < n; ++j)
            norm += std::abs(a(i, j));
    for (int nn = n - 1; nn >= 0;) {
        int its = 0, l = 0;
        do {
            for (l = nn; l > 0; --l) {
                double s = std::abs(a(l - 1, l - 1)) + std::abs(a(l, l));
                if (s <= 0.) s = norm;
                if (std::abs(a(l, l - 1)) <= eps * s) {
                    a(l, l - 1) = 0.;
                    break;
                }
            }
            double x = a(nn, nn);
            if (l == nn) {
                root(nn--) = x + t;
                continue;
            }
            double y = a(nn - 1, nn - 1), w = a(nn, nn - 1) * a(nn - 1, nn);
            if (l == nn - 1) {
                const double p = .5 * (y - x), q = p * p + w;
                double z = std::sqrt(std::abs(q));
                x += t;
                if (q >= 0.) {
                    z = p + sign(z, p);
                    root(nn - 1) = root(nn) = x + z;
                    if (std::abs(z) > 0.) root(nn) = x - w / z;
                } else {
                    root(nn) = Complex(x + p, -z);
                    root(nn - 1) = std::conj(root(nn));
                }
                nn -= 2;
                continue;
            }
            if (its == 300)  // the Massive Passive needs more than the usual 30
                return {};
            if (its > 0 && its % 10 == 0) {
                t += x;
                for (int i = 0; i <= nn; ++i) a(i, i) -= x;
                const double s = std::abs(a(nn, nn - 1)) + std::abs(a(nn - 1, nn - 2));
                y = x = .75 * s;
                w = -.4375 * s * s;
            }
            ++its;
            int m = nn - 2;
            double p = 0., q = 0., r = 0., z = 0.;
            for (; m >= l; --m) {
                z = a(m, m);
                r = x - z;
                double s = y - z;
                p = (r * s - w) / a(m + 1, m) + a(m, m + 1);
                q = a(m + 1, m + 1) - z - r - s;
                r = a(m + 2, m + 1);
                s = std::abs(p) + std::abs(q) + std::abs(r);
                p /= s;
                q /= s;
                r /= s;
                if (m == l)
                    break;
                const double u = std::abs(a(m, m - 1)) * (std::abs(q) + std::abs(r));
                const double v = std::abs(p) * (std::abs(a(m - 1, m - 1)) + std::abs(z) + std::abs(a(m + 1, m + 1)));
                if (u <= eps * v)
                    break;
            }
            for (int i = m; i < nn - 1; ++i) {
                a(i + 2, i) = 0.;
                if (i != m) a(i + 2, i - 1) = 0.;
            }
            for (int k = m; k < nn; ++k) {
                if (k != m) {
                    p = a(k, k - 1);
                    q = a(k + 1, k - 1);
                    r = k + 1 != nn ? a(k + 2, k - 1) : 0.;
                    if ((x = std::abs(p) + std::abs(q) + std::abs(r)) > 0.) {
                        p /= x;
                        q /= x;
                        r /= x;
                    }
                }
                const double s = sign(std::sqrt(p * p + q * q + r * r), p);
                if (std::abs(s) <= 0.)
                    continue;
                if (k == m) {
                    if (l != m) a(k, k - 1) = -a(k, k - 1);
                } else {
                    a(k, k - 1) = -s * x;
                }
                p += s;
                x = p / s;
                y = q / s;
                z = r / s;
                q /= p;
                r /= p;
                for (int j = k; j <= nn; ++j) {
                    p = a(k, j) + q * a(k + 1, j);
                    if (k + 1 != nn) {
                        p += r * a(k + 2, j);
                        a(k + 2, j) -= p * z;
                    }
                    a(k + 1, j) -= p * y;
                    a(k, j) -= p * x;
                }
                for (int i = l; i <= std::min(nn, k + 3); ++i) {
                    p = x * a(i, k) + y * a(i, k + 1);
                    if (k + 1 != nn) {
                        p += z * a(i, k + 2);
                        a(i, k + 2) -= p * r;
                    }
                    a(i, k + 1) -= p * q;
                    a(i, k) -= p;
                }
            }
        } while (l + 1 < nn);
    }
    return roots;
}

// x = (zI - A)^-1 b by Gaussian elimination with partial pivoting.
std::vector<Complex> resolvent(const std::vector<double>& a, const std::vector<double>& b, size_t n, Complex z) {
    std::vector<Complex> m(n * (n + 1));
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < n; ++j)
            m[i * (n + 1) + j] = (i == j ? z : Complex{}) - a[i * n + j];
        m[i * (n + 1) + n] = b[i];
    }
    for (size_t k = 0; k < n; ++k) {
        size_t pivot = k;
        for (size_t i = k + 1; i < n; ++i)
            if (std::abs(m[i * (n + 1) + k]) > std::abs(m[pivot * (n + 1) + k])) pivot = i;
        for (size_t j = k; j <= n; ++j) std::swap(m[k * (n + 1) + j], m[pivot * (n + 1) + j]);
        for (size_t i = k + 1; i < n; ++i) {
            const Complex f = m[i * (n + 1) + k] / m[k * (n + 1) + k];
            for (size_t j = k; j <= n; ++j) m[i * (n + 1) + j] -= f * m[k * (n + 1) + j];
        }
    }
    std::vector<Complex> x(n);
    for (size_t i = n; i-- > 0;) {
        Complex sum = m[i * (n + 1) + n];
        for (size_t j = i + 1; j < n; ++j) sum -= m[i * (n + 1) + j] * x[j];
        x[i] = sum / m[i * (n + 1) + i];
    }
    return x;
}

// A transfer to one tap: the row of the step's Jacobian that gives the tap's value, and the input's direct share.
struct Tap {
    std::vector<double> c;
    double d = 0.;
    bool clamp = false;
    float low = 0.f, high = 0.f;
    Complex at(const std::vector<Complex>& x) const {
        Complex sum = d;
        for (size_t i = 0; i < c.size(); ++i) sum += c[i] * x[i];
        return sum;
    }
};

// A tap's response at many frequencies: one reduction to Hessenberg form, then a solve along its one subdiagonal each.
class Sweep {
public:
    Sweep(std::vector<double> a, std::vector<double> b, Tap tap) : h_(std::move(a)), b_(std::move(b)), tap_(std::move(tap)) {
        hessenberg(h_, static_cast<int>(b_.size()), &b_, &tap_.c);
    }
    Complex at(Complex z) const {
        const size_t n = b_.size(), w = n + 1;
        std::vector<Complex> m(n * w), x(n);
        for (size_t i = 0; i < n; ++i) {
            for (size_t j = i > 0 ? i - 1 : 0; j < n; ++j) m[i * w + j] = (i == j ? z : Complex{}) - h_[i * n + j];
            m[i * w + n] = b_[i];
        }
        for (size_t k = 0; k + 1 < n; ++k) {
            if (std::norm(m[(k + 1) * w + k]) > std::norm(m[k * w + k]))
                for (size_t j = k; j <= n; ++j) std::swap(m[k * w + j], m[(k + 1) * w + j]);
            const Complex f = m[(k + 1) * w + k] / m[k * w + k];
            for (size_t j = k; j <= n; ++j) m[(k + 1) * w + j] -= f * m[k * w + j];
        }
        for (size_t i = n; i-- > 0;) {
            Complex sum = m[i * w + n];
            for (size_t j = i + 1; j < n; ++j) sum -= m[i * w + j] * x[j];
            x[i] = sum / m[i * w + i];
        }
        return tap_.at(x);
    }

private:
    std::vector<double> h_, b_;
    Tap tap_;
};

// Structural roots sit exactly on -1 (a bilinear capacitor), +1 (a coupling capacitor) or 0; QR only lands near
// them, so they are snapped there to cancel exactly. Roots this close to the origin change no audible sample.
Roots structural(Roots roots) {
    std::erase_if(roots, [](Complex r) { return std::abs(r) < 1e-6; });
    for (auto& r : roots)
        if (std::abs(r + 1.) < 1e-5) r = -1.;
        else if (std::abs(r - 1.) < 1e-7) r = 1.;
    return roots;
}

// 1 + c1 z^-1 + c2 z^-2 for a conjugate pair, or two real roots, or one real root.
struct Factor {
    double c1 = 0., c2 = 0.;
    Complex root;
};

std::vector<Factor> factors(const Roots& roots) {
    std::vector<Factor> out;
    std::vector<double> reals;
    for (const auto r : roots)
        if (r.imag() > 0.) out.push_back({-2. * r.real(), std::norm(r), r});
        else if (!(r.imag() < 0.)) reals.push_back(r.real());
    std::ranges::sort(reals);
    for (size_t i = 0; i < reals.size(); i += 2)
        out.push_back(i + 1 < reals.size() ? Factor{-(reals[i] + reals[i + 1]), reals[i] * reals[i + 1], reals[i]}
                                           : Factor{-reals[i], 0., reals[i]});
    return out;
}

struct Section {
    double b1 = 0., b2 = 0., a1 = 0., a2 = 0.;
};

// The biquads with these poles and zeros, after the coincident pairs cancel: none when a pole sits on or outside
// the unit circle. A pair cancels only while the error it leaves at its own peak is ~-100 dB.
// A complex root cancels together with its conjugate: factors() builds both from the one above the axis, so a real
// root taking one of a nearly real pair, as the rounding of a nearly double root decides, doubled the other.
std::optional<std::vector<Section>> sections(Roots poles, Roots zeros) {
    Roots kept;
    for (const auto zero : zeros) {
        if (zero.imag() < 0.)
            continue;
        const auto pole = std::ranges::min_element(poles, {}, [&](Complex p) { return p.imag() < 0. ? 4. : std::abs(p - zero); });
        if (pole != poles.end() && pole->imag() >= 0. && (pole->imag() > 0.) == (zero.imag() > 0.)
            && std::abs(*pole - zero) <= 1e-12 + 1e-5 * std::abs(1. - std::abs(*pole))) {
            const Complex cancelled = *pole;
            poles.erase(pole);
            if (cancelled.imag() > 0.)
                poles.erase(std::ranges::find(poles, std::conj(cancelled)));
        } else {
            kept.push_back(zero);
            if (zero.imag() > 0.)
                kept.push_back(std::conj(zero));
        }
    }
    zeros = std::move(kept);
    if (std::ranges::any_of(poles, [](Complex p) { return std::abs(p) >= 1.; }))
        return std::nullopt;
    auto denominators = factors(poles), numerators = factors(zeros);
    // Each pole factor takes the nearest zero factor, poles nearest the unit circle first.
    std::ranges::sort(denominators, std::greater{}, [](const Factor& f) { return std::abs(f.root); });
    std::vector<Section> out;
    for (const auto& pole : denominators) {
        Section section{0., 0., pole.c1, pole.c2};
        if (const auto zero = std::ranges::min_element(numerators, {}, [&](const Factor& f) { return std::abs(f.root - pole.root); });
            zero != numerators.end()) {
            section.b1 = zero->c1;
            section.b2 = zero->c2;
            numerators.erase(zero);
        }
        out.push_back(section);
    }
    for (const auto& zero : numerators)
        out.push_back({zero.c1, zero.c2, 0., 0.});
    if (out.empty())
        out.emplace_back();
    return out;
}

Complex response(const std::vector<Section>& layer, Complex z) {
    const Complex w = 1. / z;
    Complex h = 1.;
    for (const auto& s : layer)
        h *= (1. + w * (s.b1 + w * s.b2)) / (1. + w * (s.a1 + w * s.a2));
    return h;
}

} // namespace

std::vector<std::string> EqLight::seriesOpAmps(const wdf::LiveWDFDocument& doc) {
    const auto supply = [](const wdf::SchematicComponent& part) { return part.type == "rail" || part.type == "gnd"; };
    std::set<std::string> supplies{doc.groundNode};
    for (const auto& part : doc.components)
        if (supply(part))
            for (const auto& pin : part.pins) supplies.insert(pin.second);
    // The nets each part joins; a switch joins its common to the selected throw only.
    std::vector<std::vector<std::string>> links;
    for (const auto& part : doc.components)
        if (!supply(part) && doc.partEnabled(part)) {
            auto& nets = links.emplace_back();
            for (const auto& [pin, net] : part.pins)
                if (part.type != "switch_res" || pin == "in" || pin == wdf::switchResThrowPin(wdf::switchResPosition(part)))
                    nets.push_back(net);
        }
    // The nets the input reaches without crossing `cut`; rails and ground carry no signal.
    const auto reach = [&](const std::string& cut) {
        std::set<std::string> seen{doc.inputNet()};
        for (bool grew = true; grew;) {
            grew = false;
            for (const auto& nets : links)
                if (std::ranges::any_of(nets, [&](const auto& net) { return seen.contains(net); }))
                    for (const auto& net : nets)
                        if (net != cut && !supplies.contains(net))
                            grew |= seen.insert(net).second;
        }
        return seen;
    };
    std::vector<std::pair<size_t, std::string>> series;
    for (const auto& part : doc.components)
        if (const auto out = part.pins.find("out"); part.type == "opamp" && out != part.pins.end() && doc.partEnabled(part))
            if (const auto reached = reach(out->second); !reached.contains(doc.outputNet()))
                series.emplace_back(reached.size(), part.id);
    std::ranges::sort(series);
    std::vector<std::string> ids;
    for (auto& entry : series) ids.push_back(std::move(entry.second));
    return ids;
}

namespace {

// The step with A and b, the states' own part.
struct Linear : LinearStep {
    std::vector<double> a, b;
    explicit Linear(LinearStep step) : LinearStep(std::move(step)), a(n * n), b(n) {
        for (size_t i = 0; i < n; ++i) {
            std::copy_n(jacobian.begin() + static_cast<std::ptrdiff_t>(i * (n + 1)), n, a.begin() + static_cast<std::ptrdiff_t>(i * n));
            b[i] = jacobian[i * (n + 1) + n];
        }
    }
    Tap row(size_t r) const {
        const auto first = jacobian.begin() + static_cast<std::ptrdiff_t>(r * (n + 1));
        return Tap{{first, first + static_cast<std::ptrdiff_t>(n)}, first[static_cast<std::ptrdiff_t>(n)]};
    }
};

std::optional<Linear> linearise(const wdf::Circuit& circuit, double rate, const EqLight::Moves& pots, const EqLight::Moves& varRes,
                                const EqLight::Moves& resistors, const std::vector<double>& sources, size_t input, int output,
                                const EqNetwork* network, std::string& error, const std::atomic<bool>* cancelled = nullptr) {
    auto step = network ? network->at(rate, pots, varRes, resistors, error)
                        : EqLight::engineStep(circuit, rate, pots, varRes, resistors, sources, input, output, error, cancelled);
    return step ? std::optional(Linear(std::move(*step))) : std::nullopt;
}

double fadeSamples(double rate) { return std::max(1., static_cast<double>(std::lround(.01 * rate))); }

} // namespace

// By central differences of the step.
std::optional<LinearStep> EqLight::engineStep(const wdf::Circuit& circuit, double rate, const Moves& pots, const Moves& varRes, const Moves& resistors,
                                              const std::vector<double>& sources, size_t input, int output, std::string& error,
                                              const std::atomic<bool>* cancelled) {
    wdf::Engine base(circuit, rate), probe(circuit, rate);
    const auto outputIndex = static_cast<size_t>(output);
    for (auto* engine : {&base, &probe}) {
        if (!engine->setParametersByIndex(pots, varRes, resistors)) {
            error = "the knob settings did not apply";
            return std::nullopt;
        }
        engine->reset();
    }
    // Tight enough that the central differences below carry the solve's error far under -84 dB. The step sits near the
    // cube root of that error, the central difference's optimum: at 1e-6 the error moved a pair of sub-hertz poles
    // past the unit circle, depending on the last bits of the DC start.
    constexpr int iterations = 100;
    constexpr double tolerance = 1e-13, delta = 1e-4;
    const double outputDc = base.step(sources, iterations, tolerance)[outputIndex];
    const size_t caps = base.capState_.size(), inductors = base.indState_.size();
    const size_t n = caps + inductors + static_cast<size_t>(base.opAmpCount()), m = n + 1;
    const auto state = [&](wdf::Engine& engine, size_t k) -> double& {
        return k < caps ? engine.capState_[k] : k < caps + inductors ? engine.indState_[k - caps]
                                                                     : engine.opAmpPole(k - caps - inductors);
    };
    std::vector<double> jacobian(m * m), plus(m);
    for (size_t column = 0; column < m; ++column)
        for (const double side : {1., -1.}) {
            if (cancelled && *cancelled)
                return std::nullopt;
            double out = 0.;
            // A near-shorted pot leg can put the tolerance under the solver's residual floor, and a rejected step
            // holds an earlier sample, so that probe solves again looser.
            for (const double looseness : {1., 1e4}) {
                probe.copyStateFrom(base);
                auto values = sources;
                (column < n ? state(probe, column) : values[input]) += side * delta;
                out = probe.step(values, iterations, looseness * tolerance)[outputIndex];
                if (!probe.lastStateRejected())
                    break;
            }
            if (probe.lastStateRejected()) {
                error = "the circuit did not solve around its operating point";
                return std::nullopt;
            }
            for (size_t row = 0; row < m; ++row) {
                const double value = row < n ? state(probe, row) : out;
                if (side > 0.) plus[row] = value;
                else jacobian[row * m + column] = (plus[row] - value) / (2. * delta);
            }
        }
    std::vector<LinearStep::Rails> rails;
    const auto& opAmps = base.compiled().of<wdf::OpAmpDevice>();
    for (size_t i = 0; i < opAmps.size(); ++i)
        rails.push_back({opAmps[i].name, base.opAmpModel(i).railLow() - base.opAmpPole(i), base.opAmpModel(i).railHigh() - base.opAmpPole(i)});
    return LinearStep{n, std::move(jacobian), outputDc, std::move(rails)};
}

// Input DC, output DC, fade, gyrator ratio and the FIR's taps behind their count, then per layer clamp, gain, rails and
// its sections' b1, b2, a1, a2 behind their count.
std::unique_ptr<EqLight::Model> EqLight::Model::from(std::vector<double> numbers) {
    if (numbers.size() < 5 || std::ranges::any_of(numbers, [](double v) { return std::isnan(v); }) || numbers[2] < 1. || numbers[2] > 1e6)
        return nullptr;
    size_t at = 4;
    const auto count = [&] { return at < numbers.size() ? static_cast<size_t>(std::clamp(numbers[at++], 0., 1e6)) : 0; };
    using Value = wdf::json::Value;
    const auto layer = [](const char* mode, double gain, std::vector<Value> taps) {
        Value json(wdf::json::Type::Object);
        json["layer_mode"] = mode;
        json["branch_gain"] = std::vector<Value>{gain};
        json["branch_bias"] = std::vector<Value>{0.};
        // The inner Value spelled out: braced from a lone vector, Apple clang and MSVC copy it and drop the nesting.
        json["fir_taps"] = std::vector<Value>{Value(std::move(taps))};
        return json;
    };
    std::vector<Value> layers;
    const size_t taps = count();
    if (taps > numbers.size() - at)
        return nullptr;
    if (taps > 0)
        layers.push_back(layer("fir", 1., std::vector<Value>(numbers.begin() + static_cast<std::ptrdiff_t>(at), numbers.begin() + static_cast<std::ptrdiff_t>(at + taps))));
    for (at += taps; at + 5 <= numbers.size();) {
        const auto* head = &numbers[at];
        auto json = layer(head[0] > 0. ? "rail" : "biquad", 0., std::vector<Value>{Value(0.)});
        json["output_gain"] = head[1];
        json["rail_low"] = head[2];
        json["rail_high"] = head[3];
        at += 4;
        std::vector<Value> biquads;
        for (size_t sections = count(); sections > 0; --sections, at += 4) {
            if (numbers.size() - at < 4)
                return nullptr;
            Value biquad(wdf::json::Type::Object);
            biquad["b0"] = 1.;
            biquad["b1"] = numbers[at];
            biquad["b2"] = numbers[at + 1];
            biquad["a1"] = numbers[at + 2];
            biquad["a2"] = numbers[at + 3];
            biquads.push_back(std::move(biquad));
        }
        json["biquad_sections"] = std::move(biquads);
        layers.push_back(std::move(json));
    }
    Value root(wdf::json::Type::Object);
    root["branches"] = 1;
    root["kernel_size"] = static_cast<int>(std::max<size_t>(taps, 1));
    root["num_layers"] = static_cast<int>(layers.size());
    root["layers"] = std::move(layers);
    auto model = std::make_unique<Model>();
    if (!model->layers.load(root.serialize()))
        return nullptr;
    model->inputDc = numbers[0], model->outputDc = numbers[1], model->fadeSamples = static_cast<int>(numbers[2]), model->gyratorRatio = numbers[3];
    model->numbers = std::move(numbers);
    return model;
}

std::unique_ptr<EqLight::Model> EqLight::derive(const wdf::Circuit& circuit, double rate, const Moves& pots,
                                               const Moves& varRes, const Moves& resistors,
                                               const std::vector<double>& sources, size_t input, int output,
                                               const std::vector<std::string>& series, std::string& error, const EqNetwork* network) try {
    double gyratorRatio = 0.;
    const auto linear = linearise(circuit, rate, pots, varRes, resistors, sources, input, output, network, error);
    if (!linear)
        return nullptr;
    const size_t n = linear->n;
    const auto &a = linear->a, &b = linear->b;

    // One tap per series op-amp pole, clamped where the op-amp rails, then the output node.
    const auto& opAmps = linear->rails;
    const auto opAmpTap = [&](size_t index) {
        auto tap = linear->row(n - opAmps.size() + index);
        tap.low = static_cast<float>(opAmps[index].low);
        tap.high = static_cast<float>(opAmps[index].high);
        return tap;
    };
    std::vector<Tap> taps, others;
    for (size_t index = 0; index < opAmps.size(); ++index)
        if (std::ranges::find(series, opAmps[index].opAmp) == series.end()) others.push_back(opAmpTap(index));
    for (const auto& id : series)
        if (const auto found = std::ranges::find(opAmps, id, &LinearStep::Rails::opAmp); found != opAmps.end()) {
            taps.push_back(opAmpTap(static_cast<size_t>(found - opAmps.begin())));
            taps.back().clamp = true;
        }
    // SuperSimple holds eight layers; the op-amps nearest the input keep no clamp.
    if (taps.size() > 7)
        taps.erase(taps.begin(), taps.end() - 7);
    const Tap out = linear->row(n);
    taps.push_back(out);

    // Layer j runs from tap j-1 to tap j, so its poles are tap j-1's zeros (the circuit's poles for the first).
    // A tap's zeros are the eigenvalues of A - b c / d.
    auto poles = eigenvalues(a, static_cast<int>(n));
    if (poles.empty()) {
        error = "the eigenvalue solve did not converge";
        return nullptr;
    }
    Roots from = structural(std::move(poles));
    const Complex z0 = std::polar(1., 2. * std::numbers::pi * 1000. / rate);
    const auto x0 = resolvent(a, b, n, z0);
    Complex fromAt = 1.;
    std::vector<double> numbers;
    std::vector<std::pair<std::vector<Section>, double>> derived;
    const auto zerosOf = [&](const Tap& tap) -> std::optional<Roots> {
        if (!(std::abs(tap.d) > 0.))
            return std::nullopt;
        auto shifted = a;
        for (size_t i = 0; i < n; ++i)
            for (size_t j = 0; j < n; ++j) shifted[i * n + j] -= b[i] * tap.c[j] / tap.d;
        if (auto roots = eigenvalues(std::move(shifted), static_cast<int>(n)); !roots.empty())
            return structural(std::move(roots));
        return std::nullopt;
    };
    const auto outZeros = zerosOf(out);
    for (size_t t = 0; t < taps.size(); ++t) {
        const auto& tap = taps[t];
        const bool last = t + 1 == taps.size();
        std::optional<std::vector<Section>> layer;
        Roots zeros;
        // A tap splits the output only where the rest of the way to it splits too.
        if (auto roots = zerosOf(tap); roots && (last || (outZeros && sections(*roots, *outZeros)))) {
            zeros = std::move(*roots);
            layer = sections(from, zeros);
        }
        const Complex tapAt = tap.at(x0);
        const Complex gain = layer ? tapAt / fromAt / response(*layer, z0) : Complex{};
        if (!layer || std::abs(gain.imag()) > 1e-4 * std::abs(gain)) {
            if (last) {
                error = "the output does not split into stable layers";
                return nullptr;
            }
            continue;  // this op-amp's clamp goes, its layer joins the next
        }
        // A player layer holds only so many biquads; the last one of a split carries the gain and the clamp.
        for (std::span<const Section> rest = *layer; !rest.empty();) {
            const auto held = rest.first(std::min<size_t>(rest.size(), SuperSimplePowerAmp::maxBiquads));
            rest = rest.subspan(held.size());
            numbers.insert(numbers.end(), {tap.clamp && rest.empty() ? 1. : 0., rest.empty() ? gain.real() : 1., static_cast<double>(tap.low),
                                           static_cast<double>(tap.high), static_cast<double>(held.size())});
            for (const auto& section : held)
                numbers.insert(numbers.end(), {section.b1, section.b2, section.a1, section.a2});
        }
        derived.emplace_back(std::move(*layer), gain.real());
        from = std::move(zeros);
        fromAt = tapAt;
    }

    // The layers below their clamps must be the circuit itself; anything else plays Full.
    for (const double hz : {30., 300., 3000., 15000.}) {
        const Complex z = std::polar(1., 2. * std::numbers::pi * std::min(hz, .45 * rate) / rate);
        Complex cascade = 1.;
        for (const auto& [layer, gain] : derived) cascade *= gain * response(layer, z);
        const Complex exact = out.at(resolvent(a, b, n, z));
        if (std::abs(cascade - exact) > 1e-4 * std::abs(exact) + 1e-9) {
            error = "the derived layers miss the circuit by " + std::to_string(20. * std::log10(std::abs(cascade - exact) / std::abs(exact)))
                + " dB at " + std::to_string(static_cast<int>(hz)) + " Hz";
            return nullptr;
        }
    }
    // How much sooner the worst op-amp off the series path rails than the first series one, over the band.
    for (double hz = 20.; hz < std::min(20000., .45 * rate); hz *= 1.35) {
        const auto x = resolvent(a, b, n, std::polar(1., 2. * std::numbers::pi * hz / rate));
        const auto drive = [&](const Tap& tap) { return std::abs(tap.at(x)) / std::max(1e-9, static_cast<double>(std::min(tap.high, -tap.low))); };
        double first = 0.;
        for (size_t t = 0; t + 1 < taps.size(); ++t) first = std::max(first, drive(taps[t]));
        for (const auto& tap : others)
            if (first > 0.) gyratorRatio = std::max(gyratorRatio, drive(tap) / first);
    }

    numbers.insert(numbers.begin(), {sources[input], linear->outputDc, fadeSamples(rate), gyratorRatio, 0.});
    auto model = Model::from(std::move(numbers));
    if (!model)
        error = "the derived layers did not load";
    return model;
} catch (const std::exception& e) {
    error = e.what();
    return nullptr;
}

// The 1x step bends the top end (the trapezoidal rule's frequency warp), so the FIR takes it to the same circuit's
// response stepped near 192 kHz, both from the engine's own linearisation: minimum phase from the magnitude ratio by
// the folded real cepstrum (Oppenheim and Schafer), so it adds no latency, and capped where the 1x step has a notch.
std::unique_ptr<EqLight::Model> EqLight::warpCorrection(const wdf::Circuit& circuit, double rate, const Moves& pots,
                                                        const Moves& varRes, const Moves& resistors,
                                                        const std::vector<double>& sources, size_t input, int output,
                                                        std::string& error, const std::atomic<bool>* cancelled,
                                                        const EqNetwork* network) try {
    const int over = std::max(2, static_cast<int>(std::lround(192000. / rate)));
    const auto coarse = linearise(circuit, rate, pots, varRes, resistors, sources, input, output, network, error, cancelled);
    const auto fine = coarse ? linearise(circuit, rate * over, pots, varRes, resistors, sources, input, output, network, error, cancelled)
                             : std::nullopt;
    if (!fine)
        return nullptr;
    constexpr size_t bins = 256, size = 1024, taps = 128;
    const double cap = std::log(4.);
    const Sweep coarseSweep(coarse->a, coarse->b, coarse->row(coarse->n)), fineSweep(fine->a, fine->b, fine->row(fine->n));
    std::vector<double> ratio(bins + 1);
    for (size_t k = 0; k <= bins; ++k) {
        // A coupling capacitor zeroes both at DC, so the lowest bin is read half a bin up.
        const double w = std::numbers::pi * std::max(.5, static_cast<double>(k)) / bins;
        const auto was = [](const Linear& l, double at) { return std::abs(l.row(l.n).at(resolvent(l.a, l.b, l.n, std::polar(1., at)))); };
        const double log = std::getenv("OLD_SWEEP") ? std::log(was(*fine, w / over) / was(*coarse, w)) : std::log(std::abs(fineSweep.at(std::polar(1., w / over))) / std::abs(coarseSweep.at(std::polar(1., w))));
        ratio[k] = std::isfinite(log) ? std::clamp(log, -cap, cap) : 0.;
    }
    std::vector<Complex> spectrum(size), twiddle(size);
    for (size_t k = 0; k < size; ++k)
        twiddle[k] = std::polar(1., 2. * std::numbers::pi * static_cast<double>(k) / size);
    for (size_t k = 0; k <= size / 2; ++k) {
        const double at = static_cast<double>(k * bins) / (size / 2);
        const size_t low = std::min(static_cast<size_t>(at), bins - 1);
        spectrum[k] = spectrum[(size - k) % size] = ratio[low] + (at - static_cast<double>(low)) * (ratio[low + 1] - ratio[low]);
    }
    const auto transform = [&](const std::vector<Complex>& x, bool inverse) {
        if (std::getenv("OLD_SWEEP")) { std::vector<Complex> y(size); for (size_t k = 0; k < size; ++k) for (size_t j = 0; j < size; ++j) y[k] += x[j] * (inverse ? twiddle[k * j % size] : std::conj(twiddle[k * j % size])); if (inverse) for (auto& v : y) v /= static_cast<double>(size); return y; }
        // Radix-2 (Cooley and Tukey), the inputs in bit-reversed order.
        std::vector<Complex> y(size);
        for (size_t k = 0, reversed = 0; k < size; ++k) {
            y[reversed] = x[k];
            size_t bit = size / 2;
            for (; reversed & bit; bit /= 2) reversed ^= bit;
            reversed ^= bit;
        }
        for (size_t half = 1; half < size; half *= 2)
            for (size_t k = 0; k < size; ++k)
                if (!(k & half)) {
                    const auto turn = twiddle[k % half * (size / 2 / half)];
                    const Complex odd = y[k + half] * (inverse ? turn : std::conj(turn));
                    y[k + half] = y[k] - odd;
                    y[k] += odd;
                }
        if (inverse)
            for (auto& v : y) v /= static_cast<double>(size);
        return y;
    };
    auto cepstrum = transform(spectrum, true);
    for (size_t k = 1; k < size; ++k)
        cepstrum[k] *= k < size / 2 ? 2. : k == size / 2 ? 1. : 0.;
    auto minimum = transform(cepstrum, false);
    for (auto& v : minimum) v = std::exp(v);
    const auto impulse = transform(minimum, true);
    // Oldest sample first, and the last quarter faded out.
    std::vector<double> numbers{0., 0., fadeSamples(rate), 0., static_cast<double>(taps)};
    for (size_t tap = taps; tap-- > 0;) {
        const double fade = tap < taps * 3 / 4 ? 1. : .5 + .5 * std::cos(std::numbers::pi * static_cast<double>(tap + 1 - taps * 3 / 4) / (taps / 4));
        numbers.push_back(impulse[tap].real() * fade);
    }
    auto model = Model::from(std::move(numbers));
    if (!model)
        error = "the correction did not load";
    return model;
} catch (const std::exception& e) {
    error = e.what();
    return nullptr;
}

std::optional<EqCurve> EqLight::curve(const wdf::Circuit& circuit, double rate, const Moves& pots, const Moves& varRes,
                                      const Moves& resistors, const std::vector<double>& sources, size_t input, int output,
                                      const Model* warp, const std::atomic<bool>& cancelled, const EqNetwork* network) try {
    std::string error;
    const auto linear = linearise(circuit, rate, pots, varRes, resistors, sources, input, output, network, error, &cancelled);
    if (!linear)
        return std::nullopt;
    std::array<float, 256> impulse{1.f};
    if (warp)
        SuperSimplePowerAmp(warp->layers).process(impulse.data(), static_cast<int>(impulse.size()));
    const Sweep sweep(linear->a, linear->b, linear->row(linear->n));
    EqCurve curve;
    for (int i = 0; i < EqCurve::points; ++i) {
        const double hz = 20. * std::pow(1000., i / (EqCurve::points - 1.));
        const Complex z = std::polar(1., 2. * std::numbers::pi * hz / rate);
        Complex correction = 0.;
        for (size_t n = impulse.size(); n-- > 0;)
            correction = correction / z + static_cast<double>(impulse[n]);
        const Complex h = correction * sweep.at(z);
        curve.hz[i] = static_cast<float>(hz);
        curve.db[i] = static_cast<float>(20. * std::log10(std::max(std::abs(h), 1e-10)));
        curve.degrees[i] = static_cast<float>(std::arg(h) * 180. / std::numbers::pi);
    }
    return curve;
} catch (const std::exception&) {
    return std::nullopt;
}

EqCurve EqLight::curve(std::vector<SuperSimplePowerAmp> chain, double rate, double scale) {
    // A click against the same layers left alone, so a clip's bias drops out.
    const auto start = static_cast<size_t>(.1 * rate), length = static_cast<size_t>(.45 * rate);
    constexpr float volts = .01f;
    std::vector<float> rest(length), click(length);
    click[start] = volts;
    for (auto& layers : chain) {
        layers.reset();
        auto alone = layers;
        alone.process(rest.data(), static_cast<int>(length));
        layers.process(click.data(), static_cast<int>(length));
    }
    EqCurve curve;
    for (int i = 0; i < EqCurve::points; ++i) {
        const double hz = 20. * std::pow(1000., i / (EqCurve::points - 1.));
        const Complex back = std::polar(1., -2. * std::numbers::pi * hz / rate);
        Complex h = 0.;
        for (size_t n = length; n-- > start;)
            h = h * back + static_cast<double>(click[n] - rest[n]);
        curve.hz[i] = static_cast<float>(hz);
        curve.db[i] = static_cast<float>(20. * std::log10(std::max(std::abs(h) * scale / volts, 1e-10)));
        curve.degrees[i] = static_cast<float>(std::arg(h) * 180. / std::numbers::pi);
    }
    return curve;
}

void EqLight::offer(const Model& model) {
    auto fresh = std::make_unique<Model>(model);
    const std::lock_guard lock(mutex_);
    std::swap(pending_, fresh);
    hasPending_.store(true, std::memory_order_release);
}

void EqLight::clear() {
    const std::lock_guard lock(mutex_);
    pending_.reset();
    current_.reset();
    next_.reset();
    hasPending_.store(false, std::memory_order_relaxed);
    fade_ = 0;
}

void EqLight::drop() {
    const std::lock_guard lock(mutex_);
    pending_.reset();
    hasPending_.store(false, std::memory_order_relaxed);
    drop_.store(true, std::memory_order_release);
}

void EqLight::take(const EqLight* heard) noexcept {
    if (drop_.load(std::memory_order_acquire) && !(heard && heard->drop_.load(std::memory_order_acquire))
        && drop_.exchange(false, std::memory_order_acquire) && current_)
        leaving_ = current_->fadeSamples;
    if (fade_ == 0 && hasPending_.load(std::memory_order_acquire))
        if (const std::unique_lock lock(mutex_, std::try_to_lock); lock.owns_lock() && hasPending_.load(std::memory_order_relaxed)
            && !(heard && heard->hasPending_.load(std::memory_order_acquire))) {
            const bool first = !current_;
            std::swap(first ? current_ : next_, pending_);
            hasPending_.store(false, std::memory_order_relaxed);
            fade_ = first ? 0 : next_->fadeSamples;
            leaving_ = 0;
        }
}

// `volts` from the current model, `fresh` from the next one while it fades in.
double EqLight::step(double volts, double fresh) noexcept {
    if (fade_ > 0) {
        volts += (1. - static_cast<double>(fade_) / next_->fadeSamples) * (fresh - volts);
        if (--fade_ == 0)
            std::swap(current_, next_);
    }
    fullShare_ = leaving_ > 0 ? 1. - (leaving_ - 1.) / current_->fadeSamples : 0.;
    if (leaving_ > 0 && --leaving_ == 0) {
        if (const std::unique_lock lock(mutex_, std::try_to_lock); !lock.owns_lock() || pending_)
            leaving_ = 1;
        else
            std::swap(current_, pending_);
    }
    return volts;
}

std::optional<double> EqLight::process(double inputVolts) noexcept {
    take();
    if (!current_)
        return std::nullopt;
    const auto play = [&](Model& model) {
        auto sample = static_cast<float>(inputVolts - model.inputDc);
        model.layers.process(&sample, 1);
        return model.outputDc + sample;
    };
    const double volts = play(*current_);
    return step(volts, fade_ > 0 ? play(*next_) : 0.);
}

int EqLight::ready(int frames, const EqLight* heard) noexcept {
    take(heard);
    return !current_ || leaving_ > 0 ? 0 : std::min({frames, chunk, fade_ > 0 ? fade_ : chunk});
}

void EqLight::play(double* volts, int frames) noexcept {
    std::array<float, chunk> played, fresh{};
    const auto run = [&](Model& model, std::array<float, chunk>& out) {
        for (int i = 0; i < frames; ++i)
            out[static_cast<size_t>(i)] = static_cast<float>(volts[i] - model.inputDc);
        model.layers.process(out.data(), frames);
    };
    run(*current_, played);
    if (fade_ > 0)
        run(*next_, fresh);
    const double dc = current_->outputDc, freshDc = fade_ > 0 ? next_->outputDc : 0.;
    for (int i = 0; i < frames; ++i)
        volts[i] = step(dc + played[static_cast<size_t>(i)], freshDc + fresh[static_cast<size_t>(i)]);
}

void EqLight::idle(int frames, const EqLight& heard) noexcept {
    for (int n = 0; frames > 0 && (n = ready(frames, &heard)) > 0; frames -= n)
        if (fade_ > 0 && (fade_ -= n) == 0)
            std::swap(current_, next_);
}

void EqLight::follow(const EqLight& heard) noexcept {
    if (!current_)
        return;
    if (!heard.current_) {
        leaving_ = 1;
        return;
    }
    // An offer that has reached only the heard lane so far leaves no second model here to fade to.
    const bool fades = heard.fade_ > 0 && next_;
    *current_ = heard.fade_ > 0 && !fades ? *heard.next_ : *heard.current_;
    if (fades)
        *next_ = *heard.next_;
    fade_ = fades ? heard.fade_ : 0;
    leaving_ = heard.leaving_;
}

void EqLight::process(float* samples, int frames) noexcept {
    for (int at = 0, n; at < frames; at += n) {
        take();
        if (!current_)
            return;
        n = std::min({chunk, frames - at, fade_ > 0 ? fade_ : chunk});
        float* const block = samples + at;
        std::array<float, chunk> dry, played, fresh;
        std::copy_n(block, n, dry.begin());
        const auto play = [&](Model& model, std::array<float, chunk>& out) {
            for (int i = 0; i < n; ++i)
                out[static_cast<size_t>(i)] = static_cast<float>(dry[static_cast<size_t>(i)] - model.inputDc);
            model.layers.process(out.data(), n);
        };
        const Model* const first = current_.get();
        play(*current_, played);
        if (fade_ > 0)
            play(*next_, fresh);
        // Once the fade ends the next model is current; once Full has taken over there is none.
        for (int i = 0; i < n && current_; ++i) {
            const auto& now = current_.get() == first ? played : fresh;
            const double volts = step(current_->outputDc + now[static_cast<size_t>(i)],
                                      fade_ > 0 ? next_->outputDc + fresh[static_cast<size_t>(i)] : 0.);
            block[i] = static_cast<float>(volts + fullShare_ * (dry[static_cast<size_t>(i)] - volts));
        }
    }
}

} // namespace livewdf
