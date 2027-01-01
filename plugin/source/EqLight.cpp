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
        }
    }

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

} // namespace

// By Gaussian elimination with partial pivoting.
std::vector<Complex> resolvent(const std::vector<double>& a, const std::vector<double>& b, size_t n, Complex z,
                               size_t below) {
    const size_t columns = b.size() / n, width = n + columns;
    std::vector<Complex> m(n * width);
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < n; ++j)
            m[i * width + j] = (i == j ? z : Complex{}) - a[i * n + j];
        for (size_t c = 0; c < columns; ++c) m[i * width + n + c] = b[i * columns + c];
    }
    for (size_t k = 0; k < n; ++k) {
        const size_t end = std::min(n, k + 1 + below);
        size_t pivot = k;
        for (size_t i = k + 1; i < end; ++i)
            if (std::abs(m[i * width + k]) > std::abs(m[pivot * width + k])) pivot = i;
        for (size_t j = k; j < width; ++j) std::swap(m[k * width + j], m[pivot * width + j]);
        for (size_t i = k + 1; i < end; ++i) {
            const Complex f = m[i * width + k] / m[k * width + k];
            for (size_t j = k; j < width; ++j) m[i * width + j] -= f * m[k * width + j];
        }
    }
    std::vector<Complex> x(n * columns);
    for (size_t c = 0; c < columns; ++c)
        for (size_t i = n; i-- > 0;) {
            Complex sum = m[i * width + n + c];
            for (size_t j = i + 1; j < n; ++j) sum -= m[i * width + j] * x[j * columns + c];
            x[i * columns + c] = sum / m[i * width + i];
        }
    return x;
}

// To Hessenberg form by Householder reflections: the output of a frequency sweep then solves in n^2 per frequency instead
// of n^3 (Laub, "Efficient multivariable frequency response computations", 1981).
void toHessenberg(std::vector<double>& a, std::vector<double>& b, std::span<double* const> rows, size_t n) {
    std::vector<double> v(n);
    for (size_t k = 0; k + 2 < n; ++k) {
        double norm = 0., square = 0.;
        for (size_t i = k + 1; i < n; ++i) norm = std::hypot(norm, v[i] = a[i * n + k]);
        v[k + 1] += std::copysign(norm, v[k + 1]);
        for (size_t i = k + 1; i < n; ++i) square += v[i] * v[i];
        if (!(square > 0.))
            continue;
        const auto reflect = [&](double* x, size_t stride) {
            double along = 0.;
            for (size_t i = k + 1; i < n; ++i) along += v[i] * x[i * stride];
            for (size_t i = k + 1; i < n; ++i) x[i * stride] -= 2. * along / square * v[i];
        };
        for (size_t j = 0; j < n; ++j) reflect(&a[j], n);
        for (size_t i = 0; i < n; ++i) reflect(&a[i * n], 1);
        reflect(b.data(), 1);
        for (auto* row : rows) reflect(row, 1);
    }
}

namespace {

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

// Coincident pairs cancel, only while the error one leaves at its own peak is ~-100 dB.
// A complex root cancels together with its conjugate: factors() builds both from the one above the axis, so a real
// root taking one of a nearly real pair, as the rounding of a nearly double root decides, doubled the other.
void cancel(Roots& poles, Roots& zeros) {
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
}

// The biquads with these poles and zeros: none when a pole that does not cancel sits on or outside the unit circle.
std::optional<std::vector<Section>> sections(Roots poles, Roots zeros) {
    cancel(poles, zeros);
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

// `EqLight::engineStep` from the slopes of the solved step, as `EqMotion` takes it: no sample played per state.
std::optional<LinearStep> solvedStep(const wdf::Circuit& circuit, double rate, const EqLight::Moves& pots, const EqLight::Moves& varRes,
                                     const EqLight::Moves& resistors, const std::vector<double>& sources, size_t input, int output, std::string& error) {
    wdf::Engine engine(circuit, rate);
    if (!engine.setParametersByIndex(pots, varRes, resistors))
        return error = "the knob settings did not apply", std::nullopt;
    engine.reset();
    const double outputDc = engine.step(sources, 100, 1e-13)[static_cast<size_t>(output)];
    std::vector<double> standing;
    auto jacobian = engine.linearised(input, output, {}, sources, standing);
    if (jacobian.empty() || !std::ranges::all_of(jacobian, [](double v) { return std::isfinite(v); }))
        return error = "the circuit did not solve around its operating point", std::nullopt;
    const auto n = static_cast<size_t>(std::lround(std::sqrt(jacobian.size()))) - 1;
    return LinearStep{n, std::move(jacobian), outputDc, {}};
}

// Only a drawn curve can be cancelled, and has no Lite to match to the last bit.
std::optional<Linear> linearise(const wdf::Circuit& circuit, double rate, const EqLight::Moves& pots, const EqLight::Moves& varRes,
                                const EqLight::Moves& resistors, const std::vector<double>& sources, size_t input, int output,
                                const EqNetwork* network, std::string& error, const std::atomic<bool>* cancelled = nullptr) {
    if (cancelled && *cancelled)
        return std::nullopt;
    auto step = network ? network->at(rate, pots, varRes, resistors, error)
        : cancelled ? solvedStep(circuit, rate, pots, varRes, resistors, sources, input, output, error)
                    : EqLight::engineStep(circuit, rate, pots, varRes, resistors, sources, input, output, error);
    return step ? std::optional(Linear(std::move(*step))) : std::nullopt;
}

double fadeSamples(double rate) { return std::max(1., static_cast<double>(std::lround(.01 * rate))); }

// One layer of a derived EQ: its roots, its gain and its op-amp's rails.
struct Layer {
    Roots poles, zeros;
    double gain = 1.;
    bool clamp = false;
    double low = 0., high = 0.;
    std::vector<Section> sections{};
};

Complex response(const std::vector<Layer>& layers, Complex z) {
    Complex h = 1.;
    for (const auto& layer : layers) h *= layer.gain * response(layer.sections, z);
    return h;
}

Complex response(std::span<const double> taps, Complex z) {
    const Complex w = 1. / z;
    Complex h = 0.;
    for (const double tap : taps) h = h * w + tap;
    return h;
}

// Pole-zero cancellation (minreal) by what it changes at 20 to 500 Hz: the cheapest first, while all of them together
// stay under `tolerance` in log response. A constant and a slope over frequency are free, the FIR takes them up, and
// so is what a coupling pole does above itself, which adds up in the returned radians a sample. The FIR plays behind
// the rails, so ahead of one the level from 20 Hz to 20 kHz holds within `drift` dB of what it is at 500 Hz.
double reduce(Roots& poles, Roots& zeros, double tolerance, double rate, bool blocksDc, double drift) {
    constexpr size_t low = 12, points = 20;
    using Curve = std::array<Complex, points>;
    std::array<double, points> w;
    for (size_t i = 0; i < points; ++i)
        w[i] = 2. * std::numbers::pi / rate * (i < low ? 20. * std::pow(25., static_cast<double>(i) / (low - 1))
                                                       : 500. * std::pow(std::min(20000., .45 * rate) / 500., static_cast<double>(i + 1 - low) / (points - low)));
    const double level = drift > 0. ? tolerance / (drift / 20. * std::numbers::ln10) : 0.;
    const auto folded = [&](Curve curve) {
        const Complex top = curve[low - 1];
        for (size_t i = 0; i < points; ++i)
            curve[i] = i < low ? Complex(std::max(1., level) * (curve[i] - top).real(), curve[i].imag() - top.imag() * w[i] / w[low - 1])
                               : Complex(level * (curve[i] - top).real());
        return curve;
    };
    struct Unit {
        Roots roots;
        Curve log{};
        double corner = 0.;
        bool low = true;
    };
    const auto unit = [&](Roots roots) {
        Unit out{std::move(roots)};
        for (const auto r : out.roots) {
            for (size_t i = 0; i < points; ++i) out.log[i] += std::log(1. - r * std::polar(1., -w[i]));
            out.corner += (1. - r).real();
            out.low &= std::abs(std::log(r)) < w[0];
        }
        out.log = folded(out.log);
        return out;
    };
    // A conjugate pair, a real root, or two neighbouring real ones that may stand against a pair; the first is nothing.
    const auto units = [&](const Roots& roots) {
        std::vector<Unit> out(1);
        std::vector<double> reals;
        for (const auto r : roots)
            if (r.imag() > 0.) out.push_back(unit({r, std::conj(r)}));
            else if (!(r.imag() < 0.)) reals.push_back(r.real());
        std::ranges::sort(reals);
        for (size_t i = 0; i < reals.size(); ++i) {
            out.push_back(unit({reals[i]}));
            if (i + 1 < reals.size()) out.push_back(unit({reals[i], reals[i + 1]}));
        }
        return out;
    };
    Curve coupling;
    for (size_t i = 0; i < points; ++i) coupling[i] = 1. / Complex(0., w[i]);
    coupling = folded(coupling);
    Curve total{};
    double corner = 0.;
    for (;;) {
        const auto from = units(poles), to = units(zeros);
        const Unit *pole = nullptr, *zero = nullptr;
        double best = std::numeric_limits<double>::infinity(), moved = 0.;
        for (const auto& p : from)
            for (const auto& z : to) {
                const size_t count = p.roots.size() + z.roots.size();
                if (count == 0) continue;
                const double shift = blocksDc && p.low && z.low && p.roots.size() == z.roots.size() ? p.corner - z.corner : 0.;
                const double most = std::min(tolerance, best * static_cast<double>(count));
                double error = 0.;
                for (size_t i = points; i-- > 0 && error <= most;)
                    error = std::max(error, std::abs(total[i] + z.log[i] - p.log[i] + shift * coupling[i]));
                if (error <= tolerance && error / static_cast<double>(count) < best)
                    best = error / static_cast<double>(count), pole = &p, zero = &z, moved = shift;
            }
        if (!pole)
            return corner;
        for (size_t i = 0; i < points; ++i) total[i] += zero->log[i] - pole->log[i] + moved * coupling[i];
        corner += moved;
        for (const auto r : pole->roots) poles.erase(std::ranges::find(poles, r));
        for (const auto r : zero->roots) zeros.erase(std::ranges::find(zeros, r));
    }
}

// The bands' own roots stay biquads and the rest goes: a layer's coupling into one high-pass, the op-amps' bandwidth,
// the RF capacitors, `warp` and what the bands leave of each other into one FIR behind the layers. The coarsest cut that
// plays the full layers within .05 dB and 1 degree from 20 Hz to 20 kHz, and reaches every rail within .15 dB of
// their level; none when no cut does.
std::vector<double> reduce(std::vector<Layer>& layers, std::span<const double> warp, double rate) {
    const auto at = [&](double hz) { return std::polar(1., 2. * std::numbers::pi * hz / rate); };
    const auto whole = [&](Complex z) { return response(layers, z) * (warp.empty() ? 1. : response(warp, z)); };
    const auto rails = static_cast<double>(std::ranges::count(layers, true, &Layer::clamp));
    constexpr size_t bins = 512, points = 100;
    // Half a bin inside DC and Nyquist, where a capacitor zeroes both sides.
    std::vector<Complex> grid, target;
    for (size_t k = 0; k <= bins; ++k) {
        grid.push_back(at(std::clamp<double>(static_cast<double>(k), .5, bins - .5) / bins * rate / 2.));
        target.push_back(whole(grid.back()));
    }
    std::array<Complex, 2 * bins> turn;
    for (size_t k = 0; k < turn.size(); ++k) turn[k] = std::polar(1., std::numbers::pi * static_cast<double>(k) / bins);
    std::array<std::pair<Complex, Complex>, points> heard;
    for (size_t i = 0; i < points; ++i) {
        const auto z = at(20. * std::pow(std::min(20000., .45 * rate) / 20., static_cast<double>(i) / (points - 1)));
        heard[i] = {z, whole(z)};
    }
    for (const double tolerance : {.3, .1, .05, .025, .012, .006, .003, .001}) {
        auto cut = layers;
        for (auto& layer : cut) {
            const bool blocksDc = std::ranges::find(layer.zeros, Complex(1.)) != layer.zeros.end();
            const double corner = reduce(layer.poles, layer.zeros, tolerance, rate, blocksDc, layer.clamp ? .14 / rails : 0.);
            if (corner == 0.)
                continue;
            layer.zeros.push_back(1.);
            // Zeros can outweigh the coupling poles; a second pair then holds the pole inside the circle.
            if (const double least = 2. * std::numbers::pi * .1 / rate; corner >= least) {
                layer.poles.push_back(1. - corner);
            } else {
                layer.poles.insert(layer.poles.end(), 2, 1. - least);
                layer.zeros.push_back(1. - 2. * least + corner);
            }
        }
        while (cut.size() > 1 && !cut.back().clamp && cut.back().poles.empty() && cut.back().zeros.empty()) cut.pop_back();
        for (auto& layer : cut) {
            auto kept = sections(layer.poles, layer.zeros).value();
            layer.gain *= std::abs(response(layer.sections, at(500.)) / response(kept, at(500.)));
            layer.sections = std::move(kept);
        }
        // The full layers over the cut ones are causal, so their first samples are the FIR, oldest first, the last quarter faded out.
        std::vector<double> taps(EqLight::warpTaps);
        for (size_t k = 0; k <= bins; ++k) {
            const Complex ratio = target[k] / response(cut, grid[k]) * (k % bins ? 1. : .5) / static_cast<double>(bins);
            for (size_t n = 0; n < taps.size(); ++n)
                taps[taps.size() - 1 - n] += (ratio * turn[k * n % turn.size()]).real();
        }
        for (size_t n = 0; n < taps.size() / 4; ++n)
            taps[n] *= .5 - .5 * std::cos(std::numbers::pi * static_cast<double>(n) / static_cast<double>(taps.size() / 4));
        if (std::ranges::all_of(heard, [&](const auto& point) {
                double drift = 0.;
                for (size_t i = 0; i < cut.size(); ++i) {
                    drift += 20. * std::log10(std::abs(cut[i].gain * response(cut[i].sections, point.first) / (layers[i].gain * response(layers[i].sections, point.first))));
                    if (cut[i].clamp && std::abs(drift) > .15) return false;
                }
                const Complex error = response(cut, point.first) * response(taps, point.first) / point.second;
                return std::abs(20. * std::log10(std::abs(error))) <= .05 && std::abs(std::arg(error)) <= std::numbers::pi / 180.;
            })) {
            layers = std::move(cut);
            return taps;
        }
    }
    return {};
}

} // namespace

// By central differences of the step.
std::optional<LinearStep> EqLight::engineStep(const wdf::Circuit& circuit, double rate, const Moves& pots, const Moves& varRes, const Moves& resistors,
                                              const std::vector<double>& sources, size_t input, int output, std::string& error) {
    wdf::Engine base(circuit, rate);
    const auto outputIndex = static_cast<size_t>(output);
    if (!base.setParametersByIndex(pots, varRes, resistors)) {
        error = "the knob settings did not apply";
        return std::nullopt;
    }
    base.reset();
    wdf::Engine probe(base);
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
    std::vector<Value> fir;
    if (taps > 0)
        fir.push_back(layer("fir", 1., std::vector<Value>(numbers.begin() + static_cast<std::ptrdiff_t>(at), numbers.begin() + static_cast<std::ptrdiff_t>(at + taps))));
    for (at += taps; at + 5 <= numbers.size();) {
        const auto* head = &numbers[at];
        auto json = layer(head[0] > 0. ? "rail" : "biquad", 0., std::vector<Value>(std::max<size_t>(taps, 1), Value(0.)));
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
    std::ranges::move(fir, std::back_inserter(layers));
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
                                               const std::vector<std::string>& series, std::string& error, const EqNetwork* network, const Model* warp) try {
    double gyratorRatio = 0.;
    auto linear = linearise(circuit, rate, pots, varRes, resistors, sources, input, output, network, error);
    if (!linear)
        return nullptr;
    const size_t n = linear->n;
    auto &a = linear->a, &b = linear->b;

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
    std::vector<Layer> derived;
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
        // SuperSimple holds eight layers: six clamps, the output and the FIR.
        if (!last && derived.size() == 6)
            continue;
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
        derived.push_back({from, zeros, gain.real(), tap.clamp, tap.low, tap.high, std::move(*layer)});
        cancel(derived.back().poles, derived.back().zeros);
        from = std::move(zeros);
        fromAt = tapAt;
    }

    std::vector<double*> rows;
    for (auto* group : {&taps, &others})
        for (auto& tap : *group) rows.push_back(tap.c.data());
    toHessenberg(a, b, rows, n);
    // The layers below their clamps must be the circuit itself; anything else plays Full.
    for (const double hz : {30., 300., 3000., 15000.}) {
        const Complex z = std::polar(1., 2. * std::numbers::pi * std::min(hz, .45 * rate) / rate);
        const Complex cascade = response(derived, z);
        const Complex exact = taps.back().at(resolvent(a, b, n, z, 1));
        if (std::abs(cascade - exact) > 1e-4 * std::abs(exact) + 1e-9) {
            error = "the derived layers miss the circuit by " + std::to_string(20. * std::log10(std::abs(cascade - exact) / std::abs(exact)))
                + " dB at " + std::to_string(static_cast<int>(hz)) + " Hz";
            return nullptr;
        }
    }
    // How much sooner the worst op-amp off the series path rails than the first series one, over the band.
    for (double hz = 20.; hz < std::min(20000., .45 * rate); hz *= 1.35) {
        const auto x = resolvent(a, b, n, std::polar(1., 2. * std::numbers::pi * hz / rate), 1);
        const auto drive = [&](const Tap& tap) { return std::abs(tap.at(x)) / std::max(1e-9, static_cast<double>(std::min(tap.high, -tap.low))); };
        double first = 0.;
        for (size_t t = 0; t + 1 < taps.size(); ++t) first = std::max(first, drive(taps[t]));
        for (const auto& tap : others)
            if (first > 0.) gyratorRatio = std::max(gyratorRatio, drive(tap) / first);
    }

    const auto warpFir = warp ? std::span(warp->numbers).subspan(5) : std::span<const double>{};
    auto fir = reduce(derived, warpFir, rate);
    if (fir.empty())
        fir.assign(warpFir.begin(), warpFir.end());
    std::vector<double> numbers{sources[input], linear->outputDc, fadeSamples(rate), gyratorRatio, static_cast<double>(fir.size())};
    std::ranges::copy(fir, std::back_inserter(numbers));
    for (const auto& layer : derived)
        // A player layer holds only so many biquads; the last one of a split carries the gain and the clamp.
        for (std::span<const Section> rest = layer.sections; !rest.empty();) {
            const auto held = rest.first(std::min<size_t>(rest.size(), SuperSimplePowerAmp::maxBiquads));
            rest = rest.subspan(held.size());
            numbers.insert(numbers.end(), {layer.clamp && rest.empty() ? 1. : 0., rest.empty() ? layer.gain : 1., layer.low, layer.high,
                                           static_cast<double>(held.size())});
            for (const auto& section : held)
                numbers.insert(numbers.end(), {section.b1, section.b2, section.a1, section.a2});
        }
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
    auto coarse = linearise(circuit, rate, pots, varRes, resistors, sources, input, output, network, error, cancelled);
    auto fine = coarse ? linearise(circuit, rate * over, pots, varRes, resistors, sources, input, output, network, error, cancelled)
                             : std::nullopt;
    if (!fine)
        return nullptr;
    constexpr size_t bins = 256, size = 1024, taps = warpTaps;
    const double cap = std::log(4.);
    const auto gainOf = [](Linear& linear) {
        auto out = linear.row(linear.n);
        toHessenberg(linear.a, linear.b, std::array{out.c.data()}, linear.n);
        return [&linear, out = std::move(out)](double w) { return std::abs(out.at(resolvent(linear.a, linear.b, linear.n, std::polar(1., w), 1))); };
    };
    const auto coarseGain = gainOf(*coarse), fineGain = gainOf(*fine);
    std::vector<double> ratio(bins + 1);
    for (size_t k = 0; k <= bins; ++k) {
        // A coupling capacitor zeroes both at DC, so the lowest bin is read half a bin up.
        const double w = std::numbers::pi * std::max(.5, static_cast<double>(k)) / bins;
        const double log = std::log(fineGain(w / over) / coarseGain(w));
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
    const auto transform = [&](std::vector<Complex> y, bool inverse) {
        for (size_t i = 1, j = 0; i < size; ++i) {
            size_t bit = size / 2;
            for (; j & bit; bit /= 2) j ^= bit;
            if (i < (j ^= bit)) std::swap(y[i], y[j]);
        }
        for (size_t half = 1; half < size; half *= 2)
            for (size_t from = 0; from < size; from += 2 * half)
                for (size_t k = 0; k < half; ++k) {
                    const Complex w = twiddle[k * (size / 2 / half)], odd = y[from + k + half] * (inverse ? w : std::conj(w));
                    y[from + k + half] = y[from + k] - odd;
                    y[from + k] += odd;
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
    auto linear = linearise(circuit, rate, pots, varRes, resistors, sources, input, output, network, error, &cancelled);
    if (!linear)
        return std::nullopt;
    auto out = linear->row(linear->n);
    toHessenberg(linear->a, linear->b, std::array{out.c.data()}, linear->n);
    std::array<float, 256> impulse{1.f};
    if (warp)
        SuperSimplePowerAmp(warp->layers).process(impulse.data(), static_cast<int>(impulse.size()));
    EqCurve curve;
    for (int i = 0; i < EqCurve::points; ++i) {
        const double hz = 20. * std::pow(1000., i / (EqCurve::points - 1.));
        const Complex z = std::polar(1., 2. * std::numbers::pi * hz / rate);
        Complex correction = 0.;
        for (size_t n = impulse.size(); n-- > 0;)
            correction = correction / z + static_cast<double>(impulse[n]);
        const Complex h = correction * out.at(resolvent(linear->a, linear->b, linear->n, z, 1));
        curve.hz[i] = static_cast<float>(hz);
        curve.db[i] = static_cast<float>(20. * std::log10(std::max(std::abs(h), 1e-10)));
        curve.degrees[i] = static_cast<float>(std::arg(h) * 180. / std::numbers::pi);
    }
    return curve;
} catch (const std::exception&) {
    return std::nullopt;
}

void EqLight::offer(const Model& model, Model::At at) {
    auto fresh = std::make_unique<Model>(model);
    fresh->at = std::move(at);
    const std::lock_guard lock(mutex_);
    std::swap(pending_, fresh);
    hasPending_.store(true, std::memory_order_release);
}

void EqLight::offer(const std::shared_ptr<const EqMotion>& motion) {
    auto fresh = motion ? motion->lane() : nullptr;
    const std::lock_guard lock(mutex_);
    std::swap(pendingMotion_, fresh);
    freshMotion_.store(true, std::memory_order_release);
}

void EqLight::clear() {
    const std::lock_guard lock(mutex_);
    pending_.reset();
    current_.reset();
    next_.reset();
    moving_.reset();
    pendingMotion_.reset();
    freshMotion_ = false, away_ = false;
    motionMix_ = 0.;
    warming_ = 0;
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
            const bool first = !current_ || motionMix_ >= 1.; // behind a full motion no fade is heard
            std::swap(first ? current_ : next_, pending_);
            hasPending_.store(false, std::memory_order_relaxed);
            fade_ = first ? 0 : next_->fadeSamples;
            leaving_ = 0;
        }
}

void EqLight::takeMotion() noexcept {
    if (!freshMotion_.load(std::memory_order_acquire))
        return;
    if (const std::unique_lock lock(mutex_, std::try_to_lock); lock.owns_lock()) {
        std::swap(moving_, pendingMotion_);
        freshMotion_.store(false, std::memory_order_relaxed);
    }
}

void EqLight::turn(std::span<const double> knobs) noexcept {
    take();
    const bool starts = !moves();
    if (starts) // one playing stays, as its bias is where its states are
        takeMotion();
    const auto* model = fade_ > 0 ? next_.get() : current_.get();
    // Once a switch is thrown the model for it takes over at once, and that throw's own motion follows.
    const bool thrown = !moving_ || !model || model->at.throws != moving_->throws();
    away_ = !thrown && !std::ranges::equal(model->at.knobs, knobs);
    if (!moves())
        return;
    // Else the model has filled its filters by the time it takes over again.
    if (away_ || thrown)
        warming_ = thrown ? 0 : 10 * model->fadeSamples;
    if (starts)
        moving_->start(model->at.taps);
    if (!thrown)
        moving_->turn(knobs);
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
    play(&inputVolts, 1);
    return inputVolts;
}

int EqLight::ready(int frames, const EqLight* heard) noexcept {
    take(heard);
    return !current_ || leaving_ > 0 ? 0 : std::min({frames, chunk, fade_ > 0 ? fade_ : chunk});
}

void EqLight::play(double* volts, int frames) noexcept {
    // Behind a full motion no model is heard: one that comes in meanwhile starts from rest as the motion fades.
    const bool moving = moves(), alone = away_ && motionMix_ >= 1.;
    std::array<double, chunk> moved;
    for (int i = 0; moving && i < frames; ++i) moved[static_cast<size_t>(i)] = moving_->play(volts[i]);
    std::array<float, chunk> played{}, fresh{};
    const auto run = [&](Model& model, std::array<float, chunk>& out) {
        for (int i = 0; i < frames; ++i)
            out[static_cast<size_t>(i)] = static_cast<float>(volts[i] - model.inputDc);
        model.layers.process(out.data(), frames);
    };
    if (!alone)
        run(*current_, played);
    if (!alone && fade_ > 0)
        run(*next_, fresh);
    const double dc = current_->outputDc, freshDc = fade_ > 0 ? next_->outputDc : 0.;
    for (int i = 0; i < frames; ++i)
        volts[i] = step(dc + played[static_cast<size_t>(i)], freshDc + fresh[static_cast<size_t>(i)]);
    if (moving)
        mixMotion(moved.data(), volts, frames);
}

void EqLight::mixMotion(const double* moved, double* volts, int frames) noexcept {
    for (int i = 0; i < frames; ++i) {
        const bool stays = away_ || (warming_ > 0 && warming_-- > 0);
        motionMix_ = std::clamp(motionMix_ + (stays ? 1. : -1.) / current_->fadeSamples, 0., 1.);
        volts[i] += motionMix_ * (moved[i] - volts[i]);
    }
}

void EqLight::playBoth(double* volts, EqLight& twin, double* twinVolts, int frames) noexcept {
    if (fade_ > 0 || twin.fade_ > 0 || moves() || twin.moves()) {
        play(volts, frames);
        twin.play(twinVolts, frames);
        return;
    }
    std::array<float, chunk> played, twinPlayed;
    for (int i = 0; i < frames; ++i) {
        played[static_cast<size_t>(i)] = static_cast<float>(volts[i] - current_->inputDc);
        twinPlayed[static_cast<size_t>(i)] = static_cast<float>(twinVolts[i] - twin.current_->inputDc);
    }
    current_->layers.processBoth(played.data(), twin.current_->layers, twinPlayed.data(), frames);
    for (int i = 0; i < frames; ++i) {
        volts[i] = current_->outputDc + played[static_cast<size_t>(i)];
        twinVolts[i] = twin.current_->outputDc + twinPlayed[static_cast<size_t>(i)];
    }
    fullShare_ = twin.fullShare_ = 0.;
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
    if (!moving_)
        takeMotion();
    if (heard.moving_ && moving_)
        *moving_ = *heard.moving_;
    away_ = moving_ && heard.away_;
    motionMix_ = moving_ ? heard.motionMix_ : 0.;
    warming_ = heard.warming_;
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
        const bool moving = moves();
        std::array<double, chunk> moved;
        for (int i = 0; moving && i < n; ++i) moved[static_cast<size_t>(i)] = moving_->play(block[i]);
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
            double volts = step(current_->outputDc + now[static_cast<size_t>(i)],
                                      fade_ > 0 ? next_->outputDc + fresh[static_cast<size_t>(i)] : 0.);
            if (moving && current_)
                mixMotion(&moved[static_cast<size_t>(i)], &volts, 1);
            block[i] = static_cast<float>(volts + fullShare_ * (dry[static_cast<size_t>(i)] - volts));
        }
    }
}

} // namespace livewdf
