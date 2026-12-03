#include "EqLight.h"

#include "format/Document.h"
#include "format/Json.h"
#include "wdf/Engine.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <functional>
#include <limits>
#include <numbers>
#include <set>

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
            if (its == 30)
                return {};
            if (its == 10 || its == 20) {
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

constexpr size_t maxSections = 32;

// The biquads with these poles and zeros, after the coincident pairs cancel: none when a pole sits on or outside
// the unit circle or there are too many. A pair cancels only while the error it leaves at its own peak is ~-100 dB.
std::optional<std::vector<Section>> sections(Roots poles, Roots zeros) {
    for (auto zero = zeros.begin(); zero != zeros.end();) {
        const auto pole = std::ranges::min_element(poles, {}, [&](Complex p) { return std::abs(p - *zero); });
        if (pole != poles.end() && std::abs(*pole - *zero) <= 1e-12 + 1e-5 * std::abs(1. - std::abs(*pole))) {
            poles.erase(pole);
            zero = zeros.erase(zero);
        } else {
            ++zero;
        }
    }
    if (std::ranges::any_of(poles, [](Complex p) { return std::abs(p) >= 1.; }))
        return std::nullopt;
    auto denominators = factors(poles), numerators = factors(zeros);
    if (std::max(denominators.size(), numerators.size()) > maxSections)
        return std::nullopt;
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
        if (!supply(part)) {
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
        if (const auto out = part.pins.find("out"); part.type == "opamp" && out != part.pins.end())
            if (const auto reached = reach(out->second); !reached.contains(doc.outputNet()))
                series.emplace_back(reached.size(), part.id);
    std::ranges::sort(series);
    std::vector<std::string> ids;
    for (auto& entry : series) ids.push_back(std::move(entry.second));
    return ids;
}

std::optional<EqLight::Model> EqLight::derive(const wdf::Circuit& circuit, double rate, const Moves& pots,
                                               const Moves& varRes, const Moves& resistors,
                                               const std::vector<double>& sources, size_t input, double inputPeak,
                                               int output, const std::vector<std::string>& series, std::string& error) try {
    // Each bipolar transistor gets an idle current source across collector and emitter, which the loop drives to keep
    // the transistor out of cutoff and saturation.
    auto withNets = circuit;
    for (const auto& q : circuit.bjt) withNets.addIsrc(q.c, q.e);
    auto drives = sources;
    for (const auto& current : circuit.isrc) drives.push_back(current.dc);
    drives.resize(drives.size() + circuit.bjt.size());
    std::vector<wdf::BjtModel> bjts;
    for (const auto& q : circuit.bjt) bjts.push_back(q.model), bjts.back().prepare();
    wdf::Engine base(withNets, rate), probe(withNets, rate);
    for (auto* engine : {&base, &probe}) {
        if (!engine->setParametersByIndex(pots, varRes, resistors)) {
            error = "the knob settings did not apply";
            return std::nullopt;
        }
        engine->reset();
    }
    // Tight enough that the central differences below carry the solve's error far under -84 dB.
    constexpr int iterations = 100;
    constexpr double tolerance = 1e-13, delta = 1e-6;
    const auto outputIndex = static_cast<size_t>(output);
    Model model;
    model.inputDc = sources[input];
    const std::vector<double> dc = base.step(drives, iterations, tolerance);
    model.outputDc = dc[outputIndex];
    model.fadeSamples = std::max(1, static_cast<int>(std::lround(.01 * rate)));

    // The step's Jacobian around the operating point: states are capacitor and inductor waves and op-amp poles.
    const size_t caps = base.capState_.size(), inductors = base.indState_.size();
    // Rows past the states: the output, then each transistor's collector current and Vce; columns: the input, then
    // each transistor's current source.
    const size_t n = caps + inductors + static_cast<size_t>(base.opAmpCount()), transistors = bjts.size(), m = n + 1 + transistors;
    const size_t firstNet = drives.size() - transistors;
    const auto voltage = [&](const std::vector<double>& nodes, const std::string& net) {
        if (const int node = base.nodeIndex(net); node >= 0) return nodes[static_cast<size_t>(node)];
        const auto supply = std::ranges::find(circuit.src, net, &wdf::Src::a);  // a supply rail is no solved node
        return supply == circuit.src.end() ? 0. : sources[static_cast<size_t>(supply - circuit.src.begin())];
    };
    const auto transistor = [&](const std::vector<double>& nodes, size_t q) {
        const auto& device = circuit.bjt[q];
        const double sign = bjts[q].pnp ? -1. : 1., vb = voltage(nodes, device.b);
        return std::pair{bjts[q].evaluateEM(sign * (vb - voltage(nodes, device.e)), sign * (vb - voltage(nodes, device.c))).ic,
                         sign * (voltage(nodes, device.c) - voltage(nodes, device.e))};
    };
    const auto state = [&](wdf::Engine& engine, size_t k) -> double& {
        return k < caps ? engine.capState_[k] : k < caps + inductors ? engine.indState_[k - caps]
                                                                     : engine.opAmpPole(k - caps - inductors);
    };
    std::vector<double> jacobian((m + transistors) * m), plus(m + transistors);
    for (size_t column = 0; column < m; ++column)
        for (const double side : {1., -1.}) {
            probe.copyStateFrom(base);
            auto values = drives;
            (column < n ? state(probe, column) : values[column == n ? input : firstNet + column - n - 1]) += side * delta;
            const auto& out = probe.step(values, iterations, tolerance);
            for (size_t row = 0; row < m + transistors; ++row) {
                const double value = row < n ? state(probe, row) : row == n ? out[outputIndex]
                                   : row < m ? transistor(out, row - n - 1).first : transistor(out, row - m).second;
                if (side > 0.) plus[row] = value;
                else jacobian[row * m + column] = (plus[row] - value) / (2. * delta);
            }
        }
    std::vector<double> a(n * n), b(n);
    for (size_t i = 0; i < n; ++i) {
        std::copy_n(jacobian.begin() + static_cast<std::ptrdiff_t>(i * m), n, a.begin() + static_cast<std::ptrdiff_t>(i * n));
        b[i] = jacobian[i * m + n];
    }
    const auto row = [&](size_t r) {
        return Tap{{jacobian.begin() + static_cast<std::ptrdiff_t>(r * m), jacobian.begin() + static_cast<std::ptrdiff_t>(r * m + n)},
                   jacobian[r * m + n]};
    };

    // One tap per series op-amp pole, clamped where the op-amp rails, then the output node.
    const auto& opAmps = base.compiled().opamp;
    const auto opAmpTap = [&](size_t index) {
        auto tap = row(caps + inductors + index);
        const double bias = base.opAmpPole(index);
        tap.low = static_cast<float>(base.opAmpModel(index).railLow() - bias);
        tap.high = static_cast<float>(base.opAmpModel(index).railHigh() - bias);
        return tap;
    };
    std::vector<Tap> taps, others;
    for (size_t index = 0; index < opAmps.size(); ++index)
        if (std::ranges::find(series, opAmps[index].name) == series.end()) others.push_back(opAmpTap(index));
    for (const auto& id : series)
        if (const auto found = std::ranges::find(opAmps, id, &wdf::Compiled::CompiledOpAmp::name); found != opAmps.end()) {
            taps.push_back(opAmpTap(static_cast<size_t>(found - opAmps.begin())));
            taps.back().clamp = true;
        }
    // SuperSimple holds eight layers; the op-amps nearest the input keep no clamp.
    if (taps.size() > 7)
        taps.erase(taps.begin(), taps.end() - 7);
    const Tap out{{jacobian.begin() + static_cast<std::ptrdiff_t>(n * m), jacobian.begin() + static_cast<std::ptrdiff_t>(n * m + n)},
                  jacobian[n * m + n]};
    taps.push_back(out);

    // A transistor cuts off at no collector current and saturates near 0.2 V across it.
    std::vector<Tap> stages = others;
    for (size_t q = 0; q < transistors; ++q) {
        const auto [current, vce] = transistor(dc, q);
        stages.push_back(row(n + 1 + q));
        stages.back().low = static_cast<float>(-current);
        stages.back().high = std::numeric_limits<float>::max();
        stages.push_back(row(m + q));
        stages.back().low = static_cast<float>(std::min(.2, vce) - vce);
        stages.back().high = std::numeric_limits<float>::max();
    }
    // Only when it rails before the series op-amps the layers clamp, and within the input's full scale.
    double reach = 0., layered = 0.;
    for (double hz = 20.; hz < std::min(20000., .45 * rate); hz *= 1.35) {
        const auto x = resolvent(a, b, n, std::polar(1., 2. * std::numbers::pi * hz / rate));
        const auto drive = [&](const Tap& tap) { return inputPeak * std::abs(tap.at(x)) / std::max(1e-9, static_cast<double>(std::min(tap.high, -tap.low))); };
        for (const auto& tap : stages) reach = std::max(reach, drive(tap));
        for (size_t t = 0; t + 1 < taps.size(); ++t) layered = std::max(layered, drive(taps[t]));
    }
    if (reach > 1. && reach > layered) {
        auto& loop = model.loop.emplace();
        loop.n = n;
        loop.a.resize(n * n);
        for (size_t i = 0; i < n; ++i)
            for (size_t j = 0; j < n; ++j) loop.a[j * n + i] = a[i * n + j];
        loop.b = b;
        loop.c = out.c;
        loop.d = out.d;
        loop.x.assign(n, 0.);
        loop.next.assign(n, 0.);
        for (size_t index = 0; index < opAmps.size(); ++index) {
            const auto tap = opAmpTap(index);
            loop.poles.push_back({static_cast<double>(caps + inductors + index), tap.low, tap.high});
        }
        for (size_t q = 0; q < transistors; ++q) {
            const size_t column = n + 1 + q;
            const auto &current = stages[others.size() + 2 * q], &vce = stages[others.size() + 2 * q + 1];
            // The current source runs in parallel with the transistor, whichever way the netlist orients it.
            const double sense = jacobian[(m + q) * m + column] < 0. ? 1. : -1.;
            auto& held = loop.nets.emplace_back(Model::Loop::Net{current.c, vce.c, std::vector<double>(n), current.d, vce.d,
                                                                 jacobian[column * m + column] + sense, jacobian[(m + q) * m + column],
                                                                 jacobian[n * m + column], current.low, vce.low, {}, {}});
            for (size_t i = 0; i < n; ++i) held.inject[i] = jacobian[i * m + column];
            for (size_t other = 0; other < transistors; ++other) {
                held.currentBy.push_back(jacobian[(n + 1 + q) * m + n + 1 + other]);
                held.vceBy.push_back(jacobian[(m + q) * m + n + 1 + other]);
            }
        }
        // The clamped loop plays where on full-scale sines it follows the circuit and the plain linear step does not; elsewhere
        // the layers play as before, or Full where they do not split (a failed derivation after a knob move keeps the last one).
        const int samples = static_cast<int>(.05 * rate);
        const std::array<double, 3> tones{100., 1000., 5000.};
        const auto tone = [&](size_t k, int t) { return inputPeak * std::sin(2. * std::numbers::pi * tones[k] * t / rate); };
        std::vector<double> circuitOut;
        for (size_t k = 0; k < tones.size(); ++k) {
            probe.copyStateFrom(base);
            for (int t = 0; t < samples; ++t) {
                auto values = drives;
                values[input] += tone(k, t);
                circuitOut.push_back(probe.step(values, 20, 1e-9)[outputIndex] - model.outputDc);
            }
        }
        const auto follows = [&](Model::Loop played) {
            for (size_t k = 0; k < tones.size(); ++k) {
                double full = 0., lite = 0., fullPeak = 0., litePeak = 0.;
                std::ranges::fill(played.x, 0.);
                for (int t = 0; t < samples; ++t) {
                    const double y = circuitOut[k * static_cast<size_t>(samples) + static_cast<size_t>(t)], l = played.step(tone(k, t));
                    if (2 * t < samples) continue;
                    full += y * y, lite += l * l;
                    fullPeak = std::max(fullPeak, std::abs(y)), litePeak = std::max(litePeak, std::abs(l));
                }
                if (std::abs(10. * std::log10(lite / full)) > .5 || std::abs(20. * std::log10(litePeak / fullPeak)) > 1.) return false;
            }
            return true;
        };
        auto linear = loop;
        linear.poles.clear();
        linear.nets.clear();
        if (!follows(linear) && follows(loop))
            return model;
        model.loop.reset();
    }

    // Layer j runs from tap j-1 to tap j, so its poles are tap j-1's zeros (the circuit's poles for the first).
    // A tap's zeros are the eigenvalues of A - b c / d.
    auto poles = eigenvalues(a, static_cast<int>(n));
    if (poles.empty()) {
        error = "the eigenvalue solve did not converge";
        return std::nullopt;
    }
    Roots from = structural(std::move(poles));
    const Complex z0 = std::polar(1., 2. * std::numbers::pi * 1000. / rate);
    const auto x0 = resolvent(a, b, n, z0);
    Complex fromAt = 1.;
    wdf::json::Value layers(wdf::json::Type::Array);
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
                return std::nullopt;
            }
            continue;  // this op-amp's clamp goes, its layer joins the next
        }
        wdf::json::Value json(wdf::json::Type::Object), biquads(wdf::json::Type::Array);
        for (const auto& s : *layer) {
            wdf::json::Value biquad(wdf::json::Type::Object);
            biquad["b0"] = 1.;
            biquad["b1"] = s.b1;
            biquad["b2"] = s.b2;
            biquad["a1"] = s.a1;
            biquad["a2"] = s.a2;
            biquads.arrVal.push_back(std::move(biquad));
        }
        json["layer_mode"] = tap.clamp ? "rail" : "biquad";
        json["branch_gain"] = std::vector<wdf::json::Value>{0.};
        json["branch_bias"] = std::vector<wdf::json::Value>{0.};
        json["fir_taps"] = std::vector<wdf::json::Value>{std::vector<wdf::json::Value>{0.}};
        json["biquad_sections"] = std::move(biquads);
        json["output_gain"] = gain.real();
        json["rail_low"] = static_cast<double>(tap.low);
        json["rail_high"] = static_cast<double>(tap.high);
        layers.arrVal.push_back(std::move(json));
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
            return std::nullopt;
        }
    }
    // How much sooner the worst op-amp off the series path rails than the first series one, over the band.
    for (double hz = 20.; hz < std::min(20000., .45 * rate); hz *= 1.35) {
        const auto x = resolvent(a, b, n, std::polar(1., 2. * std::numbers::pi * hz / rate));
        const auto drive = [&](const Tap& tap) { return std::abs(tap.at(x)) / std::max(1e-9, static_cast<double>(std::min(tap.high, -tap.low))); };
        double first = 0.;
        for (size_t t = 0; t + 1 < taps.size(); ++t) first = std::max(first, drive(taps[t]));
        for (const auto& tap : others)
            if (first > 0.) model.gyratorRatio = std::max(model.gyratorRatio, drive(tap) / first);
    }

    wdf::json::Value root(wdf::json::Type::Object);
    root["branches"] = 1;
    root["kernel_size"] = 1;
    root["num_layers"] = static_cast<int>(layers.arrVal.size());
    root["layers"] = std::move(layers);
    if (!model.layers.load(root.serialize())) {
        error = "the derived layers did not load";
        return std::nullopt;
    }
    return model;
} catch (const std::exception& e) {
    error = e.what();
    return std::nullopt;
}

double EqLight::Model::Loop::step(double u) noexcept {
    double y = d * u;
    for (size_t i = 0; i < n; ++i) {
        y += c[i] * x[i];
        next[i] = b[i] * u;
    }
    for (size_t j = 0; j < n; ++j)
        for (size_t i = 0; i < n; ++i) next[i] += a[j * n + i] * x[j];
    for (auto& net : nets) {
        net.freeCurrent = net.currentD * u, net.freeVce = net.vceD * u, net.held = 0.;
        for (size_t i = 0; i < n; ++i) net.freeCurrent += net.current[i] * x[i], net.freeVce += net.vce[i] * x[i];
    }
    // Transistors in one stage hold each other, so their currents settle together.
    for (int pass = 0; pass < 8; ++pass)
        for (auto& net : nets) {
            double current = net.freeCurrent, vce = net.freeVce;
            for (size_t q = 0; q < nets.size(); ++q)
                if (&nets[q] != &net) current += net.currentBy[q] * nets[q].held, vce += net.vceBy[q] * nets[q].held;
            net.held = current < net.cutoff ? (net.cutoff - current) / net.currentSelf
                     : vce < net.saturation ? (net.saturation - vce) / net.vceSelf : 0.;
        }
    for (const auto& net : nets) {
        y += net.out * net.held;
        for (size_t i = 0; i < n; ++i) next[i] += net.inject[i] * net.held;
    }
    for (const auto& [state, low, high] : poles)
        next[static_cast<size_t>(state)] = std::clamp(next[static_cast<size_t>(state)], low, high);
    std::swap(x, next);
    return y;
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

std::optional<double> EqLight::process(double inputVolts) noexcept {
    if (fade_ == 0 && hasPending_.load(std::memory_order_acquire))
        if (const std::unique_lock lock(mutex_, std::try_to_lock); lock.owns_lock() && hasPending_.load(std::memory_order_relaxed)) {
            const bool first = !current_;
            std::swap(first ? current_ : next_, pending_);
            hasPending_.store(false, std::memory_order_relaxed);
            fade_ = first ? 0 : next_->fadeSamples;
        }
    if (!current_)
        return std::nullopt;
    const auto play = [&](Model& model) {
        if (model.loop)
            return model.outputDc + model.loop->step(inputVolts - model.inputDc);
        auto sample = static_cast<float>(inputVolts - model.inputDc);
        model.layers.process(&sample, 1);
        return model.outputDc + sample;
    };
    double volts = play(*current_);
    if (fade_ > 0) {
        volts += (1. - static_cast<double>(fade_) / next_->fadeSamples) * (play(*next_) - volts);
        if (--fade_ == 0)
            std::swap(current_, next_);
    }
    return volts;
}

} // namespace livewdf
