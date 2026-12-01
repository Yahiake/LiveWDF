#include "EqLight.h"

#include "format/Document.h"
#include "format/Json.h"
#include "wdf/Engine.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <functional>
#include <limits>
#include <map>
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

using Section = EqLight::Biquad;

constexpr size_t maxSections = 16;

// Coincident pole and zero pairs cancel while the error each leaves at its own peak is ~-100 dB.
void cancel(Roots& poles, Roots& zeros) {
    for (auto zero = zeros.begin(); zero != zeros.end();) {
        const auto pole = std::ranges::min_element(poles, {}, [&](Complex p) { return std::abs(p - *zero); });
        if (pole != poles.end() && std::abs(*pole - *zero) <= 1e-12 + 1e-5 * std::abs(1. - std::abs(*pole))) {
            poles.erase(pole);
            zero = zeros.erase(zero);
        } else {
            ++zero;
        }
    }
}

// The biquads with these poles and zeros, after the coincident pairs cancel: none when a pole sits on or outside
// the unit circle or there are too many.
std::optional<std::vector<Section>> sections(Roots poles, Roots zeros) {
    cancel(poles, zeros);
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

using Reading = std::function<double(const wdf::Engine&, const std::vector<double>&)>;

// The step linearised where `base` stands: next states = A states + B_k inputs over the capacitor and inductor
// waves and op-amp poles, and each reading's row of C and D.
struct Linear {
    size_t n = 0;
    std::vector<double> a;
    std::vector<std::vector<double>> b, c, d;
    Tap tap(size_t reading, size_t input) const { return {c[reading], d[reading][input]}; }
    Complex at(const Tap& tap, size_t input, Complex z) const { return tap.at(resolvent(a, b[input], n, z)); }
};

// Tight enough that the central differences carry the solve's error far under -84 dB.
constexpr int iterations = 100;
constexpr double tolerance = 1e-13, delta = 1e-6;

Linear linearise(const wdf::Engine& base, wdf::Engine& probe, const std::vector<double>& sources,
                 const std::vector<size_t>& inputs, const std::vector<Reading>& readings) {
    const size_t caps = base.capState_.size(), inductors = base.indState_.size();
    Linear out;
    const size_t n = out.n = caps + inductors + static_cast<size_t>(base.opAmpCount());
    const size_t columns = n + inputs.size(), rows = n + readings.size();
    const auto state = [&](wdf::Engine& engine, size_t k) -> double& {
        return k < caps ? engine.capState_[k] : k < caps + inductors ? engine.indState_[k - caps]
                                                                     : engine.opAmpPole(k - caps - inductors);
    };
    std::vector<double> jacobian(rows * columns), plus(rows);
    for (size_t column = 0; column < columns; ++column)
        for (const double side : {1., -1.}) {
            probe.copyStateFrom(base);
            auto values = sources;
            (column < n ? state(probe, column) : values[inputs[column - n]]) += side * delta;
            const auto& nodes = probe.step(values, iterations, tolerance);
            for (size_t row = 0; row < rows; ++row) {
                const double value = row < n ? state(probe, row) : readings[row - n](probe, nodes);
                if (side > 0.) plus[row] = value;
                else jacobian[row * columns + column] = (plus[row] - value) / (2. * delta);
            }
        }
    const auto entry = [&](size_t row, size_t column) { return jacobian[row * columns + column]; };
    out.a.resize(n * n);
    for (size_t i = 0; i < n; ++i)
        for (size_t j = 0; j < n; ++j) out.a[i * n + j] = entry(i, j);
    for (size_t k = 0; k < inputs.size(); ++k) {
        auto& b = out.b.emplace_back(n);
        for (size_t i = 0; i < n; ++i) b[i] = entry(i, n + k);
    }
    for (size_t r = n; r < rows; ++r) {
        auto& c = out.c.emplace_back(n);
        for (size_t j = 0; j < n; ++j) c[j] = entry(r, j);
        auto& d = out.d.emplace_back();
        for (size_t k = 0; k < inputs.size(); ++k) d.push_back(entry(r, n + k));
    }
    return out;
}

// A tap's zeros are the eigenvalues of A - b c / d.
std::optional<Roots> zerosOf(const Linear& linear, size_t input, const Tap& tap) {
    if (!(std::abs(tap.d) > 0.))
        return std::nullopt;
    auto shifted = linear.a;
    for (size_t i = 0; i < linear.n; ++i)
        for (size_t j = 0; j < linear.n; ++j) shifted[i * linear.n + j] -= linear.b[input][i] * tap.c[j] / tap.d;
    auto roots = eigenvalues(std::move(shifted), static_cast<int>(linear.n));
    if (roots.empty())
        return std::nullopt;
    return structural(std::move(roots));
}

struct Derived {
    std::vector<Section> sections;
    double gain = 1.;
};

// The filter from one tap to the next: the first tap's zeros become its poles, and the gain matches at z0.
std::optional<Derived> between(const Roots& poles, Complex poleAt, const Roots& zeros, Complex zeroAt, Complex z0) {
    auto layer = sections(poles, zeros);
    if (!layer)
        return std::nullopt;
    const Complex gain = zeroAt / poleAt / response(*layer, z0);
    if (std::abs(gain.imag()) > 1e-4 * std::abs(gain))
        return std::nullopt;
    return Derived{std::move(*layer), gain.real()};
}

EqLight::Cascade cascade(const Derived& derived) {
    return {derived.sections, derived.gain};
}

// Below their clamps the derived filters must be the circuit itself; anything else plays Full.
bool matches(const std::string& what, const std::function<Complex(Complex)>& derived, const Linear& linear, size_t input,
             const Tap& tap, double rate, std::string& error) {
    for (const double hz : {30., 300., 3000., 15000.}) {
        const Complex z = std::polar(1., 2. * std::numbers::pi * std::min(hz, .45 * rate) / rate);
        const Complex mine = derived(z), exact = linear.at(tap, input, z);
        if (std::abs(mine - exact) > 1e-4 * std::abs(exact) + 1e-9) {
            error = what + " miss the circuit by " + std::to_string(20. * std::log10(std::abs(mine - exact) / std::abs(exact)))
                + " dB at " + std::to_string(static_cast<int>(hz)) + " Hz";
            return false;
        }
    }
    return true;
}

wdf::json::Value layerJson(const std::vector<Section>& sections, double gain, const char* mode) {
    wdf::json::Value json(wdf::json::Type::Object), biquads(wdf::json::Type::Array);
    for (const auto& s : sections) {
        wdf::json::Value biquad(wdf::json::Type::Object);
        biquad["b0"] = 1.;
        biquad["b1"] = s.b1;
        biquad["b2"] = s.b2;
        biquad["a1"] = s.a1;
        biquad["a2"] = s.a2;
        biquads.arrVal.push_back(std::move(biquad));
    }
    json["layer_mode"] = mode;
    json["branch_gain"] = std::vector<wdf::json::Value>{0.};
    json["branch_bias"] = std::vector<wdf::json::Value>{0.};
    json["fir_taps"] = std::vector<wdf::json::Value>{std::vector<wdf::json::Value>{0.}};
    json["biquad_sections"] = std::move(biquads);
    json["output_gain"] = gain;
    return json;
}

double conductance(EqLight::Model& model, double volts) noexcept {
    if (model.element == EqLight::Model::Element::jfet)
        return model.jfet.evaluate(volts, 0.).did_ds;
    double sum = 0.;
    for (auto& cell : model.cells) {
        const double target = cell.law.targetConductance(volts, cell.darkOhms);
        cell.conductance += (target > cell.conductance ? cell.attack : cell.release) * (target - cell.conductance);
        sum += cell.conductance;
    }
    return sum;
}

} // namespace

std::optional<EqLight::Plan> EqLight::plan(const wdf::LiveWDFDocument& doc, const std::string& senseNet, std::string& error) {
    using Kind = Plan::Point::Kind;
    const auto supply = [](const wdf::SchematicComponent& part) { return part.type == "rail" || part.type == "gnd"; };
    std::set<std::string> supplies{doc.groundNode};
    for (const auto& part : doc.components)
        if (supply(part))
            for (const auto& pin : part.pins) supplies.insert(pin.second);
    // The nets the input reaches without crossing `cut`; rails and ground carry no signal.
    const auto reach = [&](const std::string& cut) {
        std::set<std::string> seen{doc.inputNet()};
        for (bool grew = true; grew;) {
            grew = false;
            for (const auto& part : doc.components)
                if (!supply(part) && std::ranges::any_of(part.pins, [&](const auto& pin) { return seen.contains(pin.second); }))
                    for (const auto& pin : part.pins)
                        if (pin.second != cut && !supplies.contains(pin.second))
                            grew |= seen.insert(pin.second).second;
        }
        return seen;
    };
    const auto pin = [](const wdf::SchematicComponent& part, const std::string& name) {
        const auto found = part.pins.find(name);
        return found != part.pins.end() ? found->second : std::string{};
    };
    const bool dynamics = !senseNet.empty();
    Plan plan;
    if (dynamics) {
        for (const auto& part : doc.components)
            if (part.type == "photores" || part.type == "vca")
                plan.element.push_back(part.id);
        if (plan.element.empty())
            for (const auto& part : doc.components)
                if (part.type == "jfet" && (supplies.contains(pin(part, "drain")) || supplies.contains(pin(part, "source"))))
                    plan.element.push_back(part.id);
    }
    std::vector<std::pair<size_t, Plan::Point>> points;
    // A stage leaves at its plate, collector, drain or output, or at its follower pin while that one sits on a rail.
    const std::map<std::string, std::pair<std::string, std::string>> outputs{
        {"opamp", {"out", "out"}}, {"triode", {"plate", "cathode"}}, {"pentode", {"plate", "cathode"}},
        {"bjt", {"collector", "emitter"}}, {"jfet", {"drain", "source"}}, {"mosfet", {"drain", "source"}}};
    for (const auto& part : doc.components) {
        const auto stage = outputs.find(part.type);
        if (stage == outputs.end() || (!dynamics && part.type != "opamp") || std::ranges::find(plan.element, part.id) != plan.element.end())
            continue;
        auto net = pin(part, stage->second.first);
        if (supplies.contains(net))
            net = pin(part, stage->second.second);
        if (!net.empty() && !supplies.contains(net))
            if (const auto reached = reach(net); !reached.contains(doc.outputNet()))
                points.emplace_back(reached.size(), Plan::Point{Kind::stage, part.id, net});
    }
    if (dynamics) {
        // A shunt element joins one net to a rail; a VCA hands the signal on at its output.
        const std::map<std::string, std::vector<std::string>> signalPins{{"photores", {"a", "b"}}, {"jfet", {"drain", "source"}}, {"vca", {"out"}}};
        std::set<std::string> nets, types;
        for (const auto& id : plan.element) {
            const auto& part = *std::ranges::find(doc.components, id, &wdf::SchematicComponent::id);
            types.insert(part.type);
            for (const auto& name : signalPins.at(part.type))
                if (const auto net = pin(part, name); !supplies.contains(net))
                    nets.insert(net);
        }
        const bool vca = types.contains("vca");
        if (nets.size() != 1 || (vca && plan.element.size() != 1)) {
            error = "the gain element is neither one shunt nor one VCA";
            return std::nullopt;
        }
        const auto reached = reach(*nets.begin());
        if (reached.contains(doc.outputNet())) {
            error = "the signal passes the gain element by";
            return std::nullopt;
        }
        points.emplace_back(reached.size(), Plan::Point{vca ? Kind::vca : Kind::shunt, plan.element.front(), *nets.begin()});
        size_t after = 0;
        for (const auto& [size, point] : points)
            if (!reach(point.net).contains(senseNet))
                after = std::max(after, size);
        points.emplace_back(after, Plan::Point{Kind::sense, "", senseNet});
    }
    std::ranges::stable_sort(points, {}, [](const auto& point) { return point.first; });
    for (auto& point : points) plan.points.push_back(std::move(point.second));
    return plan;
}

std::optional<EqLight::Model> EqLight::derive(const wdf::Circuit& circuit, double rate, const Moves& pots,
                                               const Moves& varRes, const Moves& resistors,
                                               const std::vector<double>& sources, size_t input, int output,
                                               const Plan& plan, int control, std::string& error) try {
    using Kind = Plan::Point::Kind;
    wdf::Engine base(circuit, rate), probe(circuit, rate);
    const auto settle = [&](wdf::Engine& engine) { return engine.setParametersByIndex(pots, varRes, resistors) && (engine.reset(), true); };
    if (!settle(base) || !settle(probe)) {
        error = "the knob settings did not apply";
        return std::nullopt;
    }
    Model model;
    model.inputDc = sources[input];
    const auto nodes = base.step(sources, iterations, tolerance);
    model.fadeSamples = std::max(1, static_cast<int>(std::lround(.01 * rate)));
    const auto volts = [](int index) -> Reading {
        return [index](const wdf::Engine&, const std::vector<double>& v) { return index >= 0 ? v[static_cast<size_t>(index)] : 0.; };
    };
    const auto across = [&](const std::string& positive, const std::string& negative) -> Reading {
        return [p = volts(base.nodeIndex(positive)), m = volts(base.nodeIndex(negative))](const wdf::Engine& e, const std::vector<double>& v) {
            return p(e, v) - m(e, v);
        };
    };

    // The gain element, and the port its control voltage reads.
    Reading port;
    for (const auto& id : plan.element) {
        if (const auto res = std::ranges::find(circuit.ctrlRes, id, &wdf::ControlledRes::name); res != circuit.ctrlRes.end()) {
            const int index = base.controlledResistorIndexByName(id);
            if (res->photo) {
                const auto mix = [&](double seconds) { return -std::expm1(-1. / (rate * seconds)); };
                model.element = Model::Element::cells;
                model.cells.push_back({*res->photo, res->initialOhms, mix(res->photo->attackSeconds), mix(res->photo->releaseSeconds),
                                       1. / base.controlledResistanceValues()[static_cast<size_t>(index)]});
                model.conductance += model.cells.back().conductance;
                port = across(res->photo->sensePos, res->photo->senseNeg);
            } else if (res->vca) {
                model.element = Model::Element::vca;
                model.vca = *res->vca;
                // At rest a gate is closed, which leaves no path to derive; the layers are taken at unity gain.
                base.setControlledResistance(index, res->initialOhms * res->vca->initialGain());
                port = across(res->vca->control, res->vca->reference);
            }
        } else if (const auto fet = std::ranges::find(circuit.jfet, id, &wdf::Jfet::name); fet != circuit.jfet.end()) {
            model.element = Model::Element::jfet;
            model.jfet = fet->model;
            port = across(fet->g, fet->s);
        }
    }
    if (!plan.element.empty() && (!port || control < 0)) {
        error = "the gain element has no control";
        return std::nullopt;
    }

    // One tap per series stage, an op-amp at its pole and clamped where it rails, any other at its output node.
    struct Point {
        Kind kind;
        size_t reading = 0;
        bool clamp = false;
        float low = 0.f, high = 0.f;
    };
    std::vector<Reading> readings{volts(output)};
    std::vector<Point> points, others;
    const auto& opAmps = base.compiled().opamp;
    const auto opAmpPoint = [&](size_t index) {
        readings.push_back([index](const wdf::Engine& e, const std::vector<double>&) { return e.opAmpPole(index); });
        const double bias = base.opAmpPole(index);
        return Point{Kind::stage, readings.size() - 1, true, static_cast<float>(base.opAmpModel(index).railLow() - bias),
                     static_cast<float>(base.opAmpModel(index).railHigh() - bias)};
    };
    for (size_t index = 0; index < opAmps.size(); ++index)
        if (std::ranges::none_of(plan.points, [&](const auto& point) { return point.part == opAmps[index].name; }))
            others.push_back(opAmpPoint(index));
    for (const auto& point : plan.points) {
        if (const auto found = std::ranges::find(opAmps, point.part, &wdf::Compiled::CompiledOpAmp::name); point.kind == Kind::stage && found != opAmps.end()) {
            points.push_back(opAmpPoint(static_cast<size_t>(found - opAmps.begin())));
            continue;
        }
        if (point.kind != Kind::vca)
            readings.push_back(volts(base.nodeIndex(point.net)));
        points.push_back({point.kind, readings.size() - 1});
    }
    // SuperSimple holds eight layers; the stages nearest the input close none.
    for (auto stages = std::ranges::count(points, Kind::stage, &Point::kind); stages > 7; --stages)
        points.erase(std::ranges::find(points, Kind::stage, &Point::kind));
    const size_t controlReading = readings.size();
    std::vector<size_t> inputs{input};
    if (port) {
        readings.push_back(port);
        inputs.push_back(static_cast<size_t>(control));
        model.railDc = sources[static_cast<size_t>(control)];
        model.controlDc = port(base, nodes);
        if (model.element == Model::Element::jfet)
            model.conductance = model.jfet.evaluate(model.controlDc, 0.).did_ds;
    }
    model.outputDc = nodes[static_cast<size_t>(output)];
    const Linear linear = linearise(base, probe, sources, inputs, readings);
    const size_t n = linear.n;

    // Layer j runs from tap j-1 to tap j, so its poles are tap j-1's zeros (the circuit's poles for the first).
    const auto poles = eigenvalues(linear.a, static_cast<int>(n));
    if (poles.empty()) {
        error = "the eigenvalue solve did not converge";
        return std::nullopt;
    }
    const Roots circuitPoles = structural(poles);
    Roots from = circuitPoles;
    const Complex z0 = std::polar(1., 2. * std::numbers::pi * 1000. / rate);
    const auto x0 = resolvent(linear.a, linear.b[0], n, z0);
    Complex fromAt = 1.;
    struct Emitted {
        Derived layer;
        Point point;
        bool after;
        Roots poles, zeros;
    };
    std::vector<Emitted> emitted;
    bool after = false;
    size_t senseFrom = 0, senseReading = 0;
    for (size_t i = 0; i <= points.size(); ++i) {
        const bool last = i == points.size();
        // The output closes the last layer, unclipped like the shunt node.
        const Point point = last ? Point{Kind::shunt} : points[i];
        if (point.kind == Kind::vca) {
            after = true;
            continue;
        }
        const auto tap = linear.tap(point.reading, 0);
        const auto zeros = zerosOf(linear, 0, tap);
        auto layer = zeros ? between(from, fromAt, *zeros, tap.at(x0), z0) : std::nullopt;
        if (point.kind == Kind::sense) {
            if (!layer) {
                error = "the sense pin does not branch off as a stable filter";
                return std::nullopt;
            }
            model.sense = cascade(*layer);
            model.senseDc = readings[point.reading](base, nodes);
            model.senseAfter = after;
            model.senseLayer = static_cast<int>(std::ranges::count(emitted, after, &Emitted::after)) - 1;
            senseFrom = emitted.size();
            senseReading = point.reading;
            continue;
        }
        if (!layer) {
            if (last || point.kind == Kind::shunt) {
                error = last ? "the output does not split into stable layers" : "the gain element's node does not split into stable layers";
                return std::nullopt;
            }
            continue;  // this stage's clip goes, its layer joins the next
        }
        emitted.push_back({std::move(*layer), point, after, from, *zeros});
        from = *zeros;
        fromAt = tap.at(x0);
        after |= point.kind == Kind::shunt;
    }

    const auto through = [&](size_t count, Complex z) {
        Complex h = 1.;
        for (size_t e = 0; e < count; ++e) h *= emitted[e].layer.gain * response(emitted[e].layer.sections, z);
        return h;
    };
    if (!matches("the derived layers", [&](Complex z) { return through(emitted.size(), z); }, linear, 0, linear.tap(0, 0), rate, error))
        return std::nullopt;
    if (senseReading > 0
        && !matches("the sense branch", [&](Complex z) { return through(senseFrom, z) * model.sense.gain * response(model.sense.sections, z); },
                    linear, 0, linear.tap(senseReading, 0), rate, error))
        return std::nullopt;
    if (port) {
        const auto tap = linear.tap(controlReading, 1);
        const auto zeros = zerosOf(linear, 1, tap);
        const auto layer = zeros ? between(circuitPoles, 1., *zeros, linear.at(tap, 1, z0), z0) : std::nullopt;
        if (!layer) {
            error = "the control path does not split into stable sections";
            return std::nullopt;
        }
        model.control = cascade(*layer);
        if (!matches("the control path", [&](Complex z) { return layer->gain * response(layer->sections, z); }, linear, 1, tap, rate, error))
            return std::nullopt;
    }

    // A shunt element's change of conductance draws current from its node through the impedance the rest of the
    // network shows there, found by a current source on the node.
    if (const auto shunt = std::ranges::find(plan.points, Kind::shunt, &Plan::Point::kind); shunt != plan.points.end()) {
        auto injected = circuit;
        injected.addIsrc(shunt->net, "0", 0., 0., {}, "LIGHT_PORT");
        wdf::Engine portBase(injected, rate), portProbe(injected, rate);
        if (!settle(portBase) || !settle(portProbe)) {
            error = "the knob settings did not apply";
            return std::nullopt;
        }
        auto values = sources;
        values.resize(circuit.src.size());
        for (const auto& source : injected.isrc) values.push_back(source.dc);
        portBase.step(values, iterations, tolerance);
        const auto impedance = linearise(portBase, portProbe, values, {values.size() - 1}, {volts(portBase.nodeIndex(shunt->net))});
        const auto tap = impedance.tap(0, 0);
        const auto zeros = zerosOf(impedance, 0, tap);
        const auto all = eigenvalues(impedance.a, static_cast<int>(impedance.n));
        const auto layer = zeros && !all.empty() ? between(structural(all), 1., *zeros, impedance.at(tap, 0, z0), z0) : std::nullopt;
        if (!layer) {
            error = "the gain element's node impedance does not split into stable sections";
            return std::nullopt;
        }
        if (!matches("the node impedance's sections", [&](Complex z) { return layer->gain * response(layer->sections, z); }, impedance, 0, tap, rate, error))
            return std::nullopt;
        model.port = cascade(*layer);
        // Whichever way the source counts its current, the impedance is passive.
        if (impedance.at(tap, 0, z0).real() < 0.)
            model.port.gain = -model.port.gain;
    }

    // How much sooner the worst op-amp off the series path rails than the first series one, over the band.
    for (double hz = 20.; hz < std::min(20000., .45 * rate); hz *= 1.35) {
        const auto x = resolvent(linear.a, linear.b[0], n, std::polar(1., 2. * std::numbers::pi * hz / rate));
        const auto drive = [&](const Point& point) {
            return std::abs(linear.tap(point.reading, 0).at(x)) / std::max(1e-9, static_cast<double>(std::min(point.high, -point.low)));
        };
        double first = 0.;
        for (const auto& point : points)
            if (point.clamp) first = std::max(first, drive(point));
        for (const auto& point : others)
            if (first > 0.) model.gyratorRatio = std::max(model.gyratorRatio, drive(point) / first);
    }

    // A stage's static curve at its operating point: one step from there with the input moved by u, so the
    // capacitors hold the bias. Its linear drive is what the tap before it measured times its layer's gain.
    const auto curved = [](const Emitted& e) { return e.point.kind == Kind::stage && !e.point.clamp; };
    std::vector<std::vector<std::pair<double, double>>> curves(emitted.size());
    if (std::ranges::any_of(emitted, curved)) {
        std::vector<double> rest(readings.size());
        for (const double side : {1., -1.})
            for (int k = -1; k <= 20; ++k) {
                const double u = k < 0 ? 0. : side * 1e-3 * std::pow(10., k / 4.);
                probe.copyStateFrom(base);
                auto values = sources;
                values[input] += u;
                const auto& swept = probe.step(values, iterations, 1e-9);
                if (!probe.lastConverged() || probe.lastStateRejected())
                    break;
                if (k < 0) {
                    for (size_t r = 0; r < readings.size(); ++r) rest[r] = readings[r](probe, swept);
                    continue;
                }
                double drive = u;
                for (size_t e = 0; e < emitted.size(); ++e) {
                    const double swing = readings[emitted[e].point.reading](probe, swept) - rest[emitted[e].point.reading];
                    curves[e].emplace_back(emitted[e].layer.gain * drive, swing);
                    drive = swing;
                }
            }
    }

    std::array<wdf::json::Value, 2> layers{wdf::json::Value(wdf::json::Type::Array), wdf::json::Value(wdf::json::Type::Array)};
    for (size_t e = 0; e < emitted.size(); ++e) {
        const auto& [layer, point, later, layerPoles, layerZeros] = emitted[e];
        auto& curve = curves[e];
        curve.emplace_back(0., 0.);
        std::ranges::sort(curve);
        curve.erase(std::unique(curve.begin(), curve.end(), [](const auto& kept, const auto& next) { return !(next.first > kept.first); }),
                    curve.end());
        const bool shaped = curved(emitted[e]) && curve.size() >= 3;
        auto json = layerJson(layer.sections, layer.gain, point.clamp ? "rail" : shaped ? "curve" : "biquad");
        json["rail_low"] = static_cast<double>(point.low);
        json["rail_high"] = static_cast<double>(point.high);
        if (shaped) {
            std::vector<wdf::json::Value> xs, ys;
            for (const auto& [x, y] : curve) {
                xs.emplace_back(x);
                ys.emplace_back(y);
            }
            json["curve_x"] = std::move(xs);
            json["curve_y"] = std::move(ys);
            // A bypassed cathode or emitter resistor: the shelf's zero and pole give the bypass capacitor's time
            // constant and the feedback it holds back at DC, which the stage's clipped excess now drives.
            auto shelfPoles = layerPoles, shelfZeros = layerZeros;
            cancel(shelfPoles, shelfZeros);
            const auto largest = [](const Roots& roots, double below) {
                double best = 0.;
                for (const auto r : roots)
                    if (!(std::abs(r.imag()) > 0.) && r.real() > best && r.real() < below) best = r.real();
                return best;
            };
            const double zero = largest(shelfZeros, 1.), pole = largest(shelfPoles, zero);
            if (pole > 0.) {
                json["bias_mix"] = 1. - zero;
                json["bias_loop"] = std::log(pole) / std::log(zero) - 1.;
            }
        }
        layers[later ? 1 : 0].arrVal.push_back(std::move(json));
    }
    for (size_t segment = 0; segment < (model.element == Model::Element::none ? 1u : 2u); ++segment) {
        if (layers[segment].arrVal.empty())
            layers[segment].arrVal.push_back(layerJson({Section{}}, 1., "biquad"));
        wdf::json::Value root(wdf::json::Type::Object);
        root["branches"] = 1;
        root["kernel_size"] = 1;
        root["num_layers"] = static_cast<int>(layers[segment].arrVal.size());
        root["layers"] = std::move(layers[segment]);
        if (!(segment == 0 ? model.layers : model.after).load(root.serialize())) {
            error = "the derived layers did not load";
            return std::nullopt;
        }
    }
    (model.senseAfter ? model.after : model.layers).tapLayer = model.senseLayer;
    return model;
} catch (const std::exception& e) {
    error = e.what();
    return std::nullopt;
}

double EqLight::Cascade::memory() const noexcept {
    double sum = 0.;
    for (const auto& s : sections) sum += s.z1;
    return gain * sum;
}

double EqLight::Cascade::process(double input) noexcept {
    for (auto& s : sections) {
        const double output = input + s.z1;
        s.z1 = s.b1 * input - s.a1 * output + s.z2;
        s.z2 = s.b2 * input - s.a2 * output;
        input = output;
    }
    return gain * input;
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

std::optional<double> EqLight::process(double inputVolts, double controlVolts) noexcept {
    if (fade_ == 0 && hasPending_.load(std::memory_order_acquire))
        if (const std::unique_lock lock(mutex_, std::try_to_lock); lock.owns_lock() && hasPending_.load(std::memory_order_relaxed)) {
            const bool first = !current_;
            std::swap(first ? current_ : next_, pending_);
            hasPending_.store(false, std::memory_order_relaxed);
            fade_ = first ? 0 : next_->fadeSamples;
            // The photocells keep their light across a new derivation.
            if (!first)
                for (size_t c = 0; c < std::min(next_->cells.size(), current_->cells.size()); ++c)
                    next_->cells[c].conductance = current_->cells[c].conductance;
        }
    if (!current_)
        return std::nullopt;
    const auto play = [&](Model& model) {
        auto sample = static_cast<float>(inputVolts - model.inputDc);
        const double input = sample;
        model.layers.process(&sample, 1);
        if (model.element == Model::Element::none)
            return model.outputDc + sample;
        const double drive = model.controlDc + model.control.process(controlVolts - model.railDc);
        double volts = sample;
        if (model.element == Model::Element::vca) {
            volts *= model.vca.normalizedGain(drive);
        } else {
            const double change = conductance(model, drive) - model.conductance;
            volts = (volts - model.port.memory()) / (1. + change * model.port.gain);
            model.port.process(change * volts);
        }
        auto output = static_cast<float>(volts);
        model.after.process(&output, 1);
        const double branch = model.senseLayer >= 0 ? (model.senseAfter ? model.after : model.layers).tapped
                                                     : model.senseAfter ? volts : input;
        model.senseVolts = model.senseDc + model.sense.process(branch);
        return model.outputDc + output;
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
