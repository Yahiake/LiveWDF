#pragma once

// Calibrate a unit the way its service manual does: a trimmer whose test point
// reads outside the manual's figure is moved until it reads the nominal. A
// trimmer names its test point and figure as "grid -35 ±20% at Bias pot.wiper"
// or "TP-1 12..13 at R18.b". The solve runs with the mains supplies made stiff,
// as a meter on a settled amp reads them.

#include "format/DecimalPoint.h"
#include "format/MainsSupply.h"
#include "format/Unit.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace wdf {

inline bool isTrimmer(const SchematicComponent& part) {
    const auto internal = part.properties.find("internal");
    return (part.type == "pot" || part.type == "varres") && internal != part.properties.end() && internal->second == "true";
}

/// The DC volts at `point` ("part.pin") of the unit.
inline double testPointVolts(const LiveWDFDocument& doc, const Unit& unit, const std::string& point, double fs) {
    const auto dot = point.rfind('.');
    const auto unitDoc = withUnit(doc, unit);
    const auto part = std::ranges::find(unitDoc.components, point.substr(0, dot), &SchematicComponent::id);
    if (part == unitDoc.components.end() || !part->pins.contains(point.substr(dot + 1)))
        throw std::runtime_error("no test point " + point);
    auto circuit = unitDoc.toCircuit();
    replaceMainsSupplies(circuit, unitDoc, fs, true);
    const Engine engine(circuit, fs);
    std::vector<double> nodes, roots;
    const int node = engine.nodeIndex(part->pins.at(point.substr(dot + 1)));
    if (!engine.solveDc(nodes, roots) || node < 0)
        throw std::runtime_error("no DC solution at " + point);
    return nodes[static_cast<size_t>(node)];
}

struct TestPoint {
    std::string name, point, target;
    double nominal, low, high;
};

/// A trimmer's "calibrate" property read as its test point and the manual's figure for it.
inline TestPoint testPoint(const std::string& spec) {
    const auto space = spec.find(' '), at = spec.find(" at "), dots = spec.find(".."), plusMinus = spec.find("±");
    TestPoint tp{spec.substr(0, space), spec.substr(at + 4), spec.substr(space + 1, at - space - 1), 0., 0., 0.};
    const double first = std::stod(toLocalePoint(spec.substr(space + 1)));
    if (dots < at) {
        const double second = std::stod(toLocalePoint(spec.substr(dots + 2)));
        tp.low = std::min(first, second), tp.high = std::max(first, second), tp.nominal = (first + second) / 2.;
        tp.target = spec.substr(space + 1, dots - space - 1) + " to " + spec.substr(dots + 2, at - dots - 2) + " V";
    } else {
        const double tolerance = plusMinus < at ? std::stod(toLocalePoint(spec.substr(plusMinus + 2))) : 0.;
        const double spread = plusMinus < at && spec[at - 1] == '%' ? std::abs(first) * tolerance / 100. : tolerance;
        tp.nominal = first, tp.low = first - spread, tp.high = first + spread;
        tp.target = spec.substr(space + 1, (plusMinus < at ? plusMinus : at) - space - 1);
        tp.target.insert(tp.target.find_last_not_of(' ') + 1, " V");
        if (plusMinus < at)
            tp.target += spec.substr(plusMinus, at - plusMinus);
    }
    return tp;
}

/// The unit with every trimmer that names a test point set to read it, or as near as its travel goes.
inline Unit calibrated(const LiveWDFDocument& doc, Unit unit, double fs) {
    for (const auto& trim : doc.components) {
        const auto spec = trim.properties.find("calibrate");
        if (!isTrimmer(trim) || spec == trim.properties.end())
            continue;
        const auto tp = testPoint(spec->second);
        const auto& point = tp.point;
        if (const double now = testPointVolts(doc, unit, point, fs); now >= tp.low && now <= tp.high)
            continue;
        const double target = tp.nominal;
        const auto key = trim.id + ".pos";
        const double from = unit.set.contains(key) ? unit.set.at(key) : trim.values.at("pos");
        auto& pos = unit.set[key];
        const auto error = [&](double p) { return pos = p, testPointVolts(doc, unit, point, fs) - target; };
        // The test point need not move one way over the whole travel (a bias trimmer can saturate a stage at
        // one end), so the travel is scanned first and the crossing nearest the trimmer's place is taken.
        constexpr int steps = 16;
        std::array<double, steps + 1> errors{};
        for (int i = 0; i <= steps; ++i)
            errors[static_cast<size_t>(i)] = error(double(i) / steps);
        int crossing = -1;
        for (int i = 0; i < steps; ++i)
            if (errors[static_cast<size_t>(i)] * errors[static_cast<size_t>(i) + 1] <= 0.
                && (crossing < 0 || std::abs((i + .5) / steps - from) < std::abs((crossing + .5) / steps - from)))
                crossing = i;
        if (crossing < 0) {
            const auto nearest = std::ranges::min_element(errors, {}, [](double e) { return std::abs(e); }) - errors.begin();
            pos = double(nearest) / steps;
            continue;
        }
        double lo = double(crossing) / steps, hi = double(crossing + 1) / steps, atLo = errors[static_cast<size_t>(crossing)];
        for (int step = 0; step < 12; ++step) {
            const double mid = (lo + hi) / 2., atMid = error(mid);
            if (atMid * atLo > 0.)
                lo = mid, atLo = atMid;
            else
                hi = mid;
        }
        pos = (lo + hi) / 2.;
    }
    return unit;
}

}  // namespace wdf
