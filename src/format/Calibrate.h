#pragma once

// Calibrate a unit the way its service manual does: move each internal trimmer
// until its test point reads the manual's DC voltage. A trimmer names its test
// point as "-52 at Bias pot.wiper", or a window as "12..13 at R7.wiper" that it
// is only moved into when it reads outside. The solve runs with the mains
// supplies made stiff, as a meter on a settled amp reads them.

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

/// The unit with every trimmer that names a test point set to read it, or as near as its travel goes.
inline Unit calibrated(const LiveWDFDocument& doc, Unit unit, double fs) {
    for (const auto& trim : doc.components) {
        const auto spec = trim.properties.find("calibrate");
        if (!isTrimmer(trim) || spec == trim.properties.end())
            continue;
        const auto at = spec->second.find(" at "), dots = spec->second.find("..");
        const double a = std::stod(spec->second), b = dots < at ? std::stod(spec->second.substr(dots + 2)) : a;
        const auto point = spec->second.substr(at + 4);
        const double now = testPointVolts(doc, unit, point, fs), low = std::min(a, b), high = std::max(a, b);
        if (now >= low && now <= high)
            continue;
        const double target = now < low ? low : high;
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
