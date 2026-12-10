#pragma once

// Calibrate a unit the way its service manual does: move each internal trimmer
// until its test point reads the manual's DC voltage. A trimmer names its test
// point as "-52 at Bias pot.wiper", or a window as "12..13 at R7.wiper" that it
// is only moved into when it reads outside. The solve runs with the mains
// supplies made stiff, as a meter on a settled amp reads them.

#include "format/MainsSupply.h"
#include "format/Unit.h"

#include <algorithm>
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
        auto& pos = unit.set[trim.id + ".pos"];
        const auto error = [&](double p) { return pos = p, testPointVolts(doc, unit, point, fs) - target; };
        double lo = 0., hi = 1., atLo = error(lo);
        if (const double atHi = error(hi); atLo * atHi > 0.) {
            pos = std::abs(atLo) < std::abs(atHi) ? lo : hi;
            continue;
        }
        for (int step = 0; step < 16; ++step) {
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
