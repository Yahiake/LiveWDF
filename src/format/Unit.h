#pragma once

// A unit: one real build of a drawn device, its parts drawn inside the tolerances the document grades them with.
// Format and draw: ~/Documents/livewdf-design/unit-variation.md; other tools reproduce the draw bit for bit.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <numbers>
#include <optional>
#include <string>

#include "devices/Bjt.h"
#include "devices/Diode.h"
#include "devices/QuadricTriode.h"
#include "format/DecimalPoint.h"
#include "format/Document.h"
#include "format/Json.h"

namespace wdf {

struct Unit {
    std::uint64_t serial = 0;              // 0: every part as drawn
    std::map<std::string, double> set;     // "part.param" -> pinned value
    double temperature = kNominalCelsius;

    bool drawn() const { return serial == 0 && set.empty(); }
    bool ideal() const { return drawn() && temperature == kNominalCelsius; }

    static Unit parse(const std::string& text) {
        json::Value root;
        std::string error;
        if (!json::Value::parse(text, root, error))
            return {};
        Unit unit;
        const auto& serial = root.isObject() ? root["serial"] : root;
        unit.serial = serial.isNumber() && serial.numVal >= 1. ? static_cast<std::uint64_t>(std::min(serial.numVal, 0x1p53)) : 0;
        for (const auto& [key, value] : root["set"].objVal)
            if (value.isNumber())
                unit.set[key] = value.numVal;
        unit.temperature = std::clamp(root["temperature"].asDouble(kNominalCelsius), 0., 60.);
        return unit;
    }

    std::string toJson() const {
        json::Value root(json::Type::Object), pins(json::Type::Object);
        root["serial"] = static_cast<double>(serial);
        for (const auto& [key, value] : set)
            pins[key] = value;
        if (!set.empty())
            root["set"] = std::move(pins);
        if (temperature != kNominalCelsius)
            root["temperature"] = temperature;
        auto text = root.serialize(0);
        std::erase(text, '\n');
        return text;
    }
};

namespace unit_draw {

inline std::uint64_t fnv1a(const std::string& text) {
    std::uint64_t h = 14695981039346656037ull;
    for (const char c : text)
        h = (h ^ static_cast<unsigned char>(c)) * 1099511628211ull;
    return h;
}

struct Stream {
    std::uint64_t state;
    double next() {
        std::uint64_t z = (state += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return static_cast<double>((z ^ (z >> 31)) >> 11) * 0x1.0p-53;
    }
};

/// A tolerance spec, `5%`, `-20%/+80%` or `45..165`, then `gauss3` (default), `gauss2` or `unif`.
struct Spec {
    double lo = 0., hi = 0.;
    bool relative = true;
    double sigmas = 3.;  // 0: uniform

    static std::optional<Spec> parse(const std::string& text) {
        Spec spec;
        char range[64] = {}, dist[16] = {};
        if (std::sscanf(text.c_str(), "%63s %15s", range, dist) < 1)
            return std::nullopt;
        const std::string r = range, d = dist;
        if (const auto dots = r.find(".."); dots != std::string::npos) {
            spec.relative = false;
            spec.lo = std::atof(toLocalePoint(r.substr(0, dots)).c_str());
            spec.hi = std::atof(toLocalePoint(r.substr(dots + 2)).c_str());
        } else if (const auto slash = r.find('/'); slash != std::string::npos) {
            spec.lo = std::atof(toLocalePoint(r.substr(0, slash)).c_str()) / 100.;
            spec.hi = std::atof(toLocalePoint(r.substr(slash + 1)).c_str()) / 100.;
        } else {
            spec.hi = std::abs(std::atof(toLocalePoint(r).c_str())) / 100.;
            spec.lo = -spec.hi;
        }
        spec.sigmas = d == "unif" ? 0. : d == "gauss2" ? 2. : 3.;
        if (!(spec.hi > spec.lo) || (spec.relative && r.find('%') == std::string::npos))
            return std::nullopt;
        return spec;
    }

    double draw(const std::string& key, double nominal) const {
        Stream stream{fnv1a(key)};
        double x = 0.;
        if (sigmas <= 0.)
            x = 2. * stream.next() - 1.;
        else
            do {
                const double u1 = 1. - stream.next(), u2 = stream.next();
                x = std::sqrt(-2. * std::log(u1)) * std::cos(2. * std::numbers::pi * u2) / sigmas;
            } while (std::abs(x) > 1.);
        const double mid = (lo + hi) / 2., half = (hi - lo) / 2.;
        return relative ? nominal * (1. + mid + half * x) : mid + half * x;
    }
};

}  // namespace unit_draw

/// A part parameter a unit draws, with this serial's draw (the drawing for serial 0). hfe, ia and vf are factors.
/// A parameter without a tolerance has a zero-width spec: every change of it is a mod.
struct GradedParam {
    unit_draw::Spec spec;
    double nominal = 1., draw = 1.;
    double lo() const { return spec.relative ? nominal * (1. + spec.lo) : spec.lo; }
    double hi() const { return spec.relative ? nominal * (1. + spec.hi) : spec.hi; }
    bool toleranced() const { return spec.hi > spec.lo; }
    bool mod(double value) const { return value < lo() - 1e-9 * nominal || value > hi() + 1e-9 * nominal; }
};

inline bool isFactor(const std::string& param) { return param == "hfe" || param == "ia" || param == "vf"; }

inline std::string mainParam(const std::string& type) {
    return type == "pot" ? "totalR" : type == "varres" ? "maxR" : type == "bjt" ? "hfe" : type == "triode" ? "ia" : type == "diode" ? "vf" : "value";
}

inline std::map<std::string, GradedParam> gradedParams(const LiveWDFDocument& drawn, const SchematicComponent& part, std::uint64_t serial) {
    std::map<std::string, std::string> specs;
    if (const auto it = drawn.tolerances.find(part.type); it != drawn.tolerances.end())
        specs[mainParam(part.type)] = it->second;
    for (const auto& [key, spec] : drawn.tolerances)
        if (key.starts_with(part.type + '.'))
            specs[key.substr(part.type.size() + 1)] = spec;
    for (const auto& [key, spec] : part.properties)
        if (key == "tol" || key.starts_with("tol."))
            specs[key == "tol" ? mainParam(part.type) : key.substr(4)] = spec;
    const auto group = part.properties.contains("match") ? part.properties.at("match") : part.id;
    std::map<std::string, GradedParam> graded;
    for (const auto& [param, text] : specs) {
        const bool factor = isFactor(param);
        const auto spec = unit_draw::Spec::parse(text);
        if (!spec || !(factor || part.values.contains(param)))
            continue;
        const double nominal = factor ? 1. : part.values.at(param);
        graded[param] = {*spec, nominal, serial != 0 ? spec->draw(std::to_string(serial) + ':' + group + ':' + param, nominal) : nominal};
    }
    return graded;
}

/// What a unit may pin on a part: its graded parameters, else the main value of a passive part, transistor, tube or diode.
inline std::map<std::string, GradedParam> pinnableParams(const LiveWDFDocument& drawn, const SchematicComponent& part, std::uint64_t serial) {
    auto params = gradedParams(drawn, part, serial);
    const auto main = mainParam(part.type);
    const bool pinnable = part.type == "res" || part.type == "cap" || part.type == "ind" || part.type == "pot" || part.type == "varres" || isFactor(main);
    if (params.empty() && pinnable && (isFactor(main) || part.values.contains(main))) {
        const double nominal = isFactor(main) ? 1. : part.values.at(main);
        params[main] = {{}, nominal, nominal};
    }
    std::erase_if(params, [](const auto& entry) { return !(entry.second.nominal > 0.); });
    return params;
}

/// The unit with every pinnable value within what the solver can take: a tenth to ten times the drawing, a quarter to
/// four times for a factor.
inline Unit limited(const LiveWDFDocument& drawn, Unit unit) {
    for (const auto& part : drawn.components)
        for (const auto& [param, graded] : pinnableParams(drawn, part, 0))
            if (const auto pin = unit.set.find(part.id + '.' + param); pin != unit.set.end()) {
                const double wide = isFactor(param) ? 4. : 10.;
                pin->second = std::clamp(pin->second, graded.nominal / wide, graded.nominal * wide);
            }
    return unit;
}

/// The document as one unit of it plays. Ideal returns the drawn document untouched.
inline LiveWDFDocument withUnit(const LiveWDFDocument& drawn, const Unit& unit) {
    if (unit.ideal())
        return drawn;
    LiveWDFDocument doc = drawn;
    for (auto& part : doc.components) {
        std::map<std::string, double> targets;  // a value, or a factor for hfe, ia and vf
        for (const auto& [param, graded] : unit.serial != 0 ? gradedParams(drawn, part, unit.serial) : std::map<std::string, GradedParam>{})
            targets[param] = graded.draw;
        for (const auto& [key, value] : unit.set)
            if (key.starts_with(part.id + '.') && key.size() > part.id.size() + 1)
                targets[key.substr(part.id.size() + 1)] = value;
        const auto model = part.properties.contains("model") ? part.properties.at("model") : std::string();
        for (const auto& [param, value] : targets) {
            if (param == "hfe") {
                // Scaling Bf up and the recombination current Ise down scales the base current, so hFE, at every current.
                if (const auto* card = findBjtByName(model))
                    for (const auto& [key, cardValue] : {std::pair{"is", card->model.Is}, {"bf", card->model.Bf}, {"br", card->model.Br},
                                                         {"nf", card->model.Nf}, {"nr", card->model.Nr}, {"ise", card->model.Ise}})
                        part.values.try_emplace(key, cardValue);
                if (!part.values.contains("bf"))
                    continue;
                part.values["bf"] *= value;
                if (part.values.contains("ise"))
                    part.values["ise"] /= value;
            } else if (param == "ia") {
                if (const auto* card = quadricTriodeByName(model.c_str()))
                    for (const auto& [key, cardValue] : {std::pair{"kp2", card->kP2}, {"kpg", card->kPg}, {"kp", card->kP}})
                        part.values.try_emplace(key, cardValue);
                for (const auto* key : {"kp2", "kpg", "kp"})
                    if (part.values.contains(key))
                        part.values[key] *= value;
            } else if (param == "vf") {
                const auto* card = findDiodeByName(model);
                const double isat = part.values.contains("isat") ? part.values["isat"] : card != nullptr ? card->isat : 0.;
                if (!(isat > 0.) || (card != nullptr && card->perveance > 0.))
                    continue;
                // The forward voltage at 1 mA moves by the factor.
                part.values["isat"] = isat * std::pow(1. + 1e-3 / isat, 1. - value);
            } else {
                part.values[param] = value;
            }
        }
    }
    doc.temperature = unit.temperature;
    doc.unit = unit_draw::fnv1a(unit.toJson());
    return doc;
}

}  // namespace wdf
