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
#include "format/Document.h"
#include "format/Json.h"

namespace wdf {

struct Unit {
    std::uint64_t serial = 0;              // 0: every part as drawn
    std::map<std::string, double> set;     // "part.param" -> pinned value

    bool ideal() const { return serial == 0 && set.empty(); }

    static Unit parse(const std::string& text) {
        json::Value root;
        std::string error;
        if (!json::Value::parse(text, root, error))
            return {};
        Unit unit;
        const auto& serial = root.isObject() ? root["serial"] : root;
        unit.serial = serial.isNumber() && serial.numVal >= 1. ? static_cast<std::uint64_t>(serial.numVal) : 0;
        for (const auto& [key, value] : root["set"].objVal)
            if (value.isNumber())
                unit.set[key] = value.numVal;
        return unit;
    }

    std::string toJson() const {
        json::Value root(json::Type::Object), pins(json::Type::Object);
        root["serial"] = static_cast<double>(serial);
        for (const auto& [key, value] : set)
            pins[key] = value;
        if (!set.empty())
            root["set"] = std::move(pins);
        return root.serialize(0);
    }
};

namespace unit_draw {

inline std::uint64_t fnv1a(const std::string& text) {
    std::uint64_t h = 14695981039346656037ull;
    for (const unsigned char c : text)
        h = (h ^ c) * 1099511628211ull;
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
            spec.lo = std::atof(r.substr(0, dots).c_str());
            spec.hi = std::atof(r.substr(dots + 2).c_str());
        } else if (const auto slash = r.find('/'); slash != std::string::npos) {
            spec.lo = std::atof(r.substr(0, slash).c_str()) / 100.;
            spec.hi = std::atof(r.substr(slash + 1).c_str()) / 100.;
        } else {
            spec.hi = std::abs(std::atof(r.c_str())) / 100.;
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
        if (sigmas == 0.)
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

/// The document as one unit of it plays. Every caller builds from what this returns, so the circuit, the live transfer
/// and the compiled plan all see the same values. Ideal returns the drawn document untouched.
inline LiveWDFDocument withUnit(const LiveWDFDocument& drawn, const Unit& unit) {
    if (unit.ideal())
        return drawn;
    LiveWDFDocument doc = drawn;
    const auto main = [](const std::string& type) -> std::string {
        return type == "pot" ? "totalR" : type == "varres" ? "maxR" : type == "bjt" ? "hfe"
             : type == "triode" ? "ia" : type == "diode" ? "vf" : "value";
    };
    for (auto& part : doc.components) {
        std::map<std::string, std::string> specs;
        if (const auto it = drawn.tolerances.find(part.type); it != drawn.tolerances.end())
            specs[main(part.type)] = it->second;
        for (const auto& [key, spec] : drawn.tolerances)
            if (key.starts_with(part.type + '.'))
                specs[key.substr(part.type.size() + 1)] = spec;
        for (const auto& [key, spec] : part.properties)
            if (key == "tol" || key.starts_with("tol."))
                specs[key == "tol" ? main(part.type) : key.substr(4)] = spec;
        const auto group = part.properties.contains("match") ? part.properties.at("match") : part.id;
        std::map<std::string, double> targets;  // a value, or a factor for hfe, ia and vf
        for (const auto& [param, text] : specs) {
            const bool factor = param == "hfe" || param == "ia" || param == "vf";
            const auto spec = unit.serial != 0 ? unit_draw::Spec::parse(text) : std::nullopt;
            if (spec && (factor || part.values.contains(param)))
                targets[param] = spec->draw(std::to_string(unit.serial) + ':' + group + ':' + param,
                                            factor ? 1. : part.values.at(param));
        }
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
    // A Lite fitted to the drawn device stands for every unit of it until units get their own.
    const auto drawnSections = drawn.sections();
    const auto unitSections = doc.sections();
    for (auto& section : doc.profileSections) {
        const auto before = std::ranges::find(drawnSections, section.id, &ProfileSection::id);
        const auto after = std::ranges::find(unitSections, section.id, &ProfileSection::id);
        if (before != drawnSections.end() && after != unitSections.end() && !section.fingerprint.empty()
            && section.fingerprint == drawn.sectionFingerprint(*before))
            section.fingerprint = doc.sectionFingerprint(*after);
    }
    doc.unit = unit_draw::fnv1a(unit.toJson());
    return doc;
}

}  // namespace wdf
