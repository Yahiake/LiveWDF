#pragma once

// The document side of a device definition: a part's values become a model,
// a card becomes values, a parameter key gets its label.

#include <algorithm>
#include <stdexcept>
#include <string>
#include <string_view>

#include "devices/Devices.h"
#include "format/Document.h"
#include "format/TransistorPolarity.h"

namespace wdf {

/// The part's own values when it carries every required one (a `keep`
/// parameter it lacks comes from its card), else its card with whatever values
/// it does carry on top.
template <DeviceDefinition D>
typename D::Model partModel(const SchematicComponent& part) {
    const auto has = [&](const auto& p) { return part.values.count(std::string(p.key)) != 0; };
    const auto overlay = [&](typename D::Values v) {
        for (const auto& p : D::params)
            if (has(p))
                v.*p.member = part.values.at(std::string(p.key));
        return v;
    };
    const std::string name = componentProperty(part, D::cardKey.data(), D::defaultCard.data());
    const auto card = D::card(name);
    if (!card && !name.empty() && name != "Custom")
        throw std::runtime_error("unknown " + std::string(D::type) + " card '" + name +
                                 "' on part '" + part.id + "'");
    if (std::ranges::all_of(D::params, [&](const auto& p) { return has(p) || !p.required; })) {
        typename D::Values v = card ? D::values(*card) : typename D::Values{};
        for (const auto& p : D::params)
            if (!p.keep || !card)
                v.*p.member = p.fallback;
        return D::model(overlay(v), transistorPolarity(part) == TransistorPolarity::PType);
    }
    if (!card)
        throw std::runtime_error(std::string(D::type) + " part '" + part.id + "' has neither a card nor its values");
    // Untouched cards keep their own numbers rather than a round trip through
    // the document's units.
    if (std::ranges::none_of(D::params, has))
        return *card;
    return D::model(overlay(D::values(*card)), D::pType(*card));
}

/// The part's model at `celsius`. Its `material` is its card's unless the sheet names one, and `junctions` counts those in
/// series in one part. A `compensated` part stands in for a chip that holds itself still.
template <DeviceDefinition D>
typename D::Model modelAt(const SchematicComponent& part, double celsius) {
    auto model = partModel<D>(part);
    if constexpr (requires { &D::warmed; }) {
        const auto named = componentProperty(part, "material", "");
        if (celsius == kNominalCelsius || named == "compensated")
            return model;
        auto material = D::material(componentProperty(part, D::cardKey.data(), ""));
        for (const auto& known : {kSilicon, kGermanium, kSchottky, kLed})
            if (named == known.name)
                material = known;
        const double junctions = std::stod(componentProperty(part, "junctions", "1"));
        material.gap *= junctions;
        material.xti *= junctions;
        return D::warmed(model, material, warmth(celsius));
    }
    return model;
}

/// Writes the named card's values and polarity onto the part, if its kind has
/// such a card.
inline void applyCard(SchematicComponent& part, const std::string& name) {
    Devices::visit(part.type, [&](auto d) {
        using D = decltype(d);
        const auto card = D::card(name);
        if (!card)
            return;
        if (polarityChoice<D>())
            part.properties[kPolarityProperty] = D::pType(*card) ? kPChannel : kNChannel;
        const auto v = D::values(*card);
        for (const auto& p : D::params)
            if (!p.keep)
                part.values[std::string(p.key)] = v.*p.member;
    });
}

inline std::string_view cardKey(std::string_view type) {
    std::string_view key = "model";
    Devices::visit(type, [&](auto d) { key = decltype(d)::cardKey; });
    return key;
}

/// The label of a parameter key, empty when no definition declares it.
inline std::string_view paramLabel(std::string_view key) {
    std::string_view label;
    Devices::forEach([&](auto d) {
        for (const auto& p : decltype(d)::params)
            if (p.key == key)
                label = p.label;
    });
    return label;
}

}  // namespace wdf
