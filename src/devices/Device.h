#pragma once

// A device kind is one definition (ngspice SPICEdev + IFparm, Xyce
// registerDevice + addPar): its part type, card property, pins, parameter
// table and law. Every pass reads it through `Devices::visit`, which unrolls
// at compile time over the kinds; no pass names a kind.

#include <array>
#include <concepts>
#include <optional>
#include <string_view>

namespace wdf {

template <class Values>
struct Param {
    std::string_view key, label, unit;
    double fallback;  // used when the part omits an optional parameter
    bool required;
    double Values::*member;
    bool keep = false;  // a part without it keeps its card's value instead
};

/// Whether a part picks its polarity; otherwise its card decides it.
template <class D>
constexpr bool polarityChoice() {
    if constexpr (requires { D::polarityChoice; })
        return D::polarityChoice;
    else
        return true;
}

template <class D>
concept DeviceDefinition = requires(const typename D::Model& m, const typename D::Values& v) {
    { D::type } -> std::convertible_to<std::string_view>;
    { D::cardKey } -> std::convertible_to<std::string_view>;
    { D::defaultCard } -> std::convertible_to<std::string_view>;
    D::pins;
    D::params;
    { D::card(std::string_view{}) } -> std::same_as<std::optional<typename D::Model>>;
    { D::values(m) } -> std::same_as<typename D::Values>;
    { D::model(v, false) } -> std::same_as<typename D::Model>;
    { D::pType(m) } -> std::same_as<bool>;
};

template <DeviceDefinition... D>
struct DeviceList {
    template <class F>
    static void forEach(F&& f) {
        (f(D{}), ...);
    }
    /// Calls `f(Definition{})` for the kind named `type`; false if none is.
    template <class F>
    static bool visit(std::string_view type, F&& f) {
        return ((type == D::type && (f(D{}), true)) || ...);
    }
};

}  // namespace wdf
