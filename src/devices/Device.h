#pragma once

// A device kind is one definition (ngspice SPICEdev + IFparm, Xyce
// registerDevice + addPar): its part type, card property, pins, parameter
// table and law. Every pass reads it through `Devices::visit`, which unrolls
// at compile time over the kinds; no pass names a kind.

#include <array>
#include <concepts>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace wdf {

template <class Values>
struct Param {
    std::string_view key, label, unit;
    double fallback;  // used when the part omits an optional parameter
    bool required;
    double Values::*member;
    bool keep = false;  // a part without it keeps its card's value instead
};

/// Whether the kind comes in two polarities: its SPICE card has an N and a P type.
template <class D>
constexpr bool polar() {
    if constexpr (requires { D::Spice::modelTypes; })
        return D::Spice::modelTypes.size() == 2;
    else
        return false;
}

/// Whether a part picks its polarity; otherwise its card decides it.
template <class D>
constexpr bool polarityChoice() {
    if constexpr (requires { D::polarityChoice; })
        return D::polarityChoice;
    else
        return polar<D>();
}

template <class D>
concept DeviceDefinition = requires(const typename D::Model& m, const typename D::Values& v) {
    { D::type } -> std::convertible_to<std::string_view>;
    { D::cardKey } -> std::convertible_to<std::string_view>;
    { D::defaultCard } -> std::convertible_to<std::string_view>;
    D::pins;
    D::params;
    std::begin(D::cards)->name;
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

/// How far a Newton iterate may move a root port: like a plate, a grid, a diode junction, or freely.
enum class Swing { Plate, Grid, Diode, Free };

/// A root port's two nodes, positive first.
using PortPins = std::array<std::string_view, 2>;

/// What a root device is driven by and what it drives, for stage partitioning.
struct FlowPins {
    std::vector<std::string> in, out;
    bool barrierInput = false;
};

/// A three-terminal device: `control` drives `outputs`; an unrailed `common` is
/// driven too, and is the input when the control is railed (grounded grid, common gate).
inline FlowPins commonFlow(const std::string& control, std::vector<std::string> outputs,
                           const std::string& common, const auto& isRail) {
    FlowPins f{{control}, std::move(outputs), true};
    if (!isRail(common)) {
        f.out.push_back(common);
        if (isRail(control)) {
            f.in.push_back(common);
            f.barrierInput = false;
        }
    }
    return f;
}

/// The engine's nonlinear root devices, in root-port order (ngspice DEVices[]).
/// Each supplies its `Element`, `rootPorts(element)` and the `active` port
/// offsets that are Newton unknowns; a kind's place in the list is its
/// `RootKind`. Passes loop with `forEach` and dispatch a device with `visit`.
template <class... D>
struct RootList {
    template <template <class> class Of>
    using Lists = std::tuple<std::vector<Of<D>>...>;
    template <class F>
    static void forEach(F&& f) {
        (f(D{}), ...);
    }
    template <class F>
    static void visit(int kind, F&& f) {
        int i = 0;
        ((i++ == kind && (f(D{}), true)) || ...);
    }
};

}  // namespace wdf
