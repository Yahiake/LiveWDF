#pragma once

// The MOSFET law of Bernardini, Vergani and Sarti (CSSP 39, 2020, eqs 21-23)
// on the shared square-law model in `Fet.h`, with K = mu C_ox W/L:
//
//   cut-off     vGS <= Vth:               Id = 0
//   ohmic       vDS < vov:                Id = K (vov vDS - vDS^2/2)(1 + lambda vDS)
//   saturation  vDS >= vov:               Id = K/2 vov^2 (1 + lambda vDS)
//
// `Vth` is a positive magnitude for both polarities; `pChannel` mirrors the
// law. The paper leaves the boundary to the reader, so vDS == vov counts as
// saturation within a 1e-12 relative band and vov == 0 as cut-off. Gate
// current is zero; body effect, capacitances, subthreshold conduction,
// mobility degradation and temperature are outside the law.

#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "devices/Device.h"
#include "devices/Fet.h"
#include "devices/MosfetPresets.h"

namespace wdf {

struct MosfetParams {
    // K == 0 leaves a default-constructed model invalid: no card is implied.
    double K = 0.0;         // A/V^2, mu*C_ox*W/L
    double Vth = 0.0;       // V, threshold magnitude (positive for both types)
    double lambda = 0.0;    // 1/V, channel-length modulation
    bool pChannel = false;

    bool valid() const noexcept {
        return std::isfinite(K) && std::isfinite(Vth) && std::isfinite(lambda) &&
               K > 0.0 && lambda >= 0.0;
    }
    double threshold() const noexcept { return Vth; }
    double ohmicScale() const noexcept { return K; }
    static double boundaryTol(double vov, double vds) noexcept {
        return 1.0e-12 * (1.0 + std::abs(vov) + std::abs(vds));
    }
    std::array<double, 3> saturation(double, double vov, double L) const noexcept {
        return {0.5 * K * vov * vov * L, 0.5 * K * vov * vov * lambda, K * vov * L};
    }
    std::array<double, 3> saturationCubic(double zg, double B) const noexcept {
        return {0.5 * K * zg * zg, -K * zg * B, 0.5 * K * B * B};
    }
    double currentScale() const noexcept { return K; }
    double nearCurrent(double voDs, double voGs) const noexcept {
        return 100.0 * K * (1.0 + std::abs(voGs - Vth) + std::abs(voDs));
    }
};

struct MosfetModel : FetModel<MosfetParams> {
    using FetModel::FetModel;

    static constexpr MosfetModel fromK(double K, double Vth, double lambda = 0.0,
                                       bool pChannel = false) noexcept {
        return MosfetModel(MosfetParams{K, Vth, lambda, pChannel});
    }
    /// SPICE Level 1: K = KP*W/L.
    static constexpr MosfetModel fromSpice(double kp, double vto, double lambda = 0.0,
                                           double w = 1.0, double l = 1.0,
                                           bool pChannel = false) noexcept {
        return MosfetModel(MosfetParams{kp * w / l, std::abs(vto), lambda, pChannel});
    }
};

using MosfetRegion = MosfetModel::Region;
using MosfetEvaluation = MosfetModel::Evaluation;
using MosfetGroupSolution = MosfetModel::GroupSolution;
using MosfetRootSet = MosfetModel::RootSet;

/// One n-channel MOSFET (`M1 drain gate source model`). The paper's device is
/// three-terminal and the gate carries no current, so this is the intrinsic
/// two-port root device: (drain, source) and (gate, source). No model-card
/// parasitics are invented or added here. A SPICE bulk terminal may be supplied
/// only when it is tied to the source, because the body effect is outside this
/// model.
struct Mosfet {
    std::string d, g, s;
    MosfetModel model;
    std::string name;
};

struct MosfetDevice {
    static constexpr std::string_view type = "mosfet", cardKey = "preset", defaultCard = "";
    static constexpr std::array<std::string_view, 3> pins{"drain", "gate", "source"};
    // The law has no body effect, so a bulk pin must sit on the source.
    static constexpr std::array<std::pair<std::string_view, int>, 1> tiedPins{{{"bulk", 2}}};
    using Model = MosfetModel;
    using Element = Mosfet;
    static std::array<PortPins, 2> rootPorts(const Mosfet& e) { return {{{e.d, e.s}, {e.g, e.s}}}; }
    static constexpr std::array swing{Swing::Plate, Swing::Grid};
    static constexpr std::string_view prefix = "M";
    static FlowPins flow(const Mosfet& e, const auto& isRail) { return commonFlow(e.g, {e.d}, e.s, isRail); }
    static std::array<std::string_view, 3> nodes(const Mosfet& e) { return {e.d, e.g, e.s}; }
    static constexpr std::array active{0, 1};
    using Values = MosfetParams;
    static constexpr Param<Values> params[] = {
        {"k", "K", "A/V^2", 0.0, true, &Values::K},
        {"vth", "Vth", "V", 0.0, true, &Values::Vth},
        {"lambda", "Lambda", "1/V", 0.0, true, &Values::lambda},
    };

    // `M<name> drain gate source bulk <model> [W=] [L=]`, `.model <name>
    // NMOS(...)`, Level 1 with K = KP*W/L.
    struct Spice {
        static constexpr char letter = 'M';
        static constexpr std::array<std::string_view, 2> modelTypes{"nmos", "pmos"};
        struct Card { double level, kp, vto, lambda, w, l; };
        static constexpr Param<Card> params[] = {
            {"level", "Level", "", 1.0, false, &Card::level},
            {"kp", "KP", "A/V^2", 0.0, true, &Card::kp},
            {"vto", "Vto", "V", 0.0, true, &Card::vto},
            {"lambda", "Lambda", "1/V", 0.0, false, &Card::lambda},
            {"w", "W", "m", 1.0, false, &Card::w},
            {"l", "L", "m", 1.0, false, &Card::l},
        };
        static constexpr std::array<std::string_view, 2> instanceParams{"w", "l"};
        static Model model(const Card& c, bool pChannel) {
            if (c.level != 1.0)
                throw std::runtime_error("MOS LEVEL=" + std::to_string(c.level) +
                                         ": this engine implements Level 1 only");
            return Model::fromSpice(c.kp, c.vto, c.lambda, c.w, c.l, pChannel);
        }
        static constexpr Card card(const Model& m) {
            return {1.0, m.p.K, m.p.pChannel ? -m.p.Vth : m.p.Vth, m.p.lambda, 1.0, 1.0};
        }
    };

    static inline const auto& cards = kMosfetPresets;
    static std::optional<Model> card(std::string_view name) noexcept {
        const MosfetPreset* c = findMosfetPreset(name);
        return c ? std::optional<Model>(Model::fromK(c->K, c->Vth, c->lambda, c->pChannel)) : std::nullopt;
    }
    static constexpr Values values(const Model& m) noexcept { return m.p; }
    static constexpr Model model(Values v, bool pChannel) noexcept {
        v.pChannel = pChannel;
        return Model(v);
    }
    static constexpr bool pType(const Model& m) noexcept { return m.p.pChannel; }
    template <class Circuit, class Pins>
    static void add(Circuit& c, const Pins& pin, const Model& m, const std::string& name) {
        c.addMosfet(pin[0], pin[1], pin[2], m, name);
    }
};

}  // namespace wdf
