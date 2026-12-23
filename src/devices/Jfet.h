#pragma once

// The JFET law of Bernardini, Vergani and Sarti (CSSP 39, 2020, eqs 45-47) on
// the shared square-law model in `Fet.h`, with Vp < 0 as the threshold:
//
//   cut-off     vGS <= Vp:                Id = 0
//   ohmic       vDS < vGS - Vp:           Id = 2 Is0/Vp^2 (vov vDS - vDS^2/2)(1 + lambda vDS)
//   saturation  vDS >= vGS - Vp:          Id = Is0 (1 - vGS/Vp)^2 (1 + lambda vDS)
//
// `Is0` is the drain current at vGS = 0. SPICE's `Beta` is `Is0/Vp^2`, so a
// card maps with `Is0 = Beta*Vto^2`. A P-channel card keeps its negative Vto
// and sets `pChannel`, exactly as SPICE treats PJF. Gate current is zero; rd,
// rs, rgate and the capacitances are linear parts `Circuit::addJfet` places
// around the intrinsic device. No subthreshold, temperature, impact
// ionisation or gate leakage.

#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <string_view>

#include "devices/Device.h"
#include "devices/Fet.h"

namespace wdf {

struct JfetParams {
    double Is0 = 5.367e-3;   // A, saturation current at Vgs = 0
    double Vp = -2.021;      // V, pinch-off voltage (negative for n-channel)
    double lambda = 4.0e-3;  // 1/V, channel-length modulation
    double rd = 1.0;         // ohm
    double rs = 1.0;         // ohm
    double cgs = 2.414e-12;  // F
    double cgd = 1.6e-12;    // F
    double cds = 0.0;        // F
    double rgate = 1.0e9;    // ohm, gate to reference
    bool pChannel = false;

    bool valid() const noexcept {
        return std::isfinite(Is0) && std::isfinite(Vp) && std::isfinite(lambda) &&
               std::isfinite(rd) && std::isfinite(rs) && std::isfinite(cgs) &&
               std::isfinite(cgd) && std::isfinite(cds) && std::isfinite(rgate) &&
               Is0 > 0.0 && Vp < 0.0 && lambda >= 0.0 && rd >= 0.0 && rs >= 0.0 &&
               cgs >= 0.0 && cgd >= 0.0 && cds >= 0.0 && rgate >= 0.0;
    }
    double threshold() const noexcept { return Vp; }
    double ohmicScale() const noexcept { return 2.0 * Is0 / (Vp * Vp); }
    static double boundaryTol(double, double) noexcept { return 0.0; }
    std::array<double, 3> saturation(double vgs, double, double L) const noexcept {
        const double a = 1.0 - vgs / Vp;
        return {Is0 * a * a * L, Is0 * a * a * lambda, -2.0 * Is0 * a * L / Vp};
    }
    std::array<double, 3> saturationCubic(double zg, double B) const noexcept {
        const double invVp2 = 1.0 / (Vp * Vp);
        return {Is0 * zg * zg * invVp2, -2.0 * Is0 * zg * B * invVp2, Is0 * B * B * invVp2};
    }
    double currentScale() const noexcept { return Is0; }
    double nearCurrent(double, double) const noexcept { return 100.0 * Is0; }
};

struct JfetModel : FetModel<JfetParams> {
    using FetModel::FetModel;

    static constexpr JfetModel fromSpice(double beta, double vto, double lambda, double rd = 0.0,
                                         double rs = 0.0, double cgs = 0.0, double cgd = 0.0,
                                         double cds = 0.0, double rgate = 1.0e9,
                                         bool pChannel = false) noexcept {
        return JfetModel(JfetParams{beta * vto * vto, vto, lambda, rd, rs, cgs, cgd, cds, rgate, pChannel});
    }
};

using JfetRegion = JfetModel::Region;
using JfetRootSet = JfetModel::RootSet;
namespace jfet_detail = poly;

// The LTspice standard.jft 2N5952 card, restricted to the parameters this model
// actually reads. Source: LTspice `standard.jft`, model `2N5952`:
//   Beta=1.314m  Vto=-2.021  Lambda=4m  Rd=1  Rs=1  Cgd=1.6p  Cgs=2.414p
// Beta*Vto^2 = 5.367e-3 A, which is the paper's Is0. The card's junction,
// temperature, noise and gate-current parameters are outside this simplified
// law and are intentionally not represented.
inline constexpr JfetParams k2N5952Params{5.367e-3, -2.021, 4.0e-3, 1.0, 1.0,
                                          2.414e-12, 1.6e-12, 0.0, 1.0e9};
inline constexpr JfetModel k2N5952{k2N5952Params};

// Additional built-in presets from the LTspice `standard.jft` library.
// Source: `standard.jft` supplied with LTspice, Copyright (c) 2000-2022
// Analog Devices, Inc. All rights reserved. Only the parameter values read by
// this simplified model are reproduced; the library file is not redistributed.
// `fromSpice` applies the documented `Is0 = Beta * Vto^2` mapping. `Cds` is
// absent from these cards and therefore uses its documented default of zero.
// Junction, temperature, noise, gate-current and manufacturer fields are
// outside this model and are intentionally not represented.
//
// 2N5457: Beta=1.125m Vto=-1.372 Lambda=2.3m Rd=1 Rs=1 Cgs=4.627p Cgd=4p.
inline constexpr JfetModel k2N5457 = JfetModel::fromSpice(
    1.125e-3, -1.372, 2.3e-3, 1.0, 1.0, 4.627e-12, 4.0e-12);

// 2N5458 from the published jfet.lib card (VTO, BETA, LAMBDA and parasitics).
// https://www.diyaudio.com/community/threads/improvements-on-12ax7-12at7-el34-schematic.358653/page-3#post-6304821
inline constexpr JfetModel k2N5458 = JfetModel::fromSpice(
    488.9e-6, -2.882, 3.167e-3, 1.0, 1.0, 4.627e-12, 4.0e-12);

// MPF102: Beta=1.04m Vto=-3.41 Lambda=2m Rd=1 Rs=1 Cgs=2.414p Cgd=1.6p.
inline constexpr JfetModel kMPF102 = JfetModel::fromSpice(
    1.04e-3, -3.41, 2.0e-3, 1.0, 1.0, 2.414e-12, 1.6e-12);

// J201: Beta=1.07m Vto=-0.93 Lambda=6.75m Rd=10 Rs=12 Cgs=1p Cgd=1p.
inline constexpr JfetModel kJ201 = JfetModel::fromSpice(
    1.07e-3, -0.93, 6.75e-3, 10.0, 12.0, 1.0e-12, 1.0e-12);

// 2SK170 (source spelling `2sk170`): Beta=59.86m Vto=-0.5024 Lambda=1.923m
// Rd=4.151 Rs=4.151 Cgs=25.48p Cgd=20p.
inline constexpr JfetModel k2SK170 = JfetModel::fromSpice(
    59.86e-3, -0.5024, 1.923e-3, 4.151, 4.151, 25.48e-12, 20.0e-12);

// Toshiba 2SK30A: IDSS O 0.6-1.4 mA, Y 1.2-3.0 mA (geometric middles 0.92 and 1.9 mA); VGS(off) is not given per grade,
// so |Vp| 1.0 V for O (gm0 1.8 mS, over the 1.2 mS minimum |Yfs|) and Y at the same Beta. Ciss 8.2 pF, Crss 2.6 pF.
inline constexpr JfetModel k2SK30AO = JfetModel::fromSpice(0.92e-3, -1.0, 0.0, 0.0, 0.0, 5.6e-12, 2.6e-12);
inline constexpr JfetModel k2SK30AY = JfetModel::fromSpice(0.92e-3, -1.437, 0.0, 0.0, 0.0, 5.6e-12, 2.6e-12);

// Toshiba 2SK184 datasheet, GR grade (2.6–6.5 mA IDSS).
// Fit the 4.2 mA transfer curve at VDS = 10 V, with VTO ≈ −0.55 V;
// lambda ≈ 0.003/V comes from the slope of the output characteristics.
// Cgs = Ciss − Crss (13 − 3 pF). The datasheet does not give Rd or Rs.
// https://aitendo3.sakura.ne.jp/aitendo_data/product_img/transisitor/2SK184/2SK184_toshiba.pdf
inline constexpr JfetModel k2SK184Gr = JfetModel::fromSpice(
    4.2e-3 / (1.03 * 0.55 * 0.55), -0.55, 0.003, 0.0, 0.0, 10.0e-12, 3.0e-12);

// J111: Beta=2.91m Vto=-4.047 Lambda=17.5m Rd=1 Rs=1 Cgs=5.74p Cgd=6.46p.
inline constexpr JfetModel kJ111 = JfetModel::fromSpice(
    2.91e-3, -4.047, 17.5e-3, 1.0, 1.0, 5.74e-12, 6.46e-12);

// 2N3819: Beta=1.304m Vto=-3 Lambda=2.25m Rd=1 Rs=1 Cgs=2.414p Cgd=1.6p.
inline constexpr JfetModel k2N3819 = JfetModel::fromSpice(
    1.304e-3, -3.0, 2.25e-3, 1.0, 1.0, 2.414e-12, 1.6e-12);

// 2N5484...
inline constexpr JfetModel k2N5484 = JfetModel::fromSpice(
    3.0e-3, -1.5, 10.0e-3, 10.0, 10.0, 4.0e-12, 4.0e-12);
inline constexpr JfetModel k2N5485 = JfetModel::fromSpice(
    3.5e-3, -2.0, 10.0e-3, 10.0, 10.0, 4.0e-12, 4.0e-12);
inline constexpr JfetModel k2N5486 = JfetModel::fromSpice(
    4.0e-3, -4.0, 10.0e-3, 10.0, 10.0, 4.0e-12, 4.0e-12);
inline constexpr JfetModel kBF245A = JfetModel::fromSpice(
    1.16621e-3, -1.7372, 17.7211e-3, 9.01678, 9.01678, 2.2e-12, 2.2e-12);
inline constexpr JfetModel kBF245B = JfetModel::fromSpice(
    1.09045e-3, -2.3085, 23.1754e-3, 7.77648, 7.77648, 2.0e-12, 2.2e-12);
inline constexpr JfetModel kBF245C = JfetModel::fromSpice(
    0.543157e-3, -5.0014, 27.1505e-3, 12.0869, 12.0869, 2.0e-12, 2.0e-12);
inline constexpr JfetModel kJ112 = JfetModel::fromSpice(
    5.695e-3, -2.057, 13.0e-3, 1.0, 1.0, 5.74e-12, 6.46e-12);
inline constexpr JfetModel kJ113 = JfetModel::fromSpice(
    9.109e-3, -1.382, 8.0e-3, 1.0, 1.0, 5.74e-12, 6.46e-12);
inline constexpr JfetModel kJ310 = JfetModel::fromSpice(
    3.384e-3, -3.409, 17.0e-3, 1.0, 1.0, 6.2e-12, 6.2e-12);

// J202: Beta=0.88m Vto=-1.81 Lambda=8.47m Rd=11 Rs=13 Cgs=1p Cgd=1p.
inline constexpr JfetModel kJ202 = JfetModel::fromSpice(
    0.88e-3, -1.81, 8.47e-3, 11.0, 13.0, 1.0e-12, 1.0e-12);

// P-channel cards from the same LTspice library. `PJF` is carried as the
// model's polarity flag; the card's Vto stays negative exactly as published.
// 2N5460..62: Beta=1.0m/1.5m/2.0m Vto=-3.4/-4.3/-5.4 Lambda=10m
// Rd=10 Rs=10 Cgs=5p Cgd=5p.
inline constexpr JfetModel k2N5460 = JfetModel::fromSpice(
    1.0e-3, -3.4, 10.0e-3, 10.0, 10.0, 5.0e-12, 5.0e-12, 0.0, 1.0e9, true);
inline constexpr JfetModel k2N5461 = JfetModel::fromSpice(
    1.5e-3, -4.3, 10.0e-3, 10.0, 10.0, 5.0e-12, 5.0e-12, 0.0, 1.0e9, true);
inline constexpr JfetModel k2N5462 = JfetModel::fromSpice(
    2.0e-3, -5.4, 10.0e-3, 10.0, 10.0, 5.0e-12, 5.0e-12, 0.0, 1.0e9, true);

// J175..177: Beta=1.031m/2.3m/3.3m Vto=-3.762/-1.82/-1.386
// Lambda=28m/21m/18.18m Rd=1 Rs=1 Cgs=9p Cgd=6.5p.
inline constexpr JfetModel kJ175 = JfetModel::fromSpice(
    1.031e-3, -3.762, 28.0e-3, 1.0, 1.0, 9.0e-12, 6.5e-12, 0.0, 1.0e9, true);
inline constexpr JfetModel kJ176 = JfetModel::fromSpice(
    2.3e-3, -1.82, 21.0e-3, 1.0, 1.0, 9.0e-12, 6.5e-12, 0.0, 1.0e9, true);
inline constexpr JfetModel kJ177 = JfetModel::fromSpice(
    3.3e-3, -1.386, 18.18e-3, 1.0, 1.0, 9.0e-12, 6.5e-12, 0.0, 1.0e9, true);

// Siliconix E402 dual, one half: IDSS 2.2 mA and VGS(off) -1.5 V, the middle of
// the family's 0.5-10 mA and -0.5..-2.5 V ranges; lambda and capacitances of the 2N5952.
inline constexpr JfetModel kE402 = JfetModel::fromSpice(
    2.2e-3 / (1.5 * 1.5), -1.5, 4.0e-3, 1.0, 1.0, 2.414e-12, 1.6e-12);

// 2N4303 (Minimoog glide and sample-hold switches): IDSS 6.3 mA and VGS(off) -3.5 V,
// the middle of its 4-10 mA and -2..-6 V limits; lambda and capacitances of the 2N5952.
inline constexpr JfetModel k2N4303 = JfetModel::fromSpice(
    6.3e-3 / (3.5 * 3.5), -3.5, 4.0e-3, 1.0, 1.0, 2.414e-12, 1.6e-12);

struct JfetEntry {
    const char* name;
    JfetModel model;
};

inline constexpr JfetEntry kJfetTable[] = {
    {"2N5952", k2N5952},
    {"2N5457", k2N5457},
    {"2N5458", k2N5458},
    {"MPF102", kMPF102},
    {"J201", kJ201},
    {"2SK170", k2SK170},
    {"2SK184-GR", k2SK184Gr},
    {"2SK30A-O", k2SK30AO},
    {"2SK30A-Y", k2SK30AY},
    {"J111", kJ111},
    {"2N3819", k2N3819},
    {"2N5484", k2N5484},
    {"2N5485", k2N5485},
    {"2N5486", k2N5486},
    {"BF245A", kBF245A},
    {"BF245B", kBF245B},
    {"BF245C", kBF245C},
    {"J112",   kJ112},
    {"J113",   kJ113},
    {"J310",   kJ310},
    {"J202", kJ202},
    {"E402", kE402},
    {"2N4303", k2N4303},
    // P-channel cards. The picker shows them alongside the N-channel cards;
    // selecting one is what makes a placed JFET a P-channel device.
    {"2N5460", k2N5460},
    {"2N5461", k2N5461},
    {"2N5462", k2N5462},
    {"J175", kJ175},
    {"J176", kJ176},
    {"J177", kJ177},
    // 2N5459 (LTspice standard.jft 2N5459 / Siliconix)
    {"2N5459", JfetModel::fromSpice(377.6e-6, -4.473, 4.167e-3, 1.0, 1.0, 4.627e-12, 4.0e-12)},
    // LSK170 family (Linear Systems; LTspice standard.jft LSK170A/B/C)
    {"LSK170A", JfetModel::fromSpice(37.86e-3, -0.40, 4.78e-3, 11.0, 7.0, 40.7e-12, 39.9e-12)},
    {"LSK170B", JfetModel::fromSpice(35.07e-3, -0.54, 4.95e-3, 8.0, 7.0, 43.6e-12, 43.6e-12)},
    {"LSK170C", JfetModel::fromSpice(27.85e-3, -0.80, 12.24e-3, 12.0, 6.0, 42.3e-12, 42.2e-12)},
    // LSK189 family (Linear Systems; LTspice standard.jft LSK189A/B/C)
    {"LSK189A", JfetModel::fromSpice(2.2e-3, -1.13, 4.3e-3, 11.0, 30.0, 2.92e-12, 3.19e-12)},
    {"LSK189B", JfetModel::fromSpice(2.1e-3, -1.80, 5.7e-3, 11.0, 40.0, 2.92e-12, 3.19e-12)},
    {"LSK189C", JfetModel::fromSpice(2.1e-3, -2.78, 6.3e-3, 11.0, 55.0, 2.92e-12, 3.19e-12)},
    // JFE150 (Linear Systems; LTspice standard.jft NJFE150)
    {"JFE150", JfetModel::fromSpice(31.0e-3, -0.975, 16.95e-3, 3.5, 4.2, 20.3e-12, 6.3e-12)},
    // Generated by tools/import_spice_parts.py from LTspice standard.jft (Bordodynov set, 2023).
    {"J109", JfetModel::fromSpice(0.00761416, -5.5556, 0.141466, 0.711991, 0.711991, 2.7e-11, 4.6e-11)},
};
inline constexpr int kNumJfets = static_cast<int>(sizeof(kJfetTable) / sizeof(kJfetTable[0]));

inline bool jfetNameEquals(std::string_view a, std::string_view b) noexcept {
    if (a.size() != b.size())
        return false;
    for (size_t i = 0; i < a.size(); ++i) {
        const char ca = (a[i] >= 'a' && a[i] <= 'z') ? static_cast<char>(a[i] - 'a' + 'A') : a[i];
        const char cb = (b[i] >= 'a' && b[i] <= 'z') ? static_cast<char>(b[i] - 'a' + 'A') : b[i];
        if (ca != cb)
            return false;
    }
    return true;
}

inline const JfetEntry* findJfetByName(std::string_view name) noexcept {
    for (int i = 0; i < kNumJfets; ++i) {
        if (jfetNameEquals(name, kJfetTable[i].name))
            return &kJfetTable[i];
    }
    // SPICE users often write `J2N5952` for the model name as well as the
    // instance name; accept the leading J only as a convenience, never as a
    // silent fallback for an unknown model.
    if (!name.empty() && (name.front() == 'J' || name.front() == 'j'))
        return findJfetByName(name.substr(1));
    return nullptr;
}

/// One n-channel JFET (`J1 drain gate source model`). The intrinsic device has
/// three terminals and two nonlinear root ports: drain-source and gate-source.
/// `d`/`s` are the intrinsic nodes behind the model's `rd`/`rs`; `dExt`/`sExt`
/// are the nodes the schematic connects. `addJfet` creates the series
/// resistors, the gate resistor and the intrinsic capacitances, so the
/// converter only has to name the three visible pins.
struct Jfet {
    std::string d, g, s;          // intrinsic drain, gate, source
    std::string dExt, gExt, sExt; // visible terminals
    JfetModel model;
    std::string name;
};

struct JfetDevice {
    static constexpr std::string_view type = "jfet", cardKey = "model", defaultCard = "2N5952";
    static constexpr std::array<std::string_view, 3> pins{"drain", "gate", "source"};
    using Model = JfetModel;
    using Element = Jfet;
    static std::array<PortPins, 2> rootPorts(const Jfet& e) { return {{{e.d, e.s}, {e.g, e.s}}}; }
    static constexpr std::array swing{Swing::Plate, Swing::Grid};
    static constexpr std::string_view prefix = "J";
    static FlowPins flow(const Jfet& e, const auto& isRail) { return commonFlow(e.g, {e.d}, e.s, isRail); }
    static std::array<std::string_view, 6> nodes(const Jfet& e) { return {e.d, e.g, e.s, e.dExt, e.gExt, e.sExt}; }
    static constexpr std::array active{0, 1};
    struct Values { double beta, vto, lambda, rd, rs, cgs, cgd, cds; };
    static constexpr Param<Values> params[] = {
        {"beta", "Beta", "A/V^2", 0.0, true, &Values::beta},
        {"vto", "Vto", "V", 0.0, true, &Values::vto},
        {"lambda", "Lambda", "1/V", 0.0, true, &Values::lambda},
        {"rd", "Rd", "Ohm", 1.0, false, &Values::rd},
        {"rs", "Rs", "Ohm", 1.0, false, &Values::rs},
        {"cgs", "Cgs", "F", 0.0, false, &Values::cgs},
        {"cgd", "Cgd", "F", 0.0, false, &Values::cgd},
        {"cds", "Cds", "F", 0.0, false, &Values::cds},
    };

    // `J<name> drain gate source <model>`, `.model <name> NJF(...)`; a card
    // carries no Rd/Rs unless it says so.
    struct Spice {
        static constexpr char letter = 'J';
        static constexpr std::array<std::string_view, 2> modelTypes{"njf", "pjf"};
        using Card = Values;
        static constexpr Param<Card> params[] = {
            {"beta", "Beta", "A/V^2", 0.0, true, &Card::beta},
            {"vto", "Vto", "V", 0.0, true, &Card::vto},
            {"lambda", "Lambda", "1/V", 0.0, false, &Card::lambda},
            {"rd", "Rd", "Ohm", 0.0, false, &Card::rd},
            {"rs", "Rs", "Ohm", 0.0, false, &Card::rs},
            {"cgs", "Cgs", "F", 0.0, false, &Card::cgs},
            {"cgd", "Cgd", "F", 0.0, false, &Card::cgd},
            {"cds", "Cds", "F", 0.0, false, &Card::cds},
        };
        static constexpr std::array<std::string_view, 0> instanceParams{};
        static Model model(const Card& c, bool pChannel) { return JfetDevice::model(c, pChannel); }
        // The gate leak the reader adds back, so the writer leaves it out.
        static constexpr std::string_view impliedPart = "$rg";
        // ngspice's junction capacitances are not linear, so the writer keeps
        // rd, rs, rgate and the capacitances as the elements `addJfet` made.
        static constexpr Card card(const Model& m) {
            const Values v = values(m);
            return {v.beta, v.vto, v.lambda, 0.0, 0.0, 0.0, 0.0, 0.0};
        }
    };

    static inline const auto& cards = kJfetTable;
    static std::optional<Model> card(std::string_view name) noexcept {
        const JfetEntry* e = findJfetByName(name);
        return e ? std::optional<Model>(e->model) : std::nullopt;
    }
    static constexpr Values values(const Model& m) noexcept {
        const JfetParams& p = m.p;
        return {p.Is0 / (p.Vp * p.Vp), p.Vp, p.lambda, p.rd, p.rs, p.cgs, p.cgd, p.cds};
    }
    static constexpr Model model(const Values& v, bool pChannel) noexcept {
        return Model::fromSpice(v.beta, v.vto, v.lambda, v.rd, v.rs, v.cgs, v.cgd, v.cds, 1.0e9, pChannel);
    }
    static constexpr bool pType(const Model& m) noexcept { return m.p.pChannel; }
    template <class Circuit, class Pins>
    static void add(Circuit& c, const Pins& pin, const Model& m, const std::string& name) {
        c.addJfet(pin[0], pin[1], pin[2], m, name);
    }
};

}  // namespace wdf
