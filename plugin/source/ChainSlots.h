#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

#ifndef LIVEWDF_RIG
#define LIVEWDF_RIG 0
#endif

namespace livewdf::chain {

/// LiveWDF Rig plays the whole chain; LiveWDF plays the amp slot alone.
inline constexpr bool rig = LIVEWDF_RIG;

/// A factory circuit a slot offers, with its p99.9 cost per 128-sample block at 48 kHz in Preview at recorded level past
/// the first two seconds; an amp's is its preamp, which is what it costs on Light, and powerUs is what Full adds.
struct Option {
    std::string_view name;
    int worstUs;
    int powerUs = 0;
};

/// Each slot holds one kind of circuit; with every circuit on its own core, one that fits a stage's share fits the chain.
struct CircuitSlot {
    const char* id;
    const char* title;
    int shareUs;
    std::span<const Option> options;
};

inline constexpr Option compressors[] = {
    {"Dan Armstrong Orange Squeezer", 149},
    {"Altec-436C", 696},
    {"SPL Transient Designer 9842 DET Model", 711},
    {"dbx-160-VU", 788},
    {"Manley-Variable-Mu", 791},
    {"API-2500", 816},
    {"Origin Effects Cali76 FET Compressor (Circuit Approximation)", 1003},
    {"dbx 902 De-Esser", 1013},
    {"Empirical Labs FATSO EL7", 1035},
    {"Pye-4060", 1087},
    {"SSL-4000-G-Bus-Compressor", 1099},
    {"Neve-33609J", 1160},
    {"Gates-Sta-Level-M5167", 1672},
    {"EMI-RS124", 1729},
    {"Diamond CPR-1 (Quartz Reference)", 1747},
    {"MXR Dyna Comp CA3080", 1916},
    {"Fairchild-660", 2044},
    {"Teletronix-LA-2A", 2233},
    {"ADR-Compex-F760X-RS", 2545},
    {"UREI-1176LN-Rev-D", 4176},
    {"Boss CS-3 Compression Sustainer (August 1986)", 4806},
    {"UREI-LA-3A", 7421},
};
inline constexpr Option overdrives[] = {
    {"MXR Micro Amp", 84},
    {"Ibanez TS_808", 120},
    {"DOD 250 Overdrive Preamp Gray", 132},
    {"Klon Centaur", 246},
    {"Boss SD-1 Super OverDrive", 277},
    {"API 312 Preamp VP312 Rev A", 301},
    {"Colorsound Power Boost 18V", 309},
    {"Marshall Bluesbreaker Mk I", 316},
    {"Nobels ODR-1 Natural Overdrive", 511},
    {"Neve 1073 Line Preamp EH10023", 832},
    {"MCI JH-400B Mic Preamp 43E241", 1220},
    {"Boss BD-2 Blues Driver", 5573},
};
inline constexpr Option distortions[] = {
    {"Mosrite Fuzzrite Silicon", 130},
    {"Pro Co RAT LM308", 187},
    {"Marshall Guv'nor", 322},
    {"Boss DS-1A Distortion", 568},
    {"Fuzz Face", 871},
    {"Thermionic-Culture-Vulture", 1038},
    {"Roger Mayer Octavia Transistor", 1185},
    {"ZVEX Fuzz Factory", 1782},
    {"Boss HM-2 Heavy Metal", 2075},
    {"Boss MT-2 Metal Zone", 2473},
    {"Boss DS-2 Turbo Distortion", 2974},
    {"EHX Big Muff Pi Ram's Head Violet", 3220},
    {"Sola Sound Tone Bender Professional Mk II", 4780},
    {"Maestro FZ-1 Fuzz-Tone 1962", 4859},
};
inline constexpr Option gates[] = {
    {"Boss NS-2 Noise Suppressor", 1689},
    {"ISP Decimator II G String (Noise Terminator Reference)", 2160},
    {"Drawmer-DS201", 3778},
};
inline constexpr Option amps[] = {
    {"Ampeg B-15N Portaflex", 64, 1191},
    {"Orange Rockerverb 50w - Clean Channel", 110, 1647},
    {"Fender Tweed Champ 5F1 - Input 1", 114, 260},
    {"Fender Princeton Reverb AA1164", 150, 1292},
    {"Orange OR120 Graphic MkII", 214, 1122},
    {"Vox AC30 - Top Boost", 309, 2115},
    {"Marshall 1959 Super Lead - Jumped", 326, 2446},
    {"Fender Bassman 5F6-A", 344, 2791},
    {"Hiwatt DR103", 345, 2668},
    {"Fender Twin Reverb AB763", 388, 2130},
    {"Vox AC15 No. 3 - EF86 Normal", 411, 1008},
    {"ENGL E530 - Lead Hi Gain", 582, 57},
    {"Marshall JCM800 2203 - High Input", 614, 3246},
    {"Roland JC-120", 637, 192},
    {"Fender Deluxe Reverb AB763", 720, 4855},
    {"Peavey 5150 - Lead", 807, 4337},
    {"EVH 5150 III 100S Stealth - Channel 3", 850, 3180},
    {"Marshall JTM45", 858, 3424},
    {"Orange Rockerverb 50w - Dirty Channel", 874, 1669},
    {"Laney GH100L - Drive", 924, 6844},
    {"Mesa Boogie Dual Rectifier", 1008, 3200},
    {"Fender Super Reverb AB763", 1051, 2621},
    {"Fender Tweed Deluxe 5E3 - Instrument", 1316, 298},
    {"Marshall 2555 Silver Jubilee - Lead", 1390, 2036},
    {"Soldano SLO-100 - Overdrive", 1410, 3458},
    {"Marshall Valvestate 8100 - Boost Channel", 1632, 1357},
    {"Mesa Boogie Mark IIC+ - Lead", 2196, 1860},
};
inline constexpr Option modulations[] = {
    {"Boss BF-2 Flanger", 613},
    {"EHX Electric Mistress 9V", 730},
    {"EHX Small Clone MN3007", 932},
    {"Boss CE-2 Chorus", 962},
    {"Boss TR-2 Tremolo", 1490},
    {"MXR Phase 90 Script", 1926},
    {"MXR M234 Analog Chorus", 2551},
    {"Shin-ei Univox Uni-Vibe 915", 3246},
    {"EHX Small Stone Issue J", 3576},
};
inline constexpr Option eqs[] = {
    {"Trident Series 80B Four-Band EQ S800", 163},
    {"Maag EQ4-500 Parallel Circuit Model", 172},
    {"Helios Type 69 Musicland EQ", 293},
    {"Harrison 32-Series 3232 Channel EQ", 375},
    {"Trident A-Range 1038 Four-Band EQ ED3001", 450},
    {"SSL 4000 E 82E242 Black EQ", 502},
    {"API 560 Graphic EQ Gyrator Model", 616},
    {"Pultec MEQ-5 Mid-Range Equalizer", 691},
    {"Neve 1081 Gold Label Equalizer", 692},
    {"API 550A Proportional-Q Circuit Model", 812},
    {"GML 8200 Series II Circuit Model", 882},
    {"BBE 482i Sonic Maximizer Channel B", 939},
    {"Pultec EQP-1A Program Equalizer", 1133},
    {"Sontec MES-432C-9 Circuit Model", 1364},
    {"MXR M108S Ten Band EQ (Rev E Reference)", 1545},
    {"UREI 545 Parametric Equalizer", 1601},
    {"Boss GE-7 Equalizer", 1846},
    {"Boss PQ-4 Parametric EQ", 1898},
    {"Manley Massive Passive Standard Circuit Model", 2162},
    {"Aphex Aural Exciter Type B", 6507},
    {"Soundcraft Series 600 Mono Input", 21792},
};
inline constexpr Option wahs[] = {
    {"Dunlop Cry Baby GCB-95", 274},
    {"Musitronics Mu-Tron III", 3145},
};

inline constexpr Option delays[] = {
    {"EHX Deluxe Memory Man", 1251},
    {"Boss DM-2 Analog Delay", 1927},
    {"MXR Carbon Copy Analog Delay", 2990},
};

inline constexpr std::array<CircuitSlot, 9> circuitSlots{{
    {"compressor", "COMP", 2000, compressors},
    {"overdrive", "DRIVE", 2000, overdrives},
    {"distortion", "DIST", 2000, distortions},
    {"gate", "GATE", 2000, gates},
    {"amp", "AMP", 2000, amps},
    {"modulation", "MOD", 2000, modulations},
    {"eq", "EQ", 2000, eqs},
    {"wah", "WAH", 2000, wahs},
    {"delay", "DELAY", 2000, delays},
}};
inline constexpr int ampSlot = 4;

/// The rig's blocks: the circuit slots, then the cab, echo and reverb, played in the player's order. The cab plays
/// right after the amp's power section; blocks between the amp and the cab sit in the amp's effects loop.
inline constexpr int cabUnit = static_cast<int>(circuitSlots.size()), echoUnit = cabUnit + 1, reverbUnit = cabUnit + 2,
                     unitCount = cabUnit + 3;
using Order = std::array<int, unitCount>;
inline constexpr Order defaultOrder{3, 7, 0, 1, 2, ampSlot, 5, 6, cabUnit, 8, echoUnit, reverbUnit};

// One word, so the audio thread takes a whole order with one atomic load.
inline constexpr std::uint64_t pack(const Order& order) {
    std::uint64_t word = 0;
    for (size_t i = 0; i < order.size(); ++i)
        word |= static_cast<std::uint64_t>(order[i]) << (4 * i);
    return word;
}

inline constexpr Order unpack(std::uint64_t word) {
    Order order{};
    for (size_t i = 0; i < order.size(); ++i)
        order[i] = static_cast<int>((word >> (4 * i)) & 15);
    return order;
}

/// An order saved when the rig had fewer circuit slots: the units numbered after them move up, and each new slot goes
/// in after the unit it follows in the default order.
inline constexpr Order upgrade(std::uint64_t word, int circuits) {
    Order order{};
    auto end = order.begin() + circuits + 3;
    for (auto at = order.begin(); at != end; ++at, word >>= 4) {
        const int unit = static_cast<int>(word & 15);
        *at = unit < circuits ? unit : unit + cabUnit - circuits;
    }
    for (int slot = circuits; slot < cabUnit; ++slot, ++end) {
        const auto after = std::ranges::find(order.begin(), end, *(std::ranges::find(defaultOrder, slot) - 1));
        if (after == end)
            return {};
        std::shift_right(after + 1, end + 1, 1);
        *(after + 1) = slot;
    }
    return order;
}

inline bool valid(const Order& order) {
    std::array<bool, unitCount> seen{};
    for (const int unit : order) {
        if (unit < 0 || unit >= unitCount || seen[static_cast<size_t>(unit)])
            return false;
        seen[static_cast<size_t>(unit)] = true;
    }
    return std::ranges::find(order, ampSlot) < std::ranges::find(order, cabUnit);
}

/// A circuit's worst case from the table, whichever slot plays it; one the table does not know counts as a whole amp.
inline int worstUs(int slot, std::string_view name) {
    for (const auto& stage : circuitSlots)
        for (const auto& option : stage.options)
            if (option.name == name)
                return option.worstUs;
    return circuitSlots[static_cast<size_t>(slot)].shareUs;
}

/// What a Full power amp costs on top of the amp's Light cost.
inline int powerUs(std::string_view name) {
    for (const auto& option : amps)
        if (option.name == name)
            return option.powerUs;
    return 0;
}

/// The share of a block the pipeline plans per thread; the audio thread also plays the output effects.
inline constexpr double helperShare = .8, audioShare = .6;

/// One pipeline thread: the units it plays, in the chain's order, and their table cost.
struct Group {
    std::vector<int> units;
    double us = 0.0;
};

/// The chain's costed units grouped as playChainPipelined groups them: cheap neighbours share a thread, a heavy one
/// gets its own, a cheap tail joins the one before, and stages past the helpers join the last helper.
inline std::vector<Group> group(std::span<const std::pair<int, double>> units, std::size_t helpers) {
    constexpr double stageUs = 300.0;
    std::vector<Group> groups;
    double cost = 0.0;
    const auto join = [&](std::size_t i) {
        groups[i - 1].units.insert(groups[i - 1].units.end(), groups[i].units.begin(), groups[i].units.end());
        groups[i - 1].us += groups[i].us;
        groups.erase(groups.begin() + static_cast<std::ptrdiff_t>(i));
    };
    for (const auto& [unit, us] : units) {
        if (groups.empty() || cost >= stageUs || us >= stageUs) {
            groups.emplace_back();
            cost = 0.0;
        }
        groups.back().units.push_back(unit);
        groups.back().us += us;
        cost += us;
    }
    if (groups.size() > 1 && cost < stageUs)
        join(groups.size() - 1);
    while (groups.size() > helpers + 1)
        join(std::max<std::size_t>(helpers, 1));
    return groups;
}

/// A circuit's share of its stage's budget, Light then Full; only an amp has two.
inline std::array<float, 2> costShares(int slot, std::string_view name) {
    const auto& stage = circuitSlots[static_cast<size_t>(slot)];
    const float light = static_cast<float>(worstUs(slot, name)) / static_cast<float>(stage.shareUs);
    return {light, light + (slot == ampSlot ? static_cast<float>(powerUs(name)) / static_cast<float>(stage.shareUs) : 0.0f)};
}

/// The picker's featured devices per slot: iconic and light.
inline constexpr std::pair<std::string_view, std::string_view> featuredDevices[] = {
    {"gate", "Boss NS-2 Noise Suppressor"},
    {"gate", "ISP Decimator II G String (Noise Terminator Reference)"},
    {"wah", "Dunlop Cry Baby GCB-95"},
    {"wah", "Musitronics Mu-Tron III"},
    {"compressor", "Dan Armstrong Orange Squeezer"},
    {"compressor", "dbx-160-VU"},
    {"compressor", "API-2500"},
    {"compressor", "Origin Effects Cali76 FET Compressor (Circuit Approximation)"},
    {"overdrive", "Ibanez TS_808"},
    {"overdrive", "Klon Centaur"},
    {"overdrive", "Boss SD-1 Super OverDrive"},
    {"overdrive", "Marshall Bluesbreaker Mk I"},
    {"overdrive", "MXR Micro Amp"},
    {"distortion", "Pro Co RAT LM308"},
    {"distortion", "Boss DS-1A Distortion"},
    {"distortion", "Marshall Guv'nor"},
    {"distortion", "Fuzz Face"},
    {"amp", "Fender Deluxe Reverb AB763"},
    {"amp", "Fender Twin Reverb AB763"},
    {"amp", "Marshall JCM800 2203 - High Input"},
    {"amp", "Marshall 1959 Super Lead - Jumped"},
    {"amp", "Vox AC30 - Top Boost"},
    {"modulation", "Boss CE-2 Chorus"},
    {"modulation", "EHX Small Clone MN3007"},
    {"modulation", "Boss BF-2 Flanger"},
    {"modulation", "EHX Electric Mistress 9V"},
    {"eq", "SSL 4000 E 82E242 Black EQ"},
    {"eq", "Neve 1081 Gold Label Equalizer"},
    {"eq", "API 560 Graphic EQ Gyrator Model"},
    {"eq", "Helios Type 69 Musicland EQ"},
    {"delay", "EHX Deluxe Memory Man"},
    {"delay", "Boss DM-2 Analog Delay"},
    {"delay", "MXR Carbon Copy Analog Delay"},
};

inline bool featured(const CircuitSlot& slot, std::string_view name) {
    return std::ranges::find(featuredDevices, std::pair{std::string_view(slot.id), name}) != std::end(featuredDevices);
}

/// Devices whose model is unfinished or unverified; offered only with Experimental devices on, whatever the hardware.
inline constexpr std::array<std::string_view, 0> experimentalDevices{};

inline bool experimental(std::string_view name) {
    return std::ranges::find(experimentalDevices, name) != experimentalDevices.end();
}

inline bool offers(const CircuitSlot& slot, std::string_view name) {
    for (const auto& option : slot.options)
        if (option.name == name)
            return true;
    return false;
}

} // namespace livewdf::chain
