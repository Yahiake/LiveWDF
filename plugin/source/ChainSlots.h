#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <span>
#include <string_view>

#ifndef LIVEWDF_RIG
#define LIVEWDF_RIG 0
#endif

namespace livewdf::chain {

/// LiveWDF Rig plays the whole chain; LiveWDF plays the amp slot alone.
inline constexpr bool rig = LIVEWDF_RIG;

/// A factory circuit a slot offers, with its p99 cost per 128-sample block at 48 kHz in Preview with every knob
/// at maximum: pedals from the factory preset timings, amps timed with the profile on at the recorded level.
struct Option {
    std::string_view name;
    int worstUs;
    int exactPowerAmpUs = 0; // an amp with its exact power section instead of the profile
};

/// Each slot holds one kind of circuit within a fixed share of the block, so every slot on at its dearest option still fits.
struct CircuitSlot {
    const char* id;
    const char* title;
    int shareUs;
    std::span<const Option> options;
};

inline constexpr Option compressors[] = {
    {"Dan Armstrong Orange Squeezer", 53},
    {"Origin Effects Cali76 FET Compressor (Circuit Approximation)", 104},
};
inline constexpr Option overdrives[] = {
    {"MXR Micro Amp", 20},
    {"Ibanez TS_808", 30},
    {"DOD 250 Overdrive Preamp Gray", 34},
    {"Klon Centaur", 67},
    {"Boss SD-1 Super OverDrive", 80},
    {"Colorsound Power Boost 18V", 93},
};
inline constexpr Option distortions[] = {
    {"Mosrite Fuzzrite Silicon", 48},
    {"Pro Co RAT LM308", 64},
    {"Marshall Guv'nor", 96},
    {"Fuzz Face", 126},
    {"Boss DS-1A Distortion", 150},
};
inline constexpr Option gates[] = {
    {"Drawmer-DS201", 286},
};
inline constexpr Option amps[] = {
    {"Orange Rockerverb 50w - Clean Channel", 69, 677},
    {"Hiwatt DR103", 77, 891},
    {"Ampeg B-15N Portaflex", 115, 955},
    {"Fender Tweed Deluxe 5E3 - Instrument", 141, 611},
    {"Fender Tweed Champ 5F1 - Input 1", 189, 195},
    {"Fender Twin Reverb AB763", 208, 1024},
    {"Orange Rockerverb 50w - Dirty Channel", 237, 2021},
    {"Fender Deluxe Reverb AB763", 240, 1611},
    {"Roland JC-120", 267, 320},
    {"Marshall JCM800 2203 - High Input", 291, 2000},
    {"Soldano SLO-100 - Overdrive", 344, 2189},
    {"Mesa Boogie Dual Rectifier", 352, 1744},
    {"Vox AC15 No. 3 - EF86 Normal", 389, 416},
    {"ENGL E530 - Lead Hi Gain", 419, 512},
    {"Laney GH100L - Drive", 424, 2984},
    {"Fender Princeton Reverb AA1164", 691, 747},
    {"Orange OR120 Graphic MkII", 755, 765},
    {"Vox AC30 - Top Boost", 907, 947},
    {"Fender Bassman 5F6-A", 995, 1021},
    {"Marshall Valvestate 8100 - Boost Channel", 1064, 1160},
};
inline constexpr Option modulations[] = {
    {"EHX Electric Mistress 9V", 229},
};
inline constexpr Option eqs[] = {
    {"Trident Series 80B Four-Band EQ S800", 60},
    {"Maag EQ4-500 Parallel Circuit Model", 64},
    {"Helios Type 69 Musicland EQ", 107},
};

inline constexpr std::array<CircuitSlot, 7> circuitSlots{{
    {"compressor", "COMP", 110, compressors},
    {"overdrive", "DRIVE", 100, overdrives},
    {"distortion", "DIST", 160, distortions},
    {"gate", "GATE", 290, gates},
    {"amp", "AMP", 1400, amps},
    {"modulation", "MOD", 230, modulations},
    {"eq", "EQ", 110, eqs},
}};
inline constexpr int ampSlot = 4;

/// The rig's blocks: the circuit slots, then the cab, echo and reverb, played in the player's order. The cab plays
/// right after the amp's power section; blocks between the amp and the cab sit in the amp's effects loop.
inline constexpr int cabUnit = static_cast<int>(circuitSlots.size()), echoUnit = cabUnit + 1, reverbUnit = cabUnit + 2,
                     unitCount = cabUnit + 3;
using Order = std::array<int, unitCount>;
inline constexpr Order defaultOrder{3, 0, 1, 2, ampSlot, 5, 6, cabUnit, echoUnit, reverbUnit};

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

inline bool valid(const Order& order) {
    std::array<bool, unitCount> seen{};
    for (const int unit : order) {
        if (unit < 0 || unit >= unitCount || seen[static_cast<size_t>(unit)])
            return false;
        seen[static_cast<size_t>(unit)] = true;
    }
    return std::ranges::find(order, ampSlot) < std::ranges::find(order, cabUnit);
}

/// A circuit's worst case from the table; one the table does not know counts as a whole amp.
inline int worstUs(int slot, std::string_view name) {
    for (const auto& option : circuitSlots[static_cast<size_t>(slot)].options)
        if (option.name == name)
            return option.worstUs;
    return circuitSlots[ampSlot].shareUs;
}

/// The rig keeps the power-amp profile on for an amp whose exact power section would overrun the amp slot.
inline bool needsPowerAmpProfile(std::string_view name) {
    for (const auto& option : amps)
        if (option.name == name)
            return option.exactPowerAmpUs > circuitSlots[ampSlot].shareUs;
    return false;
}

inline bool offers(const CircuitSlot& slot, std::string_view name) {
    for (const auto& option : slot.options)
        if (option.name == name && option.worstUs <= slot.shareUs)
            return true;
    return false;
}

} // namespace livewdf::chain
