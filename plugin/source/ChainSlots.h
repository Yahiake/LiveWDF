#pragma once

#include <array>
#include <span>
#include <string_view>

#ifndef LIVEWDF_RIG
#define LIVEWDF_RIG 0
#endif

namespace livewdf::chain {

/// LiveWDF Rig plays the whole chain; LiveWDF plays the amp slot alone.
inline constexpr bool rig = LIVEWDF_RIG;

/// A factory circuit a slot offers, with its indicative worst-case cost per 128-sample block at 48 kHz in Preview.
struct Option {
    std::string_view name;
    int worstUs;
};

/// Each slot holds one kind of circuit within a fixed share of the block, so every slot on at its dearest option still fits.
struct CircuitSlot {
    const char* id;
    const char* title;
    int shareUs;
    std::span<const Option> options;
};

inline constexpr Option compressors[] = {
    {"Dan Armstrong Orange Squeezer", 75},
    {"Origin Effects Cali76 FET Compressor (Circuit Approximation)", 128},
};
inline constexpr Option overdrives[] = {
    {"MXR Micro Amp", 25},
    {"DOD 250 Overdrive Preamp Gray", 50},
    {"Ibanez TS_808", 59},
    {"Klon Centaur", 105},
    {"Boss SD-1 Super OverDrive", 115},
    {"Marshall Bluesbreaker Mk I", 120},
    {"Colorsound Power Boost 18V", 122},
};
inline constexpr Option distortions[] = {
    {"Mosrite Fuzzrite Silicon", 67},
    {"Marshall Guv'nor", 112},
    {"Boss DS-1A Distortion", 179},
};
inline constexpr Option gates[] = {
    {"Boss NS-2 Noise Suppressor", 2901},
};
inline constexpr Option amps[] = {
    {"Orange Rockerverb 50w - Clean Channel", 221},
    {"Hiwatt DR103", 264},
    {"Fender Tweed Deluxe 5E3 - Instrument", 376},
    {"Ampeg B-15N Portaflex", 381},
    {"Marshall JCM800 2203 - High Input", 528},
    {"Fender Twin Reverb AB763", 544},
    {"Orange Rockerverb 50w - Dirty Channel", 557},
    {"Fender Deluxe Reverb AB763", 597},
    {"Laney GH100L - Drive", 637},
    {"Mesa Boogie Dual Rectifier", 848},
    {"Soldano SLO-100 - Overdrive", 912},
    {"ENGL E530 - Lead Hi Gain", 939},
    {"Vox AC15 No. 3 - EF86 Normal", 992},
    {"Fender Princeton Reverb AA1164", 1283},
    {"Orange OR120 Graphic MkII", 1416},
    {"Roland JC-120", 1813},
    {"Marshall 1959 Super Lead - Jumped", 1899},
    {"Marshall Valvestate 8100 - Boost Channel", 2112},
    {"EVH 5150 III 100S Stealth - Channel 3", 2147},
    {"Vox AC30 - Top Boost", 2163},
    {"Marshall 2555 Silver Jubilee - Lead", 2499},
    {"Fender Bassman 5F6-A", 2939},
    {"Mesa Boogie Mark IIC+ - Lead", 3027},
    {"Fender Tweed Champ 5F1 - Input 1", 3747},
    {"Peavey 5150 - Lead", 4808},
};
inline constexpr Option modulations[] = {
    {"EHX Electric Mistress 9V", 1027},
};
inline constexpr Option eqs[] = {
    {"Trident Series 80B Four-Band EQ S800", 69},
    {"Maag EQ4-500 Parallel Circuit Model", 73},
    {"Helios Type 69 Musicland EQ", 145},
};

inline constexpr std::array<CircuitSlot, 7> circuitSlots{{
    {"compressor", "COMP", 130, compressors},
    {"overdrive", "DRIVE", 125, overdrives},
    {"distortion", "DIST", 180, distortions},
    {"gate", "GATE", 2901, gates},
    {"amp", "AMP", 4808, amps},
    {"modulation", "MOD", 1027, modulations},
    {"eq", "EQ", 150, eqs},
}};
inline constexpr int ampSlot = 4;

/// A circuit's worst case from the table; one the table does not know counts as a whole amp.
inline int worstUs(int slot, std::string_view name) {
    for (const auto& option : circuitSlots[static_cast<size_t>(slot)].options)
        if (option.name == name)
            return option.worstUs;
    return circuitSlots[ampSlot].shareUs;
}

inline bool offers(const CircuitSlot& slot, std::string_view name) {
    for (const auto& option : slot.options)
        if (option.name == name && option.worstUs <= slot.shareUs)
            return true;
    return false;
}

} // namespace livewdf::chain
