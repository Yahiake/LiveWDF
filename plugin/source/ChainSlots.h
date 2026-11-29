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

/// A factory circuit a slot offers, with its worst-case cost per 128-sample block at 48 kHz in Preview:
/// knobs at factory or dimed, the owner's take at +12 dB, measured on E-cores and scaled to the factory timing machine.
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
inline constexpr std::span<const Option> gates;
inline constexpr Option amps[] = {
    {"Fender Tweed Champ 5F1 - Input 1", 185},
    {"Roland JC-120", 337},
    {"Fender Tweed Deluxe 5E3 - Instrument", 450},
    {"ENGL E530 - Lead Hi Gain", 492},
    {"Ampeg B-15N Portaflex", 465},
    {"Vox AC15 No. 3 - EF86 Normal", 549},
    {"Orange OR120 Graphic MkII", 618},
    {"Orange Rockerverb 50w - Clean Channel", 700},
    {"Fender Twin Reverb AB763", 718},
    {"Fender Princeton Reverb AA1164", 619},
    {"Marshall Valvestate 8100 - Boost Channel", 558},
    {"Fender Bassman 5F6-A", 795},
    {"Hiwatt DR103", 943},
    {"Orange Rockerverb 50w - Dirty Channel", 957},
    {"Marshall 2555 Silver Jubilee - Lead", 950},
    {"Marshall 1959 Super Lead - Jumped", 1083},
    {"Mesa Boogie Dual Rectifier", 1187},
    {"Marshall JCM800 2203 - High Input", 1373},
};
inline constexpr std::span<const Option> modulations;
inline constexpr Option eqs[] = {
    {"Trident Series 80B Four-Band EQ S800", 69},
    {"Maag EQ4-500 Parallel Circuit Model", 73},
    {"Helios Type 69 Musicland EQ", 145},
};

inline constexpr std::array<CircuitSlot, 7> circuitSlots{{
    {"compressor", "COMP", 130, compressors},
    {"overdrive", "DRIVE", 125, overdrives},
    {"distortion", "DIST", 180, distortions},
    {"gate", "GATE", 0, gates},
    {"amp", "AMP", 1400, amps},
    {"modulation", "MOD", 0, modulations},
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
