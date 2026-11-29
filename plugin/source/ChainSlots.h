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

/// A factory circuit a slot offers, with its p99 cost per 128-sample block at 48 kHz in Preview with every knob
/// at maximum, from the factory preset timings (amps there are timed as preamps, where the power-amp profile stands in).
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
    {"Fender Tweed Champ 5F1 - Input 1", 154},
    {"Roland JC-120", 216},
    {"Fender Tweed Deluxe 5E3 - Instrument", 306},
    {"Orange Rockerverb 50w - Clean Channel", 339},
    {"ENGL E530 - Lead Hi Gain", 360},
    {"Vox AC15 No. 3 - EF86 Normal", 398},
    {"Ampeg B-15N Portaflex", 459},
    {"Orange OR120 Graphic MkII", 484},
    {"Marshall Valvestate 8100 - Boost Channel", 524},
    {"Fender Princeton Reverb AA1164", 550},
    {"Fender Bassman 5F6-A", 756},
    {"Marshall 1959 Super Lead - Jumped", 858},
    {"Orange Rockerverb 50w - Dirty Channel", 918},
    {"Fender Twin Reverb AB763", 978},
    {"Fender Deluxe Reverb AB763", 1051},
    {"Vox AC30 - Top Boost", 1105},
    {"Marshall JCM800 2203 - High Input", 1145},
    {"Hiwatt DR103", 1172},
    {"Marshall 2555 Silver Jubilee - Lead", 1309},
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
