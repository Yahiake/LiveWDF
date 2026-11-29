#pragma once

#include <array>
#include <span>
#include <string_view>

namespace livewdf::chain {

/// A factory circuit a slot offers, with its measured worst-case cost per 128-sample block at 48 kHz in Preview.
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

inline constexpr Option compressors[] = {{"MXR Dyna Comp CA3080", 0}};
inline constexpr Option overdrives[] = {{"Ibanez TS_808", 0}};
inline constexpr Option distortions[] = {{"Pro Co RAT LM308", 0}};
inline constexpr Option gates[] = {{"Boss NS-2 Noise Suppressor", 0}};
inline constexpr Option amps[] = {{"Fender Deluxe Reverb AB763", 0}};
inline constexpr Option modulations[] = {{"Boss CE-2 Chorus", 0}};
inline constexpr Option eqs[] = {{"Boss GE-7 Equalizer", 0}};

inline constexpr std::array<CircuitSlot, 7> circuitSlots{{
    {"compressor", "COMP", 0, compressors},
    {"overdrive", "DRIVE", 0, overdrives},
    {"distortion", "DIST", 0, distortions},
    {"gate", "GATE", 0, gates},
    {"amp", "AMP", 0, amps},
    {"modulation", "MOD", 0, modulations},
    {"eq", "EQ", 0, eqs},
}};
inline constexpr int ampSlot = 4;

inline bool offers(const CircuitSlot& slot, std::string_view name) {
    for (const auto& option : slot.options)
        if (option.name == name && option.worstUs <= slot.shareUs)
            return true;
    return false;
}

} // namespace livewdf::chain
