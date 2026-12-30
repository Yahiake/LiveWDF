#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

#ifndef LIVEWDF_RIG
#define LIVEWDF_RIG 0
#endif
#ifndef LIVEWDF_SYNTH
#define LIVEWDF_SYNTH 0
#endif
#ifndef LIVEWDF_NAM
#define LIVEWDF_NAM 0
#endif

namespace livewdf::chain {

/// LiveWDF Rig plays the whole chain; LiveWDF plays the amp slot alone.
inline constexpr bool rig = LIVEWDF_RIG;
/// LiveWDF Synth takes MIDI and plays instruments.
inline constexpr bool synth = LIVEWDF_SYNTH;

/// A factory circuit a slot offers, with its p99.9 cost per 128-sample block at 48 kHz in Preview at recorded level past
/// the first two seconds; an amp's is its preamp, which is what it costs on Light, and powerUs is what Full adds, at its
/// p80 because the per-chunk profile fallback covers the power section's tail. liteUs is what another device with a
/// Lite costs on it, worstUs then being its Full; an amp's liteUs has both sections on Lite.
struct Option {
    std::string_view name;
    int worstUs;
    int powerUs = 0;
    int liteUs = 0;
};

/// Each slot holds one kind of circuit; with every circuit on its own core, one that fits a stage's share fits the chain.
struct CircuitSlot {
    const char* id;
    const char* title;
    int shareUs;
    std::span<const Option> options;
};

inline constexpr Option compressors[] = {
    {"Dan Armstrong Orange Squeezer", 158, 0, 476},
    {"Altec-436C", 594, 0, 45},
    {"SPL Transient Designer 9842 DET Model", 711, 0, 27},
    {"dbx-160-VU", 657, 0, 29},
    {"Manley-Variable-Mu", 587, 0, 98},
    {"API-2500", 811, 0, 54}, // its Lite and the two SSLs' measured on the home box, about a third slower than the laptop
    {"Origin Effects Cali76 FET Compressor (Circuit Approximation)", 446, 0, 811},
    {"dbx 902 De-Esser", 1013, 0, 46},
    {"Empirical Labs FATSO EL7", 1093, 0, 50},
    {"Pye-4060", 1087, 0, 28},
    {"SSL-4000-G-Bus-Compressor", 992, 0, 67},
    {"SSL-G-Comp-500", 1400, 0, 61},
    {"Neve-33609J", 1256, 0, 108},
    {"Gates-Sta-Level-M5167", 1144, 0, 46},
    {"EMI-RS124", 748, 0, 73},
    {"Diamond CPR-1 (Quartz Reference)", 802, 0, 45},
    {"MXR Dyna Comp CA3080", 1337, 0, 34},
    {"Fairchild-660", 1370, 0, 94},
    {"Teletronix-LA-2A", 1611, 0, 116},
    {"ADR-Compex-F760X-RS", 1246, 0, 29},
    {"UREI-1176LN-Rev-D", 6661, 0, 76},
    {"Lindell-7X-500-VIN", 7950, 0, 44},
    {"Drawmer-OC1", 450, 0, 39},
    {"FMR-RNLA7239", 700, 0, 36}, // 700 is estimated from the Drawmer OC1 by Preview render time, not measured
    {"Boss CS-3 Compression Sustainer (August 1986)", 2504, 0, 868},
    {"UREI-LA-3A", 7421, 0, 42},
};
/// A Neural Amp Modeler capture the player loads from a file, offered in the drive and amp slots; desktop only for now.
/// Its cost is an A1 standard capture's until a file loads and is timed.
inline constexpr std::string_view namCapture = "NAM Capture (DSP)";
inline constexpr Option overdrives[] = {
    {"MXR Micro Amp", 66, 0, 42},
    {"Ibanez TS_808", 144, 0, 42},
    {"DOD 250 Overdrive Preamp Gray", 109, 0, 29},
    {"Klon Centaur", 244, 0, 42},
    {"Boss SD-1 Super OverDrive", 335, 0, 42},
    {"API 312 Preamp VP312 Rev A", 301, 0, 42},
    {"Colorsound Power Boost 18V", 291, 0, 42},
    {"Dallas Rangemaster Treble Booster", 120, 0, 29}, // Full estimated from its one transistor, not measured
    {"Marshall Bluesbreaker Mk I", 244, 0, 42},
    {"Nobels ODR-1 Natural Overdrive", 930, 0, 28},
    {"Neve 1073 Line Preamp EH10023", 832, 0, 23},
    {"MCI JH-400B Mic Preamp 43E241", 1220, 0, 24},
    {"Boss BD-2 Blues Driver", 2267, 0, 42},
    {"K-AD1 Azusa Driver", 332, 0, 42}, // the split-rail drawings' Batocera figures scaled by part count, not measured
    {"K-MD1 Mio Driver", 337, 0, 42},
    {"K-YD1 Yui Driver", 191, 0, 42},
#if LIVEWDF_NAM
    {namCapture, 312},
#endif
};
inline constexpr Option distortions[] = {
    {"Mosrite Fuzzrite Silicon", 187, 0, 35},
    {"Pro Co RAT LM308", 231, 0, 42},
    {"MXR Distortion+", 110, 0, 29}, // Full estimated from the DOD 250, the same LM741 and diode pair, not measured
    {"Marshall Guv'nor", 252, 0, 42},
    {"Boss DS-1A Distortion", 474, 0, 31},
    {"Fuzz Face", 485, 0, 32},
    {"Thermionic-Culture-Vulture", 724, 0, 30},
    {"Roger Mayer Octavia Transistor", 1013, 0, 44},
    {"ZVEX Fuzz Factory", 931, 0, 42},
    {"Boss HM-2 Heavy Metal", 1028, 0, 42},
    {"Boss MT-2 Metal Zone", 1898, 0, 42},
    {"Boss DS-2 Turbo Distortion", 2259, 0, 47},
    {"EHX Big Muff Pi Ram's Head Violet", 2308, 0, 41},
    {"Sola Sound Tone Bender Professional Mk II", 1502, 0, 32},
    {"Maestro FZ-1 Fuzz-Tone 1962", 1365, 0, 32},
    {"Jordan Boss Tone", 257, 0, 42}, // Batocera, scaled by the TS808, Fuzz Face and JCM800 rows; its costliest version
    {"MSA Pedal Steel Fuzz", 253, 0, 42},
    {"UMI Buzz Tone & Volume Expander", 331, 0, 42},
#if LIVEWDF_NAM
    {namCapture, 312},
#endif
};
/// The Gate slot's lightest option is the rig's own DSP, not a circuit, like the Leslie.
inline constexpr std::string_view noiseGate = "NS-2 (DSP)";
inline constexpr Option gates[] = {
    {noiseGate, 5}, // estimated from its code, not measured
    {"Boss NS-2 Noise Suppressor", 945, 0, 905},
    {"ISP Decimator II G String (Noise Terminator Reference)", 1899, 0, 684},
    {"Drawmer-DS201", 2124, 0, 706},
};
inline constexpr Option amps[] = {
    {"Ampeg B-15N Portaflex", 45, 380, 36},
    {"Ampeg VT-40", 607, 350, 57}, // Full estimated from the 5150 and Twin, not measured
    {"Fender Tweed Champ 5F1", 79, 64, 50},
    {"Fender Princeton Reverb AA1164", 105, 257, 54},
    {"Orange OR120 Graphic MkII", 84, 462, 42},
    {"Orange OR100", 84, 462, 56}, // Full is the OR120's, not measured
    {"Vox AC30", 235, 392, 70},
    {"Marshall 1959 Super Lead", 222, 435, 70},
    {"Marshall Major 1967", 222, 435, 68}, // Full is the 1959's, not measured
    {"Fender Bassman 5F6-A", 240, 349, 70},
    {"Hiwatt DR103", 241, 450, 54},
    {"Fender Twin Reverb AB763", 271, 350, 54},
    {"Fender Dual Showman AB763", 271, 350, 37}, // Full is the Twin's, not measured
    {"Vox AC15 No. 3 - EF86 Normal", 105, 432, 70},
    {"ENGL E530", 406, 50, 55},
    {"Diezel VH4", 567, 435, 59}, // Full is the Dual Rectifier's preamp and the 1959's power, not measured
    {"Marshall JCM800 2203", 401, 435, 57},
    {"Roland JC-120", 574, 46, 37},
    {"Fender Deluxe Reverb AB763", 502, 476, 39},
    {"Peavey 5150", 601, 4083, 55},
    {"EVH 5150 III 100S Stealth", 522, 1801, 57},
    {"Marshall JTM45", 268, 467, 41},
    {"Orange Rockerverb 50w", 382, 417, 58},
    {"Laney GH100L", 648, 435, 60},
    {"Mesa Boogie Dual Rectifier", 567, 557, 53},
    {"Mesa Boogie Triple Rectifier", 567, 836, 46}, // Full is the Dual's, power scaled by six tubes over four, not measured
    {"Fender Super Reverb AB763", 276, 273, 70},
    {"Fender Tweed Deluxe 5E3", 918, 248, 70},
    {"Marshall 2555 Silver Jubilee", 1274, 317, 57},
    {"Soldano SLO-100", 436, 435, 61},
    {"Marshall Valvestate 8100 - Boost Channel", 1324, 37, 41},
    {"Peavey Decade", 1567, 0, 42}, // its Lite is the whole amp
    {"Mesa Boogie Mark IIC+", 924, 435, 60},
    {"Matchless DC30", 387, 349, 70}, // the 493/310 Batocera figures scaled by enabled part count, not re-timed
    {"Sunn Model T", 280, 534, 54},
    {"Orange Thunderverb 50w", 117, 0, 29}, // no power stage in the drawing
    {"Mike Morin Preamp", 179, 0, 42}, // the Thunderverb's scaled by part count, not measured
    {"Ampeg VH140C", 996, 0, 27}, // the K-AD1's scaled by its heavier channel's part count, not measured
    {"Fender MH-500 Metalhead", 901, 0, 27}, // the K-AD1's scaled by its heaviest channel's part count, not measured
    {"Ceriatone Molecular 100", 1284, 712, 40}, // median of three on one busy P core, where the 2203 reads 345, 474, 51
#if LIVEWDF_NAM
    {namCapture, 312},
#endif
};
/// The Mod slot's one option that is plain DSP, not a circuit; its stub sheet in schematics/ names the knobs.
inline constexpr std::string_view leslie = "Leslie Rotary Speaker (DSP)";
inline constexpr Option modulations[] = {
    {leslie, 50}, // estimated from its code, not measured
    {"Boss BF-2 Flanger", 776, 0, 571}, // Lite: laptop paced p99.9 / 0.861
    {"EHX Electric Mistress 9V", 1370, 0, 580}, // Lite: laptop paced p99.9 / 0.861
    {"EHX Small Clone MN3007", 933, 0, 626}, // Lite: laptop paced p99.9 / 0.861
    {"Boss CE-2 Chorus", 980, 0, 567},
    {"Boss TR-2 Tremolo", 1645, 0, 1051},
    {"MXR Phase 90 Script", 1635, 0, 268},
    {"MXR M234 Analog Chorus", 2253, 0, 427},
    {"Shin-ei Univox Uni-Vibe 915", 3094, 0, 1479},
    {"EHX Small Stone Issue J", 6428, 0, 428},
};
inline constexpr Option eqs[] = {
    {"Trident Series 80B Four-Band EQ S800", 169, 0, 61},
    {"Maag EQ4-500 Parallel Circuit Model", 185, 0, 48},
    {"Helios Type 69 Musicland EQ", 319, 0, 57},
    {"Harrison 32-Series 3232 Channel EQ", 539, 0, 59},
    {"Trident A-Range 1038 Four-Band EQ ED3001", 407, 0, 52},
    {"SSL 4000 E 82E242 Black EQ", 540, 0, 53},
    {"API 560 Graphic EQ Gyrator Model", 675, 0, 88},
    {"Motown Graphic EQ", 680, 0, 57},
    {"Drawmer-MQ-2", 1900, 0, 27}, // estimated from the previous card by Preview render time, not measured
    {"Pultec MEQ-5 Mid-Range Equalizer", 707, 0, 44},
    {"Neve 1081 Gold Label Equalizer", 748, 0, 64},
    {"API 550A Proportional-Q Circuit Model", 869, 0, 57},
    {"GML 8200 Series II Circuit Model", 981, 0, 43},
    {"BBE 482i Sonic Maximizer Channel B", 939},
    {"Pultec EQP-1A Program Equalizer", 797, 0, 54},
    {"Sontec MES-432C-9 Circuit Model", 762, 0, 68},
    {"MXR M108S Ten Band EQ (Rev E Reference)", 1160, 0, 60},
    {"UREI 545 Parametric Equalizer", 1837, 0, 71},
    {"Boss GE-7 Equalizer", 1319, 0, 47},
    {"Boss PQ-4 Parametric EQ", 1536, 0, 55},
    {"Manley Massive Passive Standard Circuit Model", 1754, 0, 57},
    {"Aphex Aural Exciter Type B", 6507, 0, 42},
    {"Soundcraft Series 600 Mono Input", 21792, 0, 42},
};
inline constexpr Option wahs[] = {
    {"Dunlop Cry Baby GCB-95", 274, 0, 29},
    {"Musitronics Mu-Tron III", 3145, 0, 31},
};

/// The Delay slot's two echoes are the rig's own DSP, not circuits, like the Leslie.
inline constexpr std::string_view digitalEcho = "Digital Echo (DSP)", tapeEcho = "Tape Echo (DSP)";
inline constexpr Option delays[] = {
    {digitalEcho, 30}, // estimated from its code, not measured
    {tapeEcho, 40},    // estimated from its code, not measured
    {"EHX Deluxe Memory Man", 1251, 0, 600}, // Lite: laptop paced p99.9 / 0.861
    {"Boss DM-2 Analog Delay", 1927, 0, 359}, // Lite: laptop paced p99.9 / 0.861
    {"MXR Carbon Copy Analog Delay", 2990, 0, 825},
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
inline constexpr int ampSlot = 4, modulationSlot = 5, delaySlot = 8;
/// A cable from a slot's send jack names its source as this plus the slot.
inline constexpr int sendSource = 16;

/// The rig's blocks: the circuit slots, then the cab and reverb, played in the player's order, and the loop's end, where
/// the amp's power section plays: blocks between the amp and it sit in the amp's effects loop.
inline constexpr int cabUnit = static_cast<int>(circuitSlots.size()), reverbUnit = cabUnit + 1, loopEnd = cabUnit + 2, unitCount = cabUnit + 3;
using Order = std::array<int, unitCount>;
inline constexpr Order defaultOrder{3, 7, 0, 1, 2, ampSlot, 5, 6, loopEnd, cabUnit, delaySlot, reverbUnit};
/// Above the packed order, a bit per unit the player removed from the rig: the cab and the reverb.
inline constexpr int removedShift = 4 * unitCount;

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

/// An order saved while the echo was a block of its own, numbered right after the cab: without it.
inline constexpr std::uint64_t withoutEcho(std::uint64_t word, int circuits) {
    std::uint64_t kept = 0;
    for (int i = 0, shift = 0; i < circuits + 3; ++i, word >>= 4)
        if (const auto unit = word & 15; unit != static_cast<std::uint64_t>(circuits + 1)) {
            kept |= (unit > static_cast<std::uint64_t>(circuits + 1) ? unit - 1 : unit) << shift;
            shift += 4;
        }
    return kept;
}

/// An order saved when the rig had fewer circuit slots or its loop ended at the cab: the units numbered after the slots
/// move up, each new slot goes in after the unit it follows in the default order, and the loop ends just before the cab.
inline constexpr Order upgrade(std::uint64_t word, int circuits) {
    Order order{};
    auto end = order.begin() + circuits + 2;
    for (auto at = order.begin(); at != end; ++at, word >>= 4) {
        const int unit = static_cast<int>(word & 15);
        *at = unit < circuits ? unit : unit + cabUnit - circuits;
    }
    const auto cab = std::ranges::find(order.begin(), end, cabUnit);
    std::shift_right(cab, ++end, 1);
    *cab = loopEnd;
    for (int slot = circuits; slot < cabUnit; ++slot, ++end) {
        const auto after = std::ranges::find(order.begin(), end, *(std::ranges::find(defaultOrder, slot) - 1));
        if (after == end)
            return {};
        std::shift_right(after + 1, end + 1, 1);
        *(after + 1) = slot;
    }
    return order;
}

/// `order` with `unit` moved in just before `before`, or to the end for -1.
inline Order moved(Order order, int unit, int before) {
    const auto end = std::remove(order.begin(), order.end(), unit);
    const auto at = before < 0 ? end : std::find(order.begin(), end, before);
    std::move_backward(at, end, end + 1);
    *at = unit;
    return order;
}

inline bool valid(const Order& order) {
    std::array<bool, unitCount> seen{};
    for (const int unit : order) {
        if (unit < 0 || unit >= unitCount || seen[static_cast<size_t>(unit)])
            return false;
        seen[static_cast<size_t>(unit)] = true;
    }
    return std::ranges::find(order, ampSlot) < std::ranges::find(order, loopEnd);
}

inline bool offers(const CircuitSlot& slot, std::string_view name) {
    for (const auto& option : slot.options)
        if (option.name == name)
            return true;
    return false;
}

/// The kind a device plays as, the slot being only its place in the chain: the slot's own kind when it offers the device,
/// so a capture several kinds offer keeps the one its slot is named for, else the first kind that offers it.
inline int kindOf(int slot, std::string_view name) {
    if (slot == ampSlot || offers(circuitSlots[static_cast<size_t>(slot)], name))
        return slot;
    for (int kind = 0; kind < cabUnit; ++kind)
        if (kind != ampSlot && offers(circuitSlots[static_cast<size_t>(kind)], name))
            return kind;
    return slot;
}

inline const Option* option(std::string_view name) {
    for (const auto& stage : circuitSlots)
        for (const auto& entry : stage.options)
            if (entry.name == name)
                return &entry;
    return nullptr;
}

/// A circuit's worst case from the table, whichever slot plays it; one the table does not know counts as a whole amp.
inline int worstUs(int slot, std::string_view name) {
    const auto* found = option(name);
    return found != nullptr ? found->worstUs : circuitSlots[static_cast<size_t>(slot)].shareUs;
}

/// What a Full power amp costs on top of the amp's Light cost.
inline int powerUs(std::string_view name) {
    const auto* found = option(name);
    return found != nullptr ? found->powerUs : 0;
}

/// The share of a block the pipeline plans per thread; the audio thread also plays the output effects.
inline constexpr double helperShare = .8, audioShare = .6;
/// An all-Lite chain within this share of a block plays on the audio thread alone.
inline constexpr double liteShare = .4;

/// Under the block bound an all-Lite chain plays on the audio thread until its blocks there, over the last 32 or so, add up
/// to a whole block beyond 60 % of each, a block counting at most 40 %: the table overestimates Lites, and a spike or a
/// few blocks just over 60 % are no reason to pay for a helper's hand-overs; a chain that does not fit goes after three
/// past the warm-up, and one the table puts over a whole block starts there. It comes back once the helpers' busy time
/// stays under 45 % of the block, or else blindly after 2000 blocks; once back it gets no second return until the audio
/// thread has held it for 2000 blocks, since the helpers' sum leaves out the audio thread's other work and could flap.
struct LitePlan {
    unsigned units = 0;
    int blocks = 0;
    bool pipelined = false, retried = false;
    float over = 0.f, busy = 0.f, late = 0.f;
    // Seconds of overload past 60 % of a block, leaking over a few seconds, that move a serial chain to the helpers: one
    // above about 65 % sustained goes in about a third of a second, while slow stretches of the chip (milliseconds) drain.
    static constexpr float kOverLeak = 2.7f, kOverMove = .133f;
    /// After a block of `seconds`: the chain's busy share of it, measured on the audio thread alone or summed over the
    /// helpers. The first 43 ms on the audio thread do not count: right after a load the clock is cold, and helpers
    /// taking their first jobs then stalled for tens of milliseconds.
    void played(float share, bool onHelpers, float seconds) noexcept {
        blocks = std::min(blocks + 1, 2000);
        if (onHelpers)
            busy = busy * 31.f / 32.f + (share > .45f ? 1.f : 0.f);
        else if (static_cast<float>(blocks) * seconds > .043f) {
            over = over * (1.f - seconds / kOverLeak) + std::clamp(share - .6f, 0.f, .4f) * seconds;
            // Late blocks in a row for longer than a slow stretch of the chip (~3.5 ms) move the chain at once.
            late = share > 1.f ? late + seconds : 0.f;
        }
        retried = retried && (onHelpers || blocks < 2000);
    }
    /// Before a block of the chain whose playing units are `chain`, 0 when not all Lite: whether helpers play it. A new
    /// chain starts on the audio thread whatever its table cost, which is a p99.9 figure: only measured blocks move it.
    bool helpers(unsigned chain) noexcept {
        if (std::exchange(units, chain) != chain)
            *this = {chain};
        const bool back = pipelined && !retried && ((blocks >= 64 && busy < .5f) || blocks >= 2000);
        if (back || (!pipelined && (over > kOverMove || late > .01f))) {
            retried = retried || back;
            pipelined = !pipelined;
            blocks = 0;
            over = busy = late = 0.f;
        }
        return pipelined;
    }
};

/// One pipeline thread: the units it plays, in the chain's order, and their table cost.
struct Group {
    std::vector<int> units;
    double us = 0.0;
};

/// Where the chain's pipeline threads start, for playback and the plan alike (greedy chains-on-chains partitioning):
/// neighbours share a thread while it is cheaper than its chunk hand-offs and they fit `budgetUs`; a heavy stage, or
/// one `alone`, gets its own, and a cheap tail joins the thread before where it fits. Past `helpers` helpers the two
/// neighbouring threads with the smallest sum share one. Per stage: `us`, `alone`, `starts`. Returns the thread count.
/// Runs on the audio thread, so it allocates nothing.
inline int split(std::span<const double> us, std::span<const bool> alone, double budgetUs, std::size_t helpers, std::span<bool> starts) {
    constexpr double stageUs = 300.0;
    const int count = static_cast<int>(us.size());
    int threads = 0, last = 0;
    double cost = 0.0, before = 0.0;
    bool kept = false, afterAlone = false;
    for (int k = 0; k < count; ++k) {
        const auto at = static_cast<std::size_t>(k);
        starts[at] = k == 0 || cost >= stageUs || us[at] >= stageUs || alone[at] || afterAlone || cost + us[at] > budgetUs;
        if (starts[at]) {
            ++threads, last = k, before = cost, cost = 0.0;
            kept = alone[at] || afterAlone;
        }
        afterAlone = alone[at];
        cost += us[at];
    }
    if (threads > 1 && cost < stageUs && !kept && before + cost <= budgetUs)
        starts[static_cast<std::size_t>(last)] = false, --threads;
    for (; threads > static_cast<int>(helpers) + 1; --threads) {
        int pick = 0, from = 0;
        double best = std::numeric_limits<double>::max(), previous = -1.0, sum = 0.0;
        for (int k = 1; k <= count; ++k) {
            sum += us[static_cast<std::size_t>(k - 1)];
            if (k < count && !starts[static_cast<std::size_t>(k)])
                continue;
            if (previous >= 0.0 && previous + sum <= best)
                best = previous + sum, pick = from;
            previous = sum, sum = 0.0, from = k;
        }
        starts[static_cast<std::size_t>(pick)] = false;
    }
    return threads;
}

/// The chain's costed units grouped as split() groups them. A unit in `alone` (a bit per unit) plays on a thread of its own.
inline std::vector<Group> group(std::span<const std::pair<int, double>> units, std::size_t helpers, double budgetUs, unsigned alone = 0) {
    std::array<double, unitCount> us{};
    std::array<bool, unitCount> own{}, starts{};
    const auto count = std::min(units.size(), us.size());
    for (std::size_t i = 0; i < count; ++i)
        us[i] = units[i].second, own[i] = (alone >> units[i].first & 1u) != 0;
    split({us.data(), count}, {own.data(), count}, budgetUs, helpers, {starts.data(), count});
    std::vector<Group> groups;
    for (std::size_t i = 0; i < count; ++i) {
        if (starts[i])
            groups.emplace_back();
        groups.back().units.push_back(units[i].first);
        groups.back().us += units[i].second;
    }
    return groups;
}

/// A pipeline helper's rank among the playing helpers, heaviest first: rank 0 plays on the fastest free core.
template <class Helper>
int rank(std::span<const Helper> helpers, std::size_t i) {
    return static_cast<int>(std::ranges::count_if(helpers, [&](const Helper& other) {
        return other.us > helpers[i].us || (other.us == helpers[i].us && &other < &helpers[i]);
    }));
}

/// What a circuit costs on Lite, its power amp included; its Full cost when its Lite is not measured, so nothing plans low.
inline int liteUs(int slot, std::string_view name) {
    const auto* found = option(name);
    const int full = worstUs(slot, name) + powerUs(name);
    return found == nullptr ? full : found->liteUs > 0 ? found->liteUs : found->powerUs > 0 ? found->worstUs : full;
}

/// The picker's featured devices per slot: iconic and light.
inline constexpr std::pair<std::string_view, std::string_view> featuredDevices[] = {
    {"gate", noiseGate},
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
    {"amp", "Marshall JCM800 2203"},
    {"amp", "Marshall 1959 Super Lead"},
    {"amp", "Vox AC30"},
    {"modulation", "Boss CE-2 Chorus"},
    {"modulation", "EHX Small Clone MN3007"},
    {"modulation", "Boss BF-2 Flanger"},
    {"modulation", "EHX Electric Mistress 9V"},
    {"eq", "SSL 4000 E 82E242 Black EQ"},
    {"eq", "Neve 1081 Gold Label Equalizer"},
    {"eq", "API 560 Graphic EQ Gyrator Model"},
    {"eq", "Helios Type 69 Musicland EQ"},
    {"delay", digitalEcho},
    {"delay", tapeEcho},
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

} // namespace livewdf::chain
