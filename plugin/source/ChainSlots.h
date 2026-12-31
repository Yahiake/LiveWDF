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
/// p80. liteUs is what another device with a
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
    {"Dan Armstrong Orange Squeezer", 85, 0, 85},
    {"Altec-436C", 180, 0, 52},
    {"SPL Transient Designer 9842 DET Model", 210, 0, 27},
    {"dbx-160-VU", 380, 0, 58},
    {"Manley-Variable-Mu", 560, 0, 50},
    {"API-2500", 520, 0, 46},
    {"Origin Effects Cali76 FET Compressor (Circuit Approximation)", 240, 0, 240},
    {"dbx 902 De-Esser", 300, 0, 60},
    {"Empirical Labs FATSO EL7", 320, 0, 36},
    {"Pye-4060", 320, 0, 52},
    {"SSL-4000-G-Bus-Compressor", 260, 0, 50},
    {"SSL-G-Comp-500", 340, 0, 42},
    {"Neve-33609J", 1256, 0, 64},
    {"Gates-Sta-Level-M5167", 340, 0, 50},
    {"EMI-RS124", 220, 0, 48},
    {"Diamond CPR-1 (Quartz Reference)", 430, 0, 38},
    {"MXR Dyna Comp CA3080", 720, 0, 30},
    {"Fairchild-660", 1100, 0, 41},
    {"Teletronix-LA-2A", 550, 0, 38},
    {"ADR-Compex-F760X-RS", 890, 0, 58},
    {"UREI-1176LN-Rev-D", 1700, 0, 39},
    {"Lindell-7X-500-VIN", 840, 0, 58},
    {"Drawmer-OC1", 360, 0, 37},
    {"FMR-RNLA7239", 570, 0, 47},
    {"Boss CS-3 Compression Sustainer (August 1986)", 1400, 0, 470},
    {"UREI-LA-3A", 2600, 0, 40},
};
/// A Neural Amp Modeler capture the player loads from a file, offered in the drive and amp slots; desktop only for now.
/// Its cost is an A1 standard capture's until a file loads and is timed.
inline constexpr std::string_view namCapture = "NAM Capture (DSP)";
inline constexpr Option overdrives[] = {
    {"MXR Micro Amp", 50, 0, 36},
    {"Ibanez TS_808", 110, 0, 36},
    {"DOD 250 Overdrive Preamp Gray", 82, 0, 27},
    {"Klon Centaur", 190, 0, 36},
    {"Boss SD-1 Super OverDrive", 260, 0, 36},
    {"API 312 Preamp VP312 Rev A", 140, 0, 46},
    {"Colorsound Power Boost 18V", 220, 0, 36},
    {"Dallas Rangemaster Treble Booster", 32, 0, 27}, // Full estimated from its one transistor, not measured
    {"Marshall Bluesbreaker Mk I", 190, 0, 36},
    {"Nobels ODR-1 Natural Overdrive", 700, 0, 26},
    {"Neve 1073 Line Preamp EH10023", 390, 0, 29},
    {"MCI JH-400B Mic Preamp 43E241", 560, 0, 28},
    {"Boss BD-2 Blues Driver", 2300, 0, 36},
    {"K-AD1 Azusa Driver", 250, 0, 36},
    {"K-MD1 Mio Driver", 260, 0, 36},
    {"K-YD1 Yui Driver", 150, 0, 36},
#if LIVEWDF_NAM
    {namCapture, 312},
#endif
};
inline constexpr Option distortions[] = {
    {"Mosrite Fuzzrite Silicon", 99, 0, 31},
    {"Pro Co RAT LM308", 180, 0, 36},
    {"MXR Distortion+", 83, 0, 27}, // Full estimated from the DOD 250, the same LM741 and diode pair, not measured
    {"Marshall Guv'nor", 190, 0, 36},
    {"Boss DS-1A Distortion", 360, 0, 28},
    {"Fuzz Face", 130, 0, 29},
    {"Thermionic-Culture-Vulture", 340, 0, 32},
    {"Roger Mayer Octavia Transistor", 700, 0, 38},
    {"ZVEX Fuzz Factory", 250, 0, 36},
    {"Boss HM-2 Heavy Metal", 1028, 0, 36},
    {"Boss MT-2 Metal Zone", 2800, 0, 36},
    {"Boss DS-2 Turbo Distortion", 2300, 0, 40},
    {"EHX Big Muff Pi Ram's Head Violet", 640, 0, 36},
    {"Sola Sound Tone Bender Professional Mk II", 380, 0, 29},
    {"Maestro FZ-1 Fuzz-Tone 1962", 360, 0, 29},
    {"Jordan Boss Tone", 160, 0, 36},
    {"MSA Pedal Steel Fuzz", 170, 0, 36},
    {"UMI Buzz Tone & Volume Expander", 87, 0, 36},
#if LIVEWDF_NAM
    {namCapture, 312},
#endif
};
/// The Gate slot's lightest option is the rig's own DSP, not a circuit, like the Leslie.
inline constexpr std::string_view noiseGate = "NS-2 (DSP)";
inline constexpr Option gates[] = {
    {noiseGate, 5}, // estimated from its code, not measured
    {"Boss NS-2 Noise Suppressor", 720, 0, 690},
    {"ISP Decimator II G String (Noise Terminator Reference)", 950, 0, 290},
    {"Drawmer-DS201", 3800, 0, 640},
};
inline constexpr Option amps[] = {
    {"Ampeg B-15N Portaflex", 40, 310, 32},
    {"Ampeg VT-40", 607, 350, 47}, // Full estimated from the 5150 and Twin, not measured
    {"Fender Tweed Champ 5F1", 40, 52, 42},
    {"Fender Princeton Reverb AA1164", 40, 210, 45},
    {"Orange OR120 Graphic MkII", 40, 380, 36},
    {"Orange OR100", 40, 380, 47}, // Full is the OR120's, not measured
    {"Vox AC30", 75, 320, 57},
    {"Marshall 1959 Super Lead", 71, 360, 57},
    {"Marshall Major 1967", 71, 360, 55}, // Full is the 1959's, not measured
    {"Fender Bassman 5F6-A", 77, 290, 57},
    {"Hiwatt DR103", 77, 370, 45},
    {"Fender Twin Reverb AB763", 87, 290, 45},
    {"Fender Dual Showman AB763", 87, 290, 33}, // Full is the Twin's, not measured
    {"Vox AC15 No. 3 - EF86 Normal", 40, 350, 57},
    {"ENGL E530", 130, 41, 46},
    {"Diezel VH4", 190, 360, 49}, // Full is the Dual Rectifier's preamp and the 1959's power, not measured
    {"Marshall JCM800 2203", 93, 340, 47},
    {"Roland JC-120", 340, 38, 33},
    {"Fender Deluxe Reverb AB763", 100, 400, 34},
    {"Peavey 5150", 120, 630, 46},
    {"EVH 5150 III 100S Stealth", 170, 580, 47},
    {"Marshall JTM45", 86, 380, 36},
    {"Orange Rockerverb 50w", 130, 340, 48},
    {"Laney GH100L", 210, 360, 50},
    {"Mesa Boogie Dual Rectifier", 190, 450, 44},
    {"Mesa Boogie Triple Rectifier", 190, 680, 39}, // Full is the Dual's, power scaled by six tubes over four, not measured
    {"Fender Super Reverb AB763", 276, 273, 57},
    {"Fender Tweed Deluxe 5E3", 300, 200, 57},
    {"Marshall 2555 Silver Jubilee", 410, 260, 47},
    {"Soldano SLO-100", 140, 360, 50},
    {"Marshall Valvestate 8100 - Boost Channel", 770, 30, 36},
    {"Peavey Decade", 910, 0, 36}, // its Lite is the whole amp
    {"Mesa Boogie Mark IIC+", 300, 360, 50},
    {"Matchless DC30", 130, 290, 57},
    {"Sunn Model T", 90, 440, 45},
    {"Orange Thunderverb 50w", 38, 0, 27}, // no power stage in the drawing
    {"Mike Morin Preamp", 120, 0, 36}, // the Thunderverb's scaled by part count, not measured
    {"Ampeg VH140C", 580, 0, 25}, // the K-AD1's scaled by its heavier channel's part count, not measured
    {"Fender MH-500 Metalhead", 520, 0, 25}, // the K-AD1's scaled by its heaviest channel's part count, not measured
    {"Ceriatone Molecular 100", 410, 580, 35},
#if LIVEWDF_NAM
    {namCapture, 312},
#endif
};
/// The Mod slot's one option that is plain DSP, not a circuit; its stub sheet in schematics/ names the knobs.
inline constexpr std::string_view leslie = "Leslie Rotary Speaker (DSP)";
inline constexpr Option modulations[] = {
    {leslie, 50}, // estimated from its code, not measured
    {"Boss BF-2 Flanger", 520, 0, 180},
    {"EHX Electric Mistress 9V", 430, 0, 180},
    {"EHX Small Clone MN3007", 290, 0, 200},
    {"Boss CE-2 Chorus", 310, 0, 180},
    {"Boss TR-2 Tremolo", 490, 0, 330},
    {"MXR Phase 90 Script", 530, 0, 83},
    {"MXR M234 Analog Chorus", 990, 0, 140},
    {"Shin-ei Univox Uni-Vibe 915", 1300, 0, 460},
    {"EHX Small Stone Issue J", 1900, 0, 140},
};
inline constexpr Option eqs[] = {
    {"Trident Series 80B Four-Band EQ S800", 140, 0, 28},
    {"Maag EQ4-500 Parallel Circuit Model", 85, 0, 24},
    {"Helios Type 69 Musicland EQ", 319, 0, 32},
    {"Harrison 32-Series 3232 Channel EQ", 440, 0, 27},
    {"Trident A-Range 1038 Four-Band EQ ED3001", 407, 0, 32},
    {"SSL 4000 E 82E242 Black EQ", 430, 0, 29},
    {"API 560 Graphic EQ Gyrator Model", 310, 0, 32},
    {"Motown Graphic EQ", 320, 0, 31},
    {"Drawmer-MQ-2", 2400, 0, 27},
    {"Pultec MEQ-5 Mid-Range Equalizer", 330, 0, 32},
    {"Neve 1081 Gold Label Equalizer", 748, 0, 33},
    {"API 550A Proportional-Q Circuit Model", 400, 0, 25},
    {"GML 8200 Series II Circuit Model", 450, 0, 21},
    {"BBE 482i Sonic Maximizer Channel B", 750},
    {"Pultec EQP-1A Program Equalizer", 370, 0, 30},
    {"Sontec MES-432C-9 Circuit Model", 350, 0, 28},
    {"MXR M108S Ten Band EQ (Rev E Reference)", 540, 0, 45},
    {"UREI 545 Parametric Equalizer", 4400, 0, 28},
    {"Boss GE-7 Equalizer", 610, 0, 37},
    {"Boss PQ-4 Parametric EQ", 1300, 0, 42},
    {"Manley Massive Passive Standard Circuit Model", 2000, 0, 30},
    {"Aphex Aural Exciter Type B", 460, 0, 50},
    {"Soundcraft Series 600 Mono Input", 2400, 0, 34},
};
inline constexpr Option wahs[] = {
    {"Dunlop Cry Baby GCB-95", 85, 0, 27},
    {"Musitronics Mu-Tron III", 820, 0, 28},
};

/// The Delay slot's two echoes are the rig's own DSP, not circuits, like the Leslie.
inline constexpr std::string_view digitalEcho = "Digital Echo (DSP)", tapeEcho = "Tape Echo (DSP)";
inline constexpr Option delays[] = {
    {digitalEcho, 30}, // estimated from its code, not measured
    {tapeEcho, 40},    // estimated from its code, not measured
    {"EHX Deluxe Memory Man", 850, 0, 410},
    {"Boss DM-2 Analog Delay", 1900, 0, 250},
    {"MXR Carbon Copy Analog Delay", 1300, 0, 560},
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

/// An all-Lite chain plays on the audio thread until its blocks there, over the last 32 or so, add up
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
