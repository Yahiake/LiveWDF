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

/// What a device starts on when it is added: bit 0 the device's or the power amp's Lite, bit 1 an amp's preamp's.
enum class Start { full = 0, fullPreamp = 1, lite = 3 };

/// A factory circuit a slot offers, with its median cost per 128-sample block at 48 kHz in Preview at recorded level and
/// factory knobs, one channel; an amp's is its preamp, which is what it costs on Light, and powerUs is what Full adds.
/// liteUs is what another device with a Lite costs on it, worstUs then being its Full; an amp's liteUs has both sections on Lite.
/// fullP999Us is the 99.9th percentile of Full's blocks, 0 where it was not timed on the circuit's present solver.
struct Option {
    std::string_view name;
    int worstUs;
    int powerUs = 0;
    int liteUs = 0;
    int fullP999Us = 0;
    Start start = Start::lite;
};

/// Each slot holds one kind of circuit; with every circuit on its own core, one that fits a stage's share fits the chain.
struct CircuitSlot {
    const char* id;
    const char* title;
    int shareUs;
    std::span<const Option> options;
};

inline constexpr Option compressors[] = {
    {"Dan Armstrong Orange Squeezer", 69, 0, 64, 88},
    {"Altec-436C", 270, 0, 24},
    {"SPL Transient Designer 9842 DET Model", 71, 0, 6, 72},
    {"dbx-160-VU", 570, 0, 29},
    {"Manley-Variable-Mu", 260, 0, 23},
    {"API-2500", 180, 0, 20, 230},
    {"Origin Effects Cali76 FET Compressor (Circuit Approximation)", 90, 0, 90, 120},
    {"dbx 902 De-Esser", 380, 0, 31},
    {"Empirical Labs FATSO EL7", 120, 0, 13, 140},
    {"Pye-4060", 71, 0, 24},
    {"SSL-4000-G-Bus-Compressor", 220, 0, 23},
    {"SSL-G-Comp-500", 240, 0, 17},
    {"Neve-33609J", 830, 0, 33},
    {"Gates-Sta-Level-M5167", 550, 0, 23},
    {"EMI-RS124", 290, 0, 22},
    {"Diamond CPR-1 (Quartz Reference)", 320, 0, 12, 490},
    {"MXR Dyna Comp CA3080", 450, 0, 10},
    {"Fairchild-660", 1100, 0, 17},
    {"Teletronix-LA-2A", 370, 0, 14},
    {"ADR-Compex-F760X-RS", 240, 0, 29, 330},
    {"UREI-1176LN-Rev-D", 480, 0, 15, 670},
    {"Lindell-7X-500-VIN", 89, 0, 29, 260},
    {"Drawmer-OC1", 310, 0, 14, 360, Start::full},
    {"FMR-RNLA7239", 2300, 0, 21},
    {"Boss CS-3 Compression Sustainer (August 1986)", 200, 0, 71},
    {"UREI-LA-3A", 790, 0, 15, 1000},
};
/// A Neural Amp Modeler capture the player loads from a file, offered in the drive and amp slots; desktop only for now.
/// Its cost is an A1 standard capture's until a file loads and is timed.
inline constexpr std::string_view namCapture = "NAM Capture (DSP)";
inline constexpr Option overdrives[] = {
    {"MXR Micro Amp", 9, 0, 12},
    {"Ibanez TS_808", 32, 0, 12},
    {"DOD 250 Overdrive Preamp Gray", 37, 0, 9, 42},
    {"Klon Centaur", 86, 0, 12, 100, Start::full},
    {"Boss SD-1 Super OverDrive", 97, 0, 12},
    {"API 312 Preamp VP312 Rev A", 14, 0, 20},
    {"Colorsound Power Boost 18V", 74, 0, 12, 91},
    {"Dallas Rangemaster Treble Booster", 26, 0, 9, 32},
    {"Marshall Bluesbreaker Mk I", 51, 0, 12, 65, Start::full},
    {"Nobels ODR-1 Natural Overdrive", 110, 0, 9, 120, Start::full},
    {"Neve 1073 Line Preamp EH10023", 49, 0, 8, 90},
    {"MCI JH-400B Mic Preamp 43E241", 59, 0, 7, 76},
    {"Boss BD-2 Blues Driver", 430, 0, 12},
    {"K-AD1 Azusa Driver", 74, 0, 12},
    {"K-MD1 Mio Driver", 39, 0, 12, 44, Start::full},
    {"K-YD1 Yui Driver", 56, 0, 12, 57, Start::full},
#if LIVEWDF_NAM
    {namCapture, 312},
#endif
};
inline constexpr Option distortions[] = {
    {"Mosrite Fuzzrite Silicon", 54, 0, 10, 67, Start::full},
    {"Pro Co RAT LM308", 56, 0, 12, 78, Start::full},
    {"MXR Distortion+", 28, 0, 9, 0, Start::full},
    {"Marshall Guv'nor", 35, 0, 12, 0, Start::full},
    {"Boss DS-1A Distortion", 140, 0, 9, 210, Start::full},
    {"Fuzz Face", 45, 0, 10},
    {"Thermionic-Culture-Vulture", 430, 0, 10},
    {"Roger Mayer Octavia Transistor", 210, 0, 12, 360, Start::full},
    {"ZVEX Fuzz Factory", 85, 0, 12, 150, Start::full},
    {"Boss HM-2 Heavy Metal", 270, 0, 12, 360},
    {"Boss MT-2 Metal Zone", 230, 0, 12, 290, Start::full},
    {"Boss DS-2 Turbo Distortion", 600, 0, 13, 1100},
    {"EHX Big Muff Pi Ram's Head Violet", 140, 0, 12, 170, Start::full},
    {"Sola Sound Tone Bender Professional Mk II", 100, 0, 10, 140},
    {"Maestro FZ-1 Fuzz-Tone 1962", 170, 0, 10, 260, Start::full},
    {"Jordan Boss Tone", 310, 0, 12, 0, Start::full},
    {"MSA Pedal Steel Fuzz", 490, 0, 12},
    {"UMI Buzz Tone & Volume Expander", 230, 0, 12},
#if LIVEWDF_NAM
    {namCapture, 312},
#endif
};
/// The Gate slot's lightest option is the rig's own DSP, not a circuit, like the Leslie.
inline constexpr std::string_view noiseGate = "NS-2 (DSP)";
inline constexpr Option gates[] = {
    {noiseGate, 4}, // estimated from its code, not measured
    {"Boss NS-2 Noise Suppressor", 170, 0, 330, 250},
    {"ISP Decimator II G String (Noise Terminator Reference)", 180, 0, 91, 240, Start::full},
    {"Drawmer-DS201", 240, 0, 200, 0, Start::full},
};
inline constexpr Option amps[] = {
    {"Ampeg B-15N Portaflex", 32, 250, 11, 0, Start::full},
    {"Ampeg VT-40", 330, 190, 15},
    {"Fender Tweed Champ 5F1", 57, 75, 14},
    {"Fender Princeton Reverb AA1164", 46, 240, 15, 0, Start::full},
    {"Orange OR120 Graphic MkII", 32, 300, 12, 0, Start::full},
    {"Orange OR100", 34, 330, 15, 0, Start::fullPreamp},
    {"Vox AC30", 66, 280, 19, 0, Start::fullPreamp},
    {"Marshall 1959 Super Lead", 59, 290, 19},
    {"Marshall Major 1967", 93, 470, 18},
    {"Fender Bassman 5F6-A", 56, 210, 19, 0, Start::fullPreamp},
    {"Hiwatt DR103", 110, 530, 15},
    {"Fender Twin Reverb AB763", 89, 300, 15, 0, Start::fullPreamp},
    {"Fender Dual Showman AB763", 77, 260, 11},
    {"Vox AC15 No. 3 - EF86 Normal", 33, 290, 19, 0, Start::full},
    {"ENGL E530", 48, 15, 15, 0, Start::full},
    {"Diezel VH4", 110, 210, 16, 0, Start::fullPreamp},
    {"Marshall JCM800 2203", 94, 340, 15, 0, Start::fullPreamp},
    {"Roland JC-120", 44, 9, 11},
    {"Fender Deluxe Reverb AB763", 70, 280, 11},
    {"Peavey 5150", 92, 470, 15, 0, Start::fullPreamp},
    {"EVH 5150 III 100S Stealth", 88, 280, 15},
    {"Marshall JTM45", 56, 250, 12, 0, Start::fullPreamp},
    {"Orange Rockerverb 50w", 91, 240, 16, 0, Start::fullPreamp},
    {"Laney GH100L", 130, 220, 16},
    {"Mesa Boogie Dual Rectifier", 110, 270, 14, 0, Start::fullPreamp},
    {"Mesa Boogie Triple Rectifier", 120, 430, 13, 0, Start::fullPreamp},
    {"Fender Super Reverb AB763", 110, 270, 19},
    {"Fender Tweed Deluxe 5E3", 130, 85, 19, 0, Start::full},
    {"Marshall 2555 Silver Jubilee", 260, 160, 15, 0, Start::fullPreamp},
    {"Soldano SLO-100", 97, 250, 16},
    {"Marshall Valvestate 8100 - Boost Channel", 670, 49, 12},
    {"Peavey Decade", 100, 0, 12}, // its Lite is the whole amp
    {"Mesa Boogie Mark IIC+", 170, 200, 16, 0, Start::fullPreamp},
    {"Matchless DC30", 110, 240, 19},
    {"Sunn Model T", 98, 480, 15, 0, Start::fullPreamp},
    {"Orange Thunderverb 50w", 56, 0, 9, 0, Start::full}, // no power stage in the drawing
    {"Mike Morin Preamp", 140, 0, 12},
    {"Ampeg VH140C", 170, 0, 8, 220, Start::full},
    {"Fender MH-500 Metalhead", 11, 0, 8, 0, Start::full},
    {"Ceriatone Molecular 100", 420, 240, 12},
#if LIVEWDF_NAM
    {namCapture, 312},
#endif
};
/// The Mod slot's one option that is plain DSP, not a circuit; its stub sheet in schematics/ names the knobs.
inline constexpr std::string_view leslie = "Leslie Rotary Speaker (DSP)";
inline constexpr Option modulations[] = {
    {leslie, 35}, // estimated from its code, not measured
    {"Boss BF-2 Flanger", 250, 0, 140},
    {"EHX Electric Mistress 9V", 160, 0, 68},
    {"EHX Small Clone MN3007", 240, 0, 160},
    {"Boss CE-2 Chorus", 170, 0, 99},
    {"Boss TR-2 Tremolo", 400, 0, 260},
    {"MXR Phase 90 Script", 320, 0, 53, 420},
    {"MXR M234 Analog Chorus", 330, 0, 63},
    {"Shin-ei Univox Uni-Vibe 915", 820, 0, 360, 1200},
    {"EHX Small Stone Issue J", 1300, 0, 90},
};
inline constexpr Option eqs[] = {
    {"Trident Series 80B Four-Band EQ S800", 26, 0, 10},
    {"Maag EQ4-500 Parallel Circuit Model", 25, 0, 6},
    {"Helios Type 69 Musicland EQ", 180, 0, 15, 250},
    {"Harrison 32-Series 3232 Channel EQ", 39, 0, 11},
    {"Trident A-Range 1038 Four-Band EQ ED3001", 120, 0, 15, 360},
    {"SSL 4000 E 82E242 Black EQ", 46, 0, 11},
    {"API 560 Graphic EQ Gyrator Model", 49, 0, 14},
    {"Motown Graphic EQ", 200, 0, 14},
    {"Drawmer-MQ-2", 1700, 0, 6},
    {"Pultec MEQ-5 Mid-Range Equalizer", 260, 0, 15},
    {"Neve 1081 Gold Label Equalizer", 330, 0, 17},
    {"API 550A Proportional-Q Circuit Model", 120, 0, 8},
    {"GML 8200 Series II Circuit Model", 81, 0, 3, 86},
    {"BBE 482i Sonic Maximizer Channel B", 380, 0, 250},
    {"Pultec EQP-1A Program Equalizer", 340, 0, 13},
    {"Sontec MES-432C-9 Circuit Model", 38, 0, 14},
    {"MXR M108S Ten Band EQ (Rev E Reference)", 40, 0, 15},
    {"UREI 545 Parametric Equalizer", 190, 0, 9, 210},
    {"Boss GE-7 Equalizer", 66, 0, 12, 88},
    {"Boss PQ-4 Parametric EQ", 200, 0, 14, 300},
    {"Manley Massive Passive Standard Circuit Model", 730, 0, 13},
    {"Aphex Aural Exciter Type B", 130, 0, 23, 180},
    {"Soundcraft Series 600 Mono Input", 72, 0, 18},
};
inline constexpr Option wahs[] = {
    {"Dunlop Cry Baby GCB-95", 73, 0, 9, 80},
    {"Musitronics Mu-Tron III", 250, 0, 9},
};

/// The Delay slot's two echoes are the rig's own DSP, not circuits, like the Leslie.
inline constexpr std::string_view digitalEcho = "Digital Echo (DSP)", tapeEcho = "Tape Echo (DSP)";
inline constexpr Option delays[] = {
    {digitalEcho, 20}, // estimated from its code, not measured
    {tapeEcho, 28},    // estimated from its code, not measured
    {"EHX Deluxe Memory Man", 300, 0, 150, 330},
    {"Boss DM-2 Analog Delay", 310, 0, 59, 400},
    {"MXR Carbon Copy Analog Delay", 400, 0, 110},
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
    /// chain starts on the audio thread whatever its table cost, which is a typical block's: only measured blocks move it.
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
