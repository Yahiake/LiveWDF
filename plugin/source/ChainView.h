#pragma once

#include <juce_audio_processors/juce_audio_processors.h>
#include "gui/VintageKnob.h"
#include "UiLookAndFeel.h"
#include "ChainSlots.h"

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

namespace livewdf {

/// The rig as one signal path from IN to OUT in the player's order, under a strip of the chain-level controls.
/// Only slots holding a device show; a "+" in each gap adds one there. Blocks are dragged into place (a long press
/// first on touch). The amp and its effects loop are one unit, the loop ending where the amp's power section plays; a
/// block dropped on the amp's right half or among the loop's devices lands in the loop. Narrow widths wrap the path onto rows.
class ChainView final : public juce::Component, public juce::TooltipClient {
public:
    enum Slot { compressor, overdrive, distortion, gate, amp, modulation, eq, wah, delay, cab, reverb, loopEnd, slotCount };
    using Models = std::array<juce::String, slotCount>; // empty: nothing in a circuit slot

    /// The plain LiveWDF has no delay slot and passes none.
    ChainView(juce::AudioProcessorValueTreeState& parameters, juce::AudioProcessorValueTreeState* delaySlot);
    ~ChainView() override;

    /// `titles`: what each card is called, the kind of its device.
    void setModels(const Models& models, const Models& titles, int selected);
    /// The DELAY knob is the Mix of the first delay in the chain, the Delay slot's at first; none disables it.
    void setDelay(juce::AudioProcessorValueTreeState* delay);
    /// A circuit's live share of a block, its peak and its budget, drawn along the bottom of its block.
    /// `lite`: bit 0 the device or power amp plays Lite, bit 1 the preamp, bit 2 an amp shows both; -1 shows nothing.
    // A NAM capture has no Lite; its tag stands where the Lite state would.
    struct Load { float level = 0, peak = 0, budget = 0; int lite = -1; juce::String tag; bool operator==(const Load&) const = default; };
    void setLoads(const std::array<Load, slotCount>& loads);
    /// Why no device can be added now; every "+" greys out and says so.
    void setAddable(const juce::String& reason);
    /// A "+" was pressed: add a device in front of the unit `before`, or at the end for -1.
    std::function<void(int before)> onAdd;
    juce::String getTooltip() override;
    /// Shown for a synth whose own keyboard is not a modern one's.
    void showKeys(bool shown) { keysName_.setVisible(shown), keys_.setVisible(shown); }
    void setOrder(const chain::Order& order);
    std::function<void(const chain::Order&)> onOrder;
    /// Follow the bypass parameters, which hosts and the detail view also move.
    void refresh();
    std::function<void(int)> onSelect;
    /// Empties a pedal slot from the cross on its block.
    std::function<void(int)> onClear;

    /// A device's input jacks, its main input first, and the cables into them: from the rig input, the host's
    /// sidechain bus or a slot's output to a slot's jack. A cable that cannot play in this order is drawn dashed.
    struct Jack {
        juce::String name;
        bool detector = false;
        bool operator==(const Jack&) const = default;
    };
    static constexpr int rigInput = -1, hostSidechain = -2, sendSource = chain::sendSource;
    struct Cable {
        int from, to, jack;
        bool plays = true;
        bool operator==(const Cable&) const = default;
    };
    using Jacks = std::array<std::vector<Jack>, slotCount>;
    using Sends = std::array<juce::String, slotCount>; // a device's second output, empty when it has none
    void setCables(const Jacks& jacks, const Sends& sends, bool sidechain, const std::vector<Cable>& cables);
    /// Routing shows every jack; a drag from a source to an input jack is a cable, a click on a plugged jack pulls it.
    void setRouting(bool routing);
    bool routing() const { return routing_; }
    std::function<void(const Cable&)> onCable;
    std::function<void(int slot, int jack)> onUnplug;

    /// The desktop strip, and a phone's: the global knobs with half a gap above and below.
    static constexpr int stripHeight = 112, phoneStripHeight = editor::Ui::globalKnob + editor::Ui::gap;
    /// Landscape phones: the knobs at the strip's right, in cells this wide, the editor's header on its left.
    void setSlimStrip(bool slim);
    static constexpr int slimKnobCell = 60;
    static constexpr int knobCells = chain::rig ? 4 : chain::synth ? 5 : 2;
    int slimKnobsWidth() const { return knobCells * slimKnobCell; }
    int topStrip() const { return narrow(getWidth()) ? phoneStripHeight : stripHeight; }
    static int heightFor(int width);
    /// Above zero the knobs end this far from the right edge, so the editor can group its quick rigs left of them.
    int knobsRightInset = 0;
    int knobsLeft() const { return inputKnob_.getX(); }
    static constexpr const char* titles[slotCount] = {"COMP", "DRIVE", "DIST", "GATE", "AMP", "MOD", "EQ", "WAH", "DELAY", "CAB", "REVERB", ""};

    void paint(juce::Graphics& g) override;
    void resized() override;
    void mouseDown(const juce::MouseEvent& event) override;
    void mouseDrag(const juce::MouseEvent& event) override;
    void mouseUp(const juce::MouseEvent& event) override;

private:
    static constexpr int blockHeight = 156;
    /// Below a desktop window's width the chain wraps onto rows and is played by touch.
    static bool narrow(int width) { return width < 1000; }
    /// The units that show, in the chain's order: every one holding a device, cab or reverb.
    std::vector<int> shownUnits(const chain::Order& order) const;
    /// The amp unit's last place among `units`, shown in `order`: its loop's last device, or the amp itself.
    static int unitLast(const std::vector<int>& units, const chain::Order& order);
    /// Where each row of blocks starts, then the end.
    std::vector<int> rowStarts(const std::vector<int>& units) const;
    /// The block at place `at` and the gap before it, or after the last block for `at` past the end.
    struct Place { juce::Rectangle<float> block, gap; };
    Place place(int at, const std::vector<int>& units) const;
    juce::Rectangle<float> blockBounds(int at, const std::vector<int>& units) const { return place(at, units).block; }
    juce::Rectangle<float> plusBounds(juce::Rectangle<float> gap) const;
    int gapAt(juce::Point<float> point) const;
    int nearest(juce::Point<float> point) const;
    chain::Order dropped(int slot, juce::Point<float> point) const;
    juce::Rectangle<float> bypassBounds(juce::Rectangle<float> block) const;
    juce::Rectangle<float> clearBounds(juce::Rectangle<float> block) const;
    static bool shortCard(juce::Rectangle<float> block) { return block.getHeight() < 120.0f; }
    static juce::Rectangle<float> cpuRingBounds(juce::Rectangle<float> block) { return {block.getX() + 4.0f, block.getBottom() - 22.0f, 18.0f, 18.0f}; }
    static juce::Rectangle<float> liteBounds(juce::Rectangle<float> block) { return cpuRingBounds(block).translated(21.0f, 0.0f).withWidth(52.0f); }
    static juce::String liteText(int lite, bool words);
    bool clearable(int slot) const { return models_[static_cast<size_t>(slot)].isNotEmpty(); }
    bool bypassed(int slot) const;
    void toggleBypass(int slot);

    juce::AudioProcessorValueTreeState& parameters_;
    VintageKnob inputKnob_{"INPUT", " dB"}, outputKnob_{"OUTPUT", " dB"};
    VintageKnob delayKnob_{"DELAY", " %"}, reverbKnob_{"REVERB", " %"};
    std::array<std::unique_ptr<juce::AudioProcessorValueTreeState::SliderAttachment>, 4> knobAttachments_;
    /// The synth draws no blocks, so its strip switches the cab, and the cab's and reverb's names open their pages.
    juce::Label cabName_{{}, "CAB " + juce::String::charToString(0x25BE)};
    juce::ToggleButton cabOn_{"Off"};
    std::unique_ptr<juce::AudioProcessorValueTreeState::ButtonAttachment> cabAttachment_;
    juce::Label keysName_{{}, "KEYS"};
    juce::TextButton keys_{"Real"};
    std::unique_ptr<juce::AudioProcessorValueTreeState::ButtonAttachment> keysAttachment_;
    Models models_;
    Models titles_;
    juce::AudioProcessorValueTreeState* delay_ = nullptr;
    std::array<Load, slotCount> loads_{};
    juce::String addReason_;
    int selected_ = -1;
    chain::Order order_ = chain::defaultOrder, shown_ = chain::defaultOrder; // shown_: order_ with the drag dropped
    int pressed_ = -1, dragged_ = -1, pressedGap_ = -1;
    bool slim_ = false;
    std::array<bool, slotCount> bypassed_{};
    float restoreLevel_ = 20.0f;

    Jacks jacks_;
    Sends sends_;
    std::vector<Cable> cables_;
    bool sidechain_ = false, routing_ = false;
    std::optional<int> cableFrom_;
    juce::Point<float> cableEnd_;
    /// Desktop cards make room below them for the cables' lanes.
    bool cableBand() const { return routing_ || !cables_.empty(); }
    bool offered(int slot, int jack) const;
    std::vector<int> sources() const;
    juce::Point<float> sourcePort(int from) const;
    static int column(int slot, int jack);
    int labelRows(int slot) const;
    juce::Point<float> jackPort(int slot, int jack) const;
    std::vector<juce::Point<float>> cableRoute(const Cable& cable, int lane) const;
    void paintCables(juce::Graphics& g);
};

/// Adding a device starts here: one tile per kind, in the order a pedalboard runs. A kind that may crackle where it
/// would go says why, and can still be chosen.
class ChainTypeWall final : public juce::Component, public juce::TooltipClient {
public:
    static constexpr std::array<int, 8> kinds{3, 7, 0, 1, 2, 5, 6, 8};
    /// After the kinds, where the build plays captures, a tile for a NAM capture, which any kind's place takes.
    static constexpr int nam = -1;
    /// A tile per kind in `tiles` (amp, cab and reverb first, while the rig has none), each with its reason not to add one.
    void setTiles(std::vector<int> tiles, std::vector<juce::String> reasons);
    std::function<void(int kind)> onKind;

    void paint(juce::Graphics& g) override;
    void mouseUp(const juce::MouseEvent& event) override;
    juce::String getTooltip() override;

private:
    juce::Rectangle<float> tile(size_t i) const;
    int tileAt(juce::Point<float> point) const;
    std::vector<int> tiles_;
    std::vector<juce::String> reasons_;
};

} // namespace livewdf
