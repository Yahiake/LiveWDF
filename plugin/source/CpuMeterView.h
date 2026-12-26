#pragma once

#include "Calibration.h"
#include "CpuMeter.h"
#include "Fonts.h"
#include "gui/glow/LoadGlyphs.h"

#include <juce_gui_basics/juce_gui_basics.h>

#include <algorithm>
#include <array>
#include <functional>
#include <utility>
#include <vector>

namespace livewdf {

// A chip, the busiest thread's share, then one ring per thread: fill = load, outer mark = peak, dot = budget; a red dot marks a recent late or cut block or a dropout the audio device reports, an amber one a helper take-over.
// Every ring is the time its core worked on the devices under it, waits for other cores left out; a thin ring around it
// is their right engines in stereo, each on a core of its own. Only the chip's share is the whole block, waits included,
// as that decides a late block.
// Under each ring the slots its thread plays, their circuits in its tooltip. A click lists every thread.
class CpuMeterView : public juce::Component, public juce::SettableTooltipClient, private juce::Timer {
public:
    static constexpr int width = 220;
    std::function<juce::String(int unit)> deviceName;
    /// A unit's short tag, the kind of device it plays; the slot's own when unset.
    std::function<juce::String(int unit)> tag;
    /// The audio device's own dropout count, -1 when it has none.
    std::function<int()> deviceDropouts;
    static constexpr std::array<const char*, chain::cabUnit + 1> tags{"COMP", "DRV", "DIST", "GATE", "AMP", "MOD", "EQ", "WAH", "DLY", "PWR"};

    explicit CpuMeterView(CpuMeter& meter) : meter_(meter) {
        setTooltip("CPU budget per core: how much of each core's audio time the work needs; red = would not fit. "
                   "The CPU % is the time of the whole block, waiting for other cores included. Click for details.");
        startTimerHz(30);
    }

    void paint(juce::Graphics& g) override {
        const double now = juce::Time::getMillisecondCounterHiRes();
        auto rest = getLocalBounds().toFloat();
        float busiest = whole_;
        for (int i = 0; i < shown_; ++i)
            busiest = std::max({busiest, state_[static_cast<size_t>(i)].level, state_[static_cast<size_t>(i)].right});
        glow::drawChip(g, rest.removeFromLeft(16.0f), juce::Colour(0xFF91A1AC));
        g.setColour(glow::getColourCpu(busiest));
        g.setFont(editor::Fonts::monoSemiBold(11.0f));
        if (Calibration::running()) {
            g.setColour(juce::Colour(0xFFEDF3F6));
            g.drawText("Calibrating...", rest, juce::Justification::centredLeft);
            return;
        }
        g.drawText("CPU " + juce::String(juce::roundToInt(busiest * 100)) + "%", rest.removeFromLeft(52.0f), juce::Justification::centred);
        const float ring = std::min(rest.getHeight() - labelHeight, column());
        for (int i = 0; i < shown_; ++i) {
            const auto& s = state_[static_cast<size_t>(i)];
            auto cell = rest.removeFromLeft(column());
            g.setColour(juce::Colour(0xFF91A1AC));
            g.setFont(editor::Fonts::monoSemiBold(8.0f));
            g.drawFittedText(devices(i, false), cell.removeFromBottom(labelHeight).toNearestInt(), juce::Justification::centred, 1, .7f);
            auto area = cell.withSizeKeepingCentre(ring, ring).reduced(1.0f);
            const float size = area.getWidth();
            if (twoSided(s)) {
                glow::drawRightRing(g, area, s.right);
                area = area.reduced(area.getWidth() * .12f);
            }
            glow::drawCpuRing(g, area, s.level, s.hold, meter_.thread[static_cast<size_t>(i)].budget.load(std::memory_order_relaxed));
            if (size >= 20.0f) {
                g.setColour(juce::Colour(0xFFEDF3F6));
                g.setFont(editor::Fonts::monoSemiBold(size * .32f));
                g.drawText(juce::String(juce::roundToInt(s.level * 100)), area, juce::Justification::centred);
            }
            // Red for a late callback, a Lite fallback or a device dropout; a helper's dot is the audio thread taking its stage back, in time.
            if (now - s.missAt < 3000.0) {
                g.setColour(juce::Colour(i == 0 ? 0xFFE77870 : 0xFFE3B85E));
                g.fillEllipse(juce::Rectangle<float>(4.0f, 4.0f).withCentre({area.getCentreX(), area.getBottom() - 2.0f}));
            }
        }
    }

    void mouseUp(const juce::MouseEvent&) override {
        juce::String text;
        for (int i = 0; i < shown_; ++i) {
            const auto& s = state_[static_cast<size_t>(i)];
            text << devices(i, true) << ":\n  " << shares(i) << ", peak "
                 << juce::roundToInt(s.hold * 100) << " %, " << static_cast<int>(s.missTimes.size()) << " misses/min\n";
        }
        auto label = std::make_unique<juce::Label>(juce::String(), text.trimEnd());
        label->setFont(editor::Fonts::monoSemiBold(12.0f));
        label->setColour(juce::Label::textColourId, juce::Colour(0xFFEDF3F6));
        label->setSize(340, shown_ * 32 + 8);
        juce::CallOutBox::launchAsynchronously(std::move(label), getScreenBounds(), nullptr);
    }

    juce::String getTooltip() override {
        const float x = static_cast<float>(getMouseXYRelative().x) - ringsLeft;
        const int i = static_cast<int>(x / column());
        return x < 0 || i >= shown_ ? SettableTooltipClient::getTooltip() : devices(i, true) + ": " + shares(i)
            + (i == 0 && juce::Time::getMillisecondCounterHiRes() - dropoutAt_ < 60000.0 ? "; the audio device dropped a block in the last minute" : "")
            + (i == 0 && meter_.lastCause ? juce::String("; last late block: ") + meter_.lastCause : juce::String());
    }

private:
    static constexpr float ringsLeft = 68.0f, labelHeight = 9.0f;

    juce::String shares(int i) const {
        const auto& s = state_[static_cast<size_t>(i)];
        const auto percent = [](float share) { return juce::String(juce::roundToInt(share * 100)) + " %"; };
        return twoSided(s) ? "left " + percent(s.level) + ", right " + percent(s.right) : percent(s.level);
    }

    float column() const { return std::min(48.0f, (static_cast<float>(getWidth()) - ringsLeft) / static_cast<float>(std::max(1, shown_))); }

    // The slots thread i plays as tags, or `full`, their circuits' names; the audio thread also plays the outputs.
    juce::String devices(int i, bool full) const {
        const auto units = meter_.thread[static_cast<size_t>(i)].units.load(std::memory_order_relaxed);
        juce::StringArray names;
        for (int unit = 0; unit <= chain::cabUnit; ++unit)
            if (units >> unit & 1u) {
                const auto name = !full ? juce::String() : unit == chain::cabUnit ? juce::String("power amp") : deviceName ? deviceName(unit) : juce::String();
                names.add(name.isNotEmpty() ? name : tag && unit < chain::cabUnit ? tag(unit) : juce::String(tags[static_cast<size_t>(unit)]));
            }
        if (i == 0 && chain::rig && (full || names.isEmpty()))
            names.add(full ? "cab, reverb and output" : "OUT");
        return full && names.isEmpty() ? juce::String("circuit") : names.joinIntoString(full ? ", " : "+");
    }

    struct State {
        float level = 0, hold = 0, right = 0;
        double holdAt = 0, missAt = -1.0e9, rightAt = -1.0e9;
        int seenMisses = 0;
        std::vector<double> missTimes;
    };

    // A light unit's own thread often finishes before the right engine's core wakes and then plays both, so the ring stays a while.
    static bool twoSided(const State& s) { return juce::Time::getMillisecondCounterHiRes() - s.rightAt < 10000.0; }

    void timerCallback() override {
        const double now = juce::Time::getMillisecondCounterHiRes();
        shown_ = meter_.active.load();
        whole_ = std::max(meter_.whole.load(), whole_ * 0.9f);
        const int dropouts = deviceDropouts ? deviceDropouts() : -1;
        if (const int seen = std::exchange(seenDropouts_, dropouts); seen >= 0 && dropouts > seen) {
            state_[0].missTimes.insert(state_[0].missTimes.end(), static_cast<size_t>(dropouts - seen), now);
            state_[0].missAt = dropoutAt_ = now;
        }
        for (int i = 0; i < shown_; ++i) {
            auto& t = meter_.thread[static_cast<size_t>(i)];
            auto& s = state_[static_cast<size_t>(i)];
            const float peak = t.peak.exchange(0);
            s.level = std::max(t.load.load(), s.level * 0.9f);
            s.right = std::max(t.right.load(), s.right * 0.9f);
            if (s.right > .005f)
                s.rightAt = now;
            if (peak >= s.hold || now - s.holdAt > 2000.0) {
                s.hold = peak;
                s.holdAt = now;
            }
            if (const int misses = t.misses.load() + (i == 0 ? meter_.cuts.load() : 0); misses != s.seenMisses) {
                s.missTimes.insert(s.missTimes.end(), static_cast<size_t>(misses - s.seenMisses), now);
                s.seenMisses = misses;
                s.missAt = now;
            }
            std::erase_if(s.missTimes, [now](double at) { return now - at > 60000.0; });
        }
        repaint();
    }

    CpuMeter& meter_;
    std::array<State, std::tuple_size_v<decltype(CpuMeter::thread)>> state_;
    int shown_ = 1;
    float whole_ = 0;
    int seenDropouts_ = -1;
    double dropoutAt_ = -1.0e9;
};

} // namespace livewdf
