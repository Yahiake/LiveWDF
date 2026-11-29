#pragma once

#include "CpuMeter.h"
#include "Fonts.h"
#include "gui/glow/SchematicConstants.h"

#include <juce_gui_basics/juce_gui_basics.h>

#include <algorithm>
#include <vector>

namespace livewdf {

// One thin bar per thread, filled to its smoothed load with a peak line; a red dot marks a recent miss.
// A click lists every thread.
class CpuMeterView : public juce::Component, public juce::SettableTooltipClient, private juce::Timer {
public:
    static constexpr int width = 72;

    explicit CpuMeterView(CpuMeter& meter) : meter_(meter) {
        setTooltip("CPU per thread, share of the block's time. Click for details.");
        startTimerHz(30);
    }

    void paint(juce::Graphics& g) override {
        const double now = juce::Time::getMillisecondCounterHiRes();
        auto rest = getLocalBounds().toFloat();
        for (int i = 0; i < shown_; ++i) {
            const auto& s = state_[static_cast<size_t>(i)];
            const auto bar = rest.removeFromLeft(rest.getWidth() / static_cast<float>(shown_ - i)).reduced(1.5f, 2.0f);
            g.setColour(juce::Colour(0xFF202D37));
            g.fillRect(bar);
            g.setColour(glow::getColourLoad(s.level));
            g.fillRect(bar.withTop(bar.getBottom() - bar.getHeight() * std::min(1.0f, s.level)));
            g.setColour(juce::Colour(0xFFEDF3F6));
            g.fillRect(bar.getX(), bar.getBottom() - bar.getHeight() * std::min(1.0f, s.hold) - 1.0f, bar.getWidth(), 1.0f);
            // The budget the table expects of this thread, as a tick on its left edge.
            if (const float budget = meter_.thread[static_cast<size_t>(i)].budget.load(std::memory_order_relaxed); budget > 0.f) {
                g.setColour(juce::Colour(0xFFE3B85E));
                g.fillRect(bar.getX() - 1.5f, bar.getBottom() - bar.getHeight() * std::min(1.0f, budget) - 1.0f, 4.0f, 2.0f);
            }
            if (now - s.missAt < 3000.0) {
                g.setColour(juce::Colour(0xFFE77870));
                g.fillEllipse(bar.getCentreX() - 2.0f, 0.0f, 4.0f, 4.0f);
            }
        }
    }

    void mouseUp(const juce::MouseEvent&) override {
        juce::String text;
        for (int i = 0; i < shown_; ++i) {
            const auto& s = state_[static_cast<size_t>(i)];
            const auto units = meter_.thread[static_cast<size_t>(i)].units.load();
            juce::StringArray names;
            for (size_t unit = 0; unit < chain::circuitSlots.size(); ++unit)
                if (units >> unit & 1)
                    names.add(chain::circuitSlots[unit].title);
            text << (i == 0 ? "Audio" : names.joinIntoString(", ")) << ": " << juce::roundToInt(s.level * 100) << " %, peak "
                 << juce::roundToInt(s.hold * 100) << " %, " << static_cast<int>(s.missTimes.size()) << " misses/min\n";
        }
        auto label = std::make_unique<juce::Label>(juce::String(), text.trimEnd());
        label->setFont(editor::Fonts::monoSemiBold(12.0f));
        label->setColour(juce::Label::textColourId, juce::Colour(0xFFEDF3F6));
        label->setSize(340, shown_ * 16 + 8);
        juce::CallOutBox::launchAsynchronously(std::move(label), getScreenBounds(), nullptr);
    }

private:
    struct State {
        float level = 0, hold = 0;
        double holdAt = 0, missAt = -1.0e9;
        int seenMisses = 0;
        std::vector<double> missTimes;
    };

    void timerCallback() override {
        const double now = juce::Time::getMillisecondCounterHiRes();
        shown_ = meter_.active.load();
        for (int i = 0; i < shown_; ++i) {
            auto& t = meter_.thread[static_cast<size_t>(i)];
            auto& s = state_[static_cast<size_t>(i)];
            const float peak = t.peak.exchange(0);
            s.level = std::max(t.load.load(), s.level * 0.9f);
            if (peak >= s.hold || now - s.holdAt > 2000.0) {
                s.hold = peak;
                s.holdAt = now;
            }
            if (const int misses = t.misses.load(); misses != s.seenMisses) {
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
};

} // namespace livewdf
