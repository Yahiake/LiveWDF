#pragma once

#include <juce_audio_devices/juce_audio_devices.h>
#include <juce_gui_basics/juce_gui_basics.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <utility>

namespace livewdf {

/// The standalone's computer keyboard as a tracker's two piano rows: Z is C3 (MIDI 48), Q and comma C4, I C5.
/// Keys are characters: JUCE offers no physical key positions. F1/F2 shift the octave, F3/F4 the velocity.
struct ComputerKeyboard final : juce::KeyListener {
    static constexpr std::array<std::pair<char, int>, 37> keys{{
        {'z', 0}, {'s', 1}, {'x', 2}, {'d', 3}, {'c', 4}, {'v', 5}, {'g', 6}, {'b', 7}, {'h', 8}, {'n', 9}, {'j', 10},
        {'m', 11}, {',', 12}, {'l', 13}, {'.', 14}, {';', 15}, {'/', 16},
        {'q', 12}, {'2', 13}, {'w', 14}, {'3', 15}, {'e', 16}, {'r', 17}, {'5', 18}, {'t', 19}, {'6', 20}, {'y', 21},
        {'7', 22}, {'u', 23}, {'i', 24}, {'9', 25}, {'o', 26}, {'0', 27}, {'p', 28}, {'[', 29}, {'=', 30}, {']', 31}}};

    static constexpr int note(char key, int octave = 0) {
        for (const auto& [k, step] : keys)
            if (k == key)
                return 48 + 12 * octave + step;
        return -1;
    }

    juce::MidiMessageCollector* midi = nullptr;
    const std::atomic<float>* on = nullptr;

    bool enabled() const {
        return midi != nullptr && on != nullptr && on->load(std::memory_order_relaxed) > 0.5f && juce::Process::isForegroundProcess();
    }

    bool keyPressed(const juce::KeyPress& press, juce::Component*) override {
        if (!enabled() || press.getModifiers().isCommandDown() || press.getModifiers().isAltDown())
            return false;
        const int code = press.getKeyCode();
        if (code == juce::KeyPress::F1Key || code == juce::KeyPress::F2Key)
            octave = std::clamp(octave + (code == juce::KeyPress::F2Key ? 1 : -1), -4, 4);
        else if (code == juce::KeyPress::F3Key || code == juce::KeyPress::F4Key)
            velocity = std::clamp(velocity + (code == juce::KeyPress::F4Key ? 20 : -20), 7, 127);
        else
            return note(static_cast<char>(juce::CharacterFunctions::toLowerCase(static_cast<juce::juce_wchar>(code)))) >= 0;
        return true;
    }

    bool keyStateChanged(bool, juce::Component*) override {
        const auto mods = juce::ModifierKeys::getCurrentModifiers();
        const bool play = enabled() && !mods.isCommandDown() && !mods.isAltDown()
                       && dynamic_cast<juce::TextEditor*>(juce::Component::getCurrentlyFocusedComponent()) == nullptr;
        for (size_t i = 0; i < keys.size(); ++i) {
            const bool held = sounding[i] >= 0, down = juce::KeyPress::isKeyCurrentlyDown(keys[i].first) && (held || play);
            if (down != held)
                send(down ? juce::MidiMessage::noteOn(1, sounding[i] = note(keys[i].first, octave), static_cast<juce::uint8>(velocity))
                          : juce::MidiMessage::noteOff(1, std::exchange(sounding[i], -1)));
        }
        return false;
    }

    void releaseAll() {
        for (auto& key : sounding)
            if (key >= 0)
                send(juce::MidiMessage::noteOff(1, std::exchange(key, -1)));
    }

private:
    void send(juce::MidiMessage message) {
        message.setTimeStamp(juce::Time::getMillisecondCounterHiRes() * 0.001);
        midi->addMessageToQueue(message);
    }

    std::array<int, keys.size()> sounding = [] { std::array<int, keys.size()> none{}; none.fill(-1); return none; }();
    int octave = 0, velocity = 100;
};

static_assert(ComputerKeyboard::note('z') == 48 && ComputerKeyboard::note('s') == 49 && ComputerKeyboard::note('q') == 60
              && ComputerKeyboard::note(',') == 60 && ComputerKeyboard::note('i') == 72 && ComputerKeyboard::note('z', 1) == 60);

}  // namespace livewdf
