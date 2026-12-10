#pragma once

#include <juce_gui_basics/juce_gui_basics.h>

namespace livewdf::editor {

// A card centred over its parent behind a dimming scrim; Esc or a click on the
// scrim closes it.
class ModalCard : public juce::Component {
public:
    bool keyPressed(const juce::KeyPress& key) override {
        if (key != juce::KeyPress::escapeKey) return false;
        close();
        return true;
    }

    void mouseDown(const juce::MouseEvent& e) override {
        if (!cardBounds_.contains(e.getPosition())) close();
    }

protected:
    ModalCard() {
        setAlwaysOnTop(true);
        setWantsKeyboardFocus(true);
    }

    void close() {
        if (auto* parent = getParentComponent())
            parent->removeChildComponent(this);
    }

    void placeCard(int maxWidth, int height) {
        const int width = juce::jmin(maxWidth, getWidth() - 40);
        cardBounds_ = {(getWidth() - width) / 2, (getHeight() - height) / 2, width, height};
    }

    void paintCard(juce::Graphics& g) const {
        g.fillAll(juce::Colour(0xDD0B0D10));
        const auto card = cardBounds_.toFloat();
        g.setColour(juce::Colour(0x90000000));
        g.fillRoundedRectangle(card.expanded(4.0f).translated(0.0f, 6.0f), 10.0f);
        g.setColour(juce::Colour(0xFF14171D));
        g.fillRoundedRectangle(card, 8.0f);
        g.setColour(juce::Colour(0xFF273140));
        g.drawRoundedRectangle(card, 8.0f, 1.2f);
    }

    juce::Rectangle<int> cardBounds_;
};

}  // namespace livewdf::editor
