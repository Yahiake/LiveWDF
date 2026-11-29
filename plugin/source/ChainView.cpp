#include "ChainView.h"
#include "Fonts.h"

namespace livewdf {

namespace {

constexpr float gap = 16.0f;
const juce::Colour gold{0xFFE3B85E}, muted{0xFF91A1AC}, line{0xFF354956};
constexpr const char* slotNames[] = {"PEDAL 1", "PEDAL 2", "PEDAL 3", "AMP", "CAB", "ECHO", "REVERB"};
constexpr const char* shortNames[] = {"P1", "P2", "P3", "AMP", "CAB", "ECHO", "VERB"};
const juce::Colour artColours[] = {juce::Colour(0xFF6BA59B), juce::Colour(0xFF6BA59B), juce::Colour(0xFF6BA59B),
                                   juce::Colour(0xFF8D775A), juce::Colour(0xFF58636A), juce::Colour(0xFF5F7199),
                                   juce::Colour(0xFF816E91)};

} // namespace

ChainView::ChainView(juce::AudioProcessorValueTreeState& parameters) : parameters_(parameters) {
    setOpaque(true);
    const std::array<std::pair<VintageKnob*, const char*>, 6> knobs{{
        {&inputKnob_, "input_trim"}, {&outputKnob_, "output_master"}, {&echoKnob_, "echo_mix"}, {&reverbKnob_, "reverb_mix"},
        {&tightKnob_, "cab_tightness"}, {&transparentKnob_, "cab_transparency"}}};
    for (size_t i = 0; i < knobs.size(); ++i) {
        auto& [knob, id] = knobs[i];
        knob->setAccentColor(gold);
        knob->setViewportIgnoreDragFlag(true);
        addAndMakeVisible(*knob);
        knobAttachments_[i] = std::make_unique<juce::AudioProcessorValueTreeState::SliderAttachment>(parameters, id, knob->slider());
    }
    inputKnob_.slider().setDoubleClickReturnValue(true, 0.0f);
    outputKnob_.slider().setDoubleClickReturnValue(true, 0.0f);
    cabButton_.setClickingTogglesState(true);
    cabButton_.setColour(juce::TextButton::buttonOnColourId, juce::Colour(0xFF1F3A2A));
    cabButton_.setColour(juce::TextButton::textColourOnId, juce::Colour(0xFF7FC48A));
    cabButton_.setTooltip("Cabinet IR on or off");
    addAndMakeVisible(cabButton_);
    cabAttachment_ = std::make_unique<juce::AudioProcessorValueTreeState::ButtonAttachment>(parameters, "cab_enabled", cabButton_);
}

ChainView::~ChainView() = default;

void ChainView::setModels(const Models& models, int selected) {
    if (models == models_ && selected == selected_)
        return;
    models_ = models;
    selected_ = selected;
    repaint();
}

bool ChainView::bypassed(int slot) const {
    const auto value = [this](const char* id) { return parameters_.getRawParameterValue(id)->load(); };
    switch (slot) {
        case cab: return value("cab_enabled") < 0.5f;
        case echo: return value("echo_mix") <= 0.0f;
        case reverb: return value("reverb_mix") <= 0.0f;
        default: return models_[static_cast<size_t>(slot)].isNotEmpty() && value("circuit_bypass") > 0.5f;
    }
}

void ChainView::refresh() {
    std::array<bool, slotCount> now{};
    for (int slot = 0; slot < slotCount; ++slot)
        now[static_cast<size_t>(slot)] = bypassed(slot);
    if (now != bypassed_) {
        bypassed_ = now;
        repaint();
    }
}

void ChainView::toggleBypass(int slot) {
    const bool level = slot == echo || slot == reverb;
    const char* id = slot == cab ? "cab_enabled" : slot == echo ? "echo_mix" : slot == reverb ? "reverb_mix" : "circuit_bypass";
    auto& parameter = *parameters_.getParameter(id);
    float target = parameter.getValue() > 0.5f ? 0.0f : 1.0f;
    if (level) {
        auto& restore = restoreLevels_[slot == reverb ? 1 : 0];
        const float current = parameters_.getRawParameterValue(id)->load();
        if (current > 0.0f)
            restore = current;
        target = parameter.convertTo0to1(current > 0.0f ? 0.0f : restore);
    }
    parameter.beginChangeGesture();
    parameter.setValueNotifyingHost(target);
    parameter.endChangeGesture();
    refresh();
}

juce::Rectangle<float> ChainView::blockBounds(int slot) const {
    auto area = getLocalBounds().toFloat().withTrimmedTop(static_cast<float>(stripHeight)).reduced(8.0f, 8.0f);
    if (!narrow(getWidth())) {
        area.removeFromLeft(30.0f);
        area.removeFromRight(38.0f);
        const float width = (area.getWidth() - 6.0f * gap) / 7.0f;
        return {area.getX() + static_cast<float>(slot) * (width + gap), area.getY(), width, static_cast<float>(blockHeight)};
    }
    const bool first = slot < cab;
    const float count = first ? 4.0f : 3.0f;
    const float column = static_cast<float>(first ? slot : slot - cab);
    const float width = (area.getWidth() - (count - 1.0f) * gap) / count;
    const float y = area.getY() + (first ? 14.0f : static_cast<float>(blockHeight) + 42.0f);
    return {area.getX() + column * (width + gap), y, width, static_cast<float>(blockHeight)};
}

juce::Rectangle<float> ChainView::bypassBounds(juce::Rectangle<float> block) {
    return block.removeFromBottom(26.0f).removeFromRight(30.0f);
}

void ChainView::resized() {
    auto strip = getLocalBounds().removeFromTop(stripHeight).reduced(4, 3);
    const int cell = juce::jmin(96, strip.getWidth() / 7);
    strip = strip.withSizeKeepingCentre(cell * 7, strip.getHeight());
    for (auto* control : std::initializer_list<juce::Component*>{&inputKnob_, &outputKnob_, &cabButton_, &tightKnob_,
                                                                 &transparentKnob_, &echoKnob_, &reverbKnob_}) {
        const auto area = strip.removeFromLeft(cell);
        control->setBounds(control == &cabButton_ ? area.withSizeKeepingCentre(juce::jmin(60, cell - 8), 30) : area);
    }
}

void ChainView::paint(juce::Graphics& g) {
    g.fillAll(juce::Colour(0xFF17212A));
    g.setColour(juce::Colour(0xFF202D37));
    g.fillRect(getLocalBounds().removeFromTop(stripHeight));
    g.setColour(line);
    g.drawHorizontalLine(stripHeight, 0.0f, static_cast<float>(getWidth()));

    const bool twoRows = narrow(getWidth());
    g.setFont(editor::Fonts::bold(11.0f));
    g.setColour(gold);
    const auto first = blockBounds(pedal1), last = blockBounds(reverb);
    if (twoRows) {
        g.drawText("IN", first.withY(first.getY() - 18.0f).withHeight(14.0f), juce::Justification::centredLeft);
        g.drawText("OUT", last.withY(last.getBottom() + 4.0f).withHeight(14.0f), juce::Justification::centredRight);
        const auto ampBlock = blockBounds(amp), cabBlock = blockBounds(cab);
        const float top = ampBlock.getBottom(), run = top + 16.0f, bottom = cabBlock.getY();
        juce::Path back;
        back.startNewSubPath(ampBlock.getCentreX(), top);
        back.lineTo(ampBlock.getCentreX(), run);
        back.lineTo(cabBlock.getCentreX(), run);
        back.lineTo(cabBlock.getCentreX(), bottom - 6.0f);
        g.strokePath(back, juce::PathStrokeType(2.0f));
        g.fillPath(juce::Path([&] { juce::Path p; p.addTriangle(cabBlock.getCentreX() - 5.0f, bottom - 7.0f,
                                                                cabBlock.getCentreX() + 5.0f, bottom - 7.0f,
                                                                cabBlock.getCentreX(), bottom - 1.0f); return p; }()));
    } else {
        g.drawText("IN", first.withX(first.getX() - 32.0f).withWidth(28.0f), juce::Justification::centred);
        g.drawText("OUT", last.withX(last.getRight() + 4.0f).withWidth(36.0f), juce::Justification::centred);
    }

    for (int slot = 0; slot < slotCount; ++slot) {
        const auto index = static_cast<size_t>(slot);
        const auto block = blockBounds(slot);
        const auto& model = models_[index];
        if (slot != reverb && !(twoRows && slot == amp)) {
            g.setColour(gold);
            g.setFont(editor::Fonts::bold(14.0f));
            g.drawText(juce::String::charToString(0x2192), block.withX(block.getRight()).withWidth(gap), juce::Justification::centred);
        }
        const bool empty = slot < cab && model.isEmpty();
        g.beginTransparencyLayer(bypassed_[index] ? 0.42f : 1.0f);
        const bool selected = slot == selected_;
        g.setColour(selected ? juce::Colour(0xFF302C24) : juce::Colour(0xFF1D2A34));
        g.fillRoundedRectangle(block, 9.0f);
        g.setColour(selected ? gold : line);
        g.drawRoundedRectangle(block.reduced(0.5f), 9.0f, selected ? 2.0f : 1.0f);

        auto content = block.reduced(4.0f, 6.0f);
        g.setColour(muted);
        g.setFont(editor::Fonts::semiBold(10.0f));
        g.drawText(twoRows ? shortNames[index] : slotNames[index], content.removeFromTop(14.0f), juce::Justification::centred);
        const auto art = content.removeFromTop(40.0f).withSizeKeepingCentre(juce::jmin(52.0f, content.getWidth()), 36.0f);
        if (empty) {
            g.setColour(muted);
            g.drawRoundedRectangle(art, 6.0f, 1.5f);
            g.setColour(gold);
            g.setFont(editor::Fonts::bold(24.0f));
            g.drawText("+", art, juce::Justification::centred);
        } else {
            g.setColour(artColours[index]);
            g.fillRoundedRectangle(art, 6.0f);
            g.setColour(juce::Colour(0xFF182128));
            g.setFont(editor::Fonts::bold(17.0f));
            g.drawText((slot < cab ? model : juce::String(slotNames[index])).substring(0, 1), art, juce::Justification::centred);
        }
        g.setColour(juce::Colour(0xFFEDF3F6));
        g.setFont(editor::Fonts::semiBold(11.0f));
        g.drawFittedText(empty ? juce::String("Add") : model, content.withTrimmedBottom(16.0f).toNearestInt(),
                         juce::Justification::centredTop, 2, 0.8f);
        if (!empty) {
            g.setColour(bypassed_[index] ? juce::Colour(0xFFE77870) : juce::Colour(0xFF7FC48A));
            g.drawEllipse(bypassBounds(block).withSizeKeepingCentre(11.0f, 11.0f), 2.0f);
        }
        g.endTransparencyLayer();
    }
}

void ChainView::mouseUp(const juce::MouseEvent& event) {
    if (!event.mouseWasClicked())
        return;
    for (int slot = 0; slot < slotCount; ++slot) {
        const auto block = blockBounds(slot);
        if (!block.contains(event.position))
            continue;
        if (bypassBounds(block).contains(event.position) && !(slot < cab && models_[static_cast<size_t>(slot)].isEmpty()))
            toggleBypass(slot);
        else if (onSelect)
            onSelect(slot);
        return;
    }
}

} // namespace livewdf
