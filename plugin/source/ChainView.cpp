#include "ChainView.h"
#include "ChainSlots.h"
#include "Fonts.h"
#include "gui/glow/LoadGlyphs.h"

#include <limits>
#include <vector>

namespace livewdf {

namespace {

constexpr float gap = 16.0f;
const juce::Colour gold{0xFFE3B85E}, muted{0xFF91A1AC}, line{0xFF354956};
const juce::Colour pedal{0xFF6BA59B};
const juce::Colour artColours[] = {pedal, pedal, pedal, pedal, juce::Colour(0xFF8D775A), pedal, pedal,
                                   juce::Colour(0xFF58636A), juce::Colour(0xFF5F7199), juce::Colour(0xFF816E91)};
// Slot titles and the strip's knob labels share the size of the circuit's knob labels.
constexpr float titleSize = 12.5f, nameSize = 14.0f;
constexpr float loopLabel = 14.0f;
static_assert(ChainView::cab == chain::cabUnit && ChainView::slotCount == chain::unitCount);
constexpr int longPressMs = 350;

template <class List>
int place(const List& list, int slot) {
    return static_cast<int>(std::ranges::find(list, slot) - list.begin());
}

// Two rows break in the middle, but never inside the amp unit.
int rowBreak(const chain::Order& order) {
    const int amp = place(order, ChainView::amp), cab = place(order, ChainView::cab), middle = ChainView::slotCount / 2;
    return amp >= middle || cab < middle ? middle : amp > 0 ? amp : cab + 1;
}

juce::String circuitBypassId(int slot) {
    return slot == ChainView::amp ? juce::String("circuit_bypass") : juce::String(chain::circuitSlots[static_cast<size_t>(slot)].id) + "_bypass";
}

} // namespace

ChainView::ChainView(juce::AudioProcessorValueTreeState& parameters) : parameters_(parameters) {
    setOpaque(true);
    const std::array<std::pair<VintageKnob*, const char*>, 4> knobs{{
        {&inputKnob_, "input_trim"}, {&outputKnob_, "output_master"}, {&echoKnob_, "echo_mix"}, {&reverbKnob_, "reverb_mix"}}};
    for (size_t i = 0; i < (chain::rig ? knobs.size() : 2); ++i) {
        auto& [knob, id] = knobs[i];
        knob->setAccentColor(gold);
        knob->setViewportIgnoreDragFlag(true);
        addAndMakeVisible(*knob);
        knobAttachments_[i] = std::make_unique<juce::AudioProcessorValueTreeState::SliderAttachment>(parameters, id, knob->slider());
    }
    inputKnob_.slider().setDoubleClickReturnValue(true, 0.0f);
    if (chain::rig) {
        loopLevelAttachment_ = std::make_unique<juce::AudioProcessorValueTreeState::SliderAttachment>(parameters, "loop_level", loopLevel_);
        loopLevel_.setTextValueSuffix(" dB");
        loopLevel_.setPopupDisplayEnabled(true, true, this);
        loopLevel_.setColour(juce::Slider::rotarySliderFillColourId, gold);
        loopLevel_.setTooltip("Loop level: drives the pedals in the loop hotter or cooler; the return makes it up again");
        addChildComponent(loopLevel_);
    }
    outputKnob_.slider().setDoubleClickReturnValue(true, 0.0f);
}

ChainView::~ChainView() = default;

int ChainView::heightFor(int width) {
    return stripHeight + (!chain::rig ? 0 : narrow(width) ? 2 * blockHeight + 90 : blockHeight + 16);
}

void ChainView::setModels(const Models& models, int selected) {
    if (models == models_ && selected == selected_)
        return;
    models_ = models;
    selected_ = selected;
    repaint();
}

void ChainView::setOrder(const chain::Order& order) {
    if (dragged_ >= 0 || order == order_)
        return;
    order_ = shown_ = order;
    placeLoopLevel();
    repaint();
}

void ChainView::placeLoopLevel() {
    const int ampAt = place(shown_, amp), cabAt = place(shown_, cab);
    loopLevel_.setVisible(chain::rig && cabAt > ampAt + 1);
    if (loopLevel_.isVisible()) {
        const auto loop = blockBounds(ampAt + 1, shown_).getUnion(blockBounds(cabAt - 1, shown_));
        loopLevel_.setBounds(loop.withY(loop.getY() - loopLabel).withSize(loopLabel, loopLabel).toNearestInt());
    }
}

void ChainView::setFull(const std::array<juce::String, slotCount>& reasons) {
    if (reasons != full_) {
        full_ = reasons;
        repaint();
    }
}

juce::String ChainView::getTooltip() {
    const auto mouse = getMouseXYRelative().toFloat();
    for (int at = 0; at < slotCount; ++at)
        if (const auto block = blockBounds(at, order_); block.contains(mouse)) {
            const auto& full = full_[static_cast<size_t>(order_[static_cast<size_t>(at)])];
            return full.isNotEmpty() || !cpuRingBounds(block).contains(mouse) ? full : "CPU: how much of this core's audio time the device needs";
        }
    return {};
}

void ChainView::setLoads(const std::array<Load, slotCount>& loads) {
    for (size_t i = 0; i < loads.size(); ++i) {
        // The peak holds and falls back slowly, so a single late block stays readable.
        const float peak = std::max(loads[i].peak, loads_[i].peak * .97f);
        loads_[i] = {loads[i].level, peak, loads[i].budget};
    }
    repaint();
}

bool ChainView::bypassed(int slot) const {
    const auto value = [this](const juce::String& id) { return parameters_.getRawParameterValue(id)->load(); };
    switch (slot) {
        case cab: return value("cab_enabled") < 0.5f;
        case echo: return value("echo_mix") <= 0.0f;
        case reverb: return value("reverb_mix") <= 0.0f;
        default: return models_[static_cast<size_t>(slot)].isNotEmpty() && value(circuitBypassId(slot)) > 0.5f;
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
    const juce::String id = slot == cab ? "cab_enabled" : slot == echo ? "echo_mix" : slot == reverb ? "reverb_mix" : circuitBypassId(slot);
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

// The block at place `at`; one in the amp's effects loop leaves room above it for the loop's label.
juce::Rectangle<float> ChainView::blockBounds(int at, const chain::Order& order) const {
    auto area = getLocalBounds().toFloat().withTrimmedTop(static_cast<float>(stripHeight)).reduced(8.0f, 8.0f);
    juce::Rectangle<float> block;
    if (!narrow(getWidth())) {
        area.removeFromLeft(30.0f);
        area.removeFromRight(38.0f);
        const float width = (area.getWidth() - (slotCount - 1) * gap) / slotCount;
        block = {area.getX() + static_cast<float>(at) * (width + gap), area.getY(), width, static_cast<float>(blockHeight)};
    } else {
        const int split = rowBreak(order);
        const bool first = at < split;
        const float count = static_cast<float>(std::max(1, first ? split : slotCount - split));
        const float column = static_cast<float>(first ? at : at - split);
        const float width = (area.getWidth() - (count - 1.0f) * gap) / count;
        const float y = area.getY() + (first ? 14.0f : static_cast<float>(blockHeight) + 42.0f);
        block = {area.getX() + column * (width + gap), y, width, static_cast<float>(blockHeight)};
    }
    if (at > place(order, amp) && at < place(order, cab))
        block.removeFromTop(loopLabel);
    return block;
}

int ChainView::nearest(juce::Point<float> point) const {
    int best = 0;
    float distance = std::numeric_limits<float>::max();
    for (int at = 0; at < slotCount; ++at) {
        const auto centre = blockBounds(at, order_).getCentre();
        if (const float d = std::abs(point.x - centre.x) + 4.0f * std::abs(point.y - centre.y); d < distance) {
            distance = d;
            best = at;
        }
    }
    return best;
}

// The order with `slot` dropped at `point`: beside the block nearest to it, on the side the point is. The amp and
// the cab move as one unit with their loop, and the amp's right or the cab's left half drops into the loop.
chain::Order ChainView::dropped(int slot, juce::Point<float> point) const {
    const int ampAt = place(order_, amp), cabAt = place(order_, cab), target = nearest(point);
    const bool unit = slot == amp || slot == cab;
    const int from = unit ? ampAt : place(order_, slot), to = unit ? cabAt + 1 : from + 1;
    if (target >= from && target < to)
        return order_;
    std::vector<int> rest;
    for (int at = 0; at < slotCount; ++at)
        if (at < from || at >= to)
            rest.push_back(order_[static_cast<size_t>(at)]);
    const bool after = point.x > blockBounds(target, order_).getCentreX();
    rest.insert(rest.begin() + place(rest, order_[static_cast<size_t>(target)]) + (after ? 1 : 0),
                order_.begin() + from, order_.begin() + to);
    chain::Order next{};
    std::copy(rest.begin(), rest.end(), next.begin());
    return next;
}

juce::Rectangle<float> ChainView::bypassBounds(juce::Rectangle<float> block) {
    return block.removeFromBottom(26.0f).removeFromRight(30.0f);
}

juce::Rectangle<float> ChainView::clearBounds(juce::Rectangle<float> block) {
    return block.removeFromTop(24.0f).removeFromRight(24.0f);
}

void ChainView::resized() {
    auto strip = getLocalBounds().removeFromTop(stripHeight).reduced(4, 3);
    // The size of the circuit's own knobs, or as large as four fit across a phone.
    const int count = chain::rig ? 4 : 2;
    const int cell = juce::jmin(92, strip.getWidth() / count);
    strip = knobsRightInset > 0 ? strip.withTrimmedRight(knobsRightInset).removeFromRight(cell * count)
                                : strip.withSizeKeepingCentre(cell * count, strip.getHeight());
    for (auto* knob : {&inputKnob_, &outputKnob_, &echoKnob_, &reverbKnob_})
        knob->setBounds(strip.removeFromLeft(cell));
    placeLoopLevel();
}

void ChainView::paint(juce::Graphics& g) {
    g.fillAll(juce::Colour(0xFF17212A));
    g.setColour(juce::Colour(0xFF202D37));
    g.fillRect(getLocalBounds().removeFromTop(stripHeight));
    g.setColour(line);
    g.drawHorizontalLine(stripHeight, 0.0f, static_cast<float>(getWidth()));
    if (!chain::rig)
        return;

    const auto& order = shown_;
    const bool twoRows = narrow(getWidth());
    const int ampAt = place(order, amp), cabAt = place(order, cab), split = twoRows ? rowBreak(order) : slotCount;
    g.setFont(editor::Fonts::bold(titleSize));
    g.setColour(gold);
    const auto first = blockBounds(0, order), last = blockBounds(slotCount - 1, order);
    if (twoRows) {
        g.drawText("IN", first.withY(first.getY() - 18.0f).withHeight(14.0f), juce::Justification::centredLeft);
        g.drawText("OUT", last.withY(last.getBottom() + 4.0f).withHeight(14.0f), juce::Justification::centredRight);
    }
    if (twoRows && split < slotCount) {
        const auto rowEnd = blockBounds(split - 1, order), rowStart = blockBounds(split, order);
        const float top = rowEnd.getBottom(), run = top + 16.0f, bottom = rowStart.getY();
        juce::Path back;
        back.startNewSubPath(rowEnd.getCentreX(), top);
        back.lineTo(rowEnd.getCentreX(), run);
        back.lineTo(rowStart.getCentreX(), run);
        back.lineTo(rowStart.getCentreX(), bottom - 6.0f);
        g.strokePath(back, juce::PathStrokeType(2.0f));
        g.fillPath(juce::Path([&] { juce::Path p; p.addTriangle(rowStart.getCentreX() - 5.0f, bottom - 7.0f,
                                                                rowStart.getCentreX() + 5.0f, bottom - 7.0f,
                                                                rowStart.getCentreX(), bottom - 1.0f); return p; }()));
    } else if (!twoRows) {
        g.drawText("IN", first.withX(first.getX() - 32.0f).withWidth(28.0f), juce::Justification::centred);
        g.drawText("OUT", last.withX(last.getRight() + 4.0f).withWidth(36.0f), juce::Justification::centred);
    }

    // The amp and its cab are one unit, widened around the blocks in its effects loop.
    const auto ampUnit = blockBounds(ampAt, order).getUnion(blockBounds(cabAt, order)).expanded(3.0f);
    g.setColour(juce::Colour(0xFF1D2A34));
    g.fillRoundedRectangle(ampUnit, 11.0f);
    g.setColour(line);
    g.drawRoundedRectangle(ampUnit.reduced(0.5f), 11.0f, 1.0f);
    if (cabAt > ampAt + 1) {
        const auto loop = blockBounds(ampAt + 1, order).getUnion(blockBounds(cabAt - 1, order));
        auto header = loop.withY(loop.getY() - loopLabel).withHeight(loopLabel).withTrimmedLeft(loopLabel + 3.0f);
        g.setColour(muted);
        g.setFont(editor::Fonts::semiBold(9.0f));
        g.drawText("Loop level", header.removeFromLeft(46.0f), juce::Justification::centredLeft);
        g.setFont(editor::Fonts::semiBold(11.0f));
        g.drawFittedText("Amp effects loop", header.toNearestInt(), juce::Justification::centred, 1, 0.7f);
    }

    for (int at = 0; at < slotCount; ++at) {
        const int slot = order[static_cast<size_t>(at)];
        const auto index = static_cast<size_t>(slot);
        const auto block = blockBounds(at, order);
        const auto& model = models_[index];
        const bool inUnit = at >= ampAt && at <= cabAt, ampOrCab = slot == amp || slot == cab;
        if (at != slotCount - 1 && at != split - 1 && !(at >= ampAt && at < cabAt)) {
            g.setColour(gold);
            g.setFont(editor::Fonts::bold(14.0f));
            g.drawText(juce::String::charToString(0x2192), block.withX(block.getRight()).withWidth(gap), juce::Justification::centred);
        }
        const bool empty = slot < cab && model.isEmpty();
        const bool moving = dragged_ == slot || (inUnit && (dragged_ == amp || dragged_ == cab));
        g.beginTransparencyLayer((bypassed_[index] ? 0.42f : 1.0f) * (moving ? 0.6f : 1.0f));
        const bool selected = slot == selected_;
        // The amp and the cab draw on the unit's own background, joined.
        if (!ampOrCab) {
            g.setColour(selected ? juce::Colour(0xFF302C24) : juce::Colour(0xFF1D2A34));
            g.fillRoundedRectangle(block, 9.0f);
        }
        if (!ampOrCab || selected) {
            g.setColour(selected ? gold : line);
            g.drawRoundedRectangle(block.reduced(0.5f), 9.0f, selected ? 2.0f : 1.0f);
        }

        auto content = block.reduced(4.0f, 6.0f);
        g.setColour(muted);
        g.setFont(editor::Fonts::semiBold(titleSize));
        g.drawText(titles[index], content.removeFromTop(16.0f), juce::Justification::centred);
        const auto art = content.removeFromTop(40.0f).withSizeKeepingCentre(juce::jmin(52.0f, content.getWidth()), 36.0f);
        if (empty) {
            g.setColour(muted);
            g.drawRoundedRectangle(art, 6.0f, 1.5f);
            g.setColour(full_[index].isEmpty() ? gold : muted.withAlpha(0.5f));
            g.setFont(editor::Fonts::bold(24.0f));
            g.drawText("+", art, juce::Justification::centred);
        } else {
            g.setColour(artColours[index]);
            g.fillRoundedRectangle(art, 6.0f);
            g.setColour(juce::Colour(0xFF182128));
            g.setFont(editor::Fonts::bold(17.0f));
            g.drawText((slot < cab ? model : juce::String(titles[index])).substring(0, 1), art, juce::Justification::centred);
        }
        g.setColour(juce::Colour(0xFFEDF3F6));
        g.setFont(editor::Fonts::semiBold(nameSize));
        g.drawFittedText(empty ? juce::String("Add") : model, content.withTrimmedBottom(20.0f).toNearestInt(),
                         juce::Justification::centredTop, 2, 1.0f);
        if (!empty) {
            g.setColour(bypassed_[index] ? juce::Colour(0xFFE77870) : juce::Colour(0xFF7FC48A));
            g.drawEllipse(bypassBounds(block).withSizeKeepingCentre(11.0f, 11.0f), 2.0f);
        }
        if (const auto& load = loads_[index]; !empty && slot < cab)
            glow::drawCpuRing(g, cpuRingBounds(block), load.level, load.peak, load.budget);
        g.endTransparencyLayer();
        // Outside the dimmed layer: removing a device is how a greyed chain gets back within budget.
        if (clearable(slot)) {
            g.setColour(juce::Colour(0xFFEDF3F6));
            g.setFont(editor::Fonts::bold(14.0f));
            g.drawText(juce::String::charToString(0x00D7), clearBounds(block), juce::Justification::centred);
        }
    }
}

void ChainView::mouseDown(const juce::MouseEvent& event) {
    pressed_ = dragged_ = -1;
    for (int at = 0; at < slotCount; ++at)
        if (blockBounds(at, order_).contains(event.position))
            pressed_ = order_[static_cast<size_t>(at)];
}

void ChainView::mouseDrag(const juce::MouseEvent& event) {
    if (pressed_ < 0 || !chain::rig)
        return;
    if (dragged_ < 0) {
        const bool touch = event.source.isTouch(), held = event.getLengthOfMousePress() >= longPressMs;
        const bool moved = event.getDistanceFromDragStart() > (touch ? 10 : 5);
        // On touch only a long press picks a block up; a quick swipe drops the press.
        if (touch && moved && !held)
            pressed_ = -1;
        if (!(touch ? held : moved) || pressed_ < 0)
            return;
        dragged_ = pressed_;
    }
    if (const auto next = dropped(dragged_, event.position); next != shown_) {
        shown_ = next;
        placeLoopLevel();
        repaint();
    }
}

void ChainView::mouseUp(const juce::MouseEvent& event) {
    pressed_ = -1;
    if (dragged_ >= 0) {
        dragged_ = -1;
        if (shown_ != order_) {
            order_ = shown_;
            if (onOrder)
                onOrder(order_);
        }
        repaint();
        return;
    }
    if (!event.mouseWasClicked())
        return;
    for (int at = 0; at < slotCount; ++at) {
        const int slot = order_[static_cast<size_t>(at)];
        const auto block = blockBounds(at, order_);
        if (!block.contains(event.position))
            continue;
        if (bypassBounds(block).contains(event.position) && !(slot < cab && models_[static_cast<size_t>(slot)].isEmpty()))
            toggleBypass(slot);
        else if (clearBounds(block).contains(event.position) && clearable(slot) && onClear)
            onClear(slot);
        else if (onSelect && full_[static_cast<size_t>(slot)].isEmpty())
            onSelect(slot);
        return;
    }
}

} // namespace livewdf
