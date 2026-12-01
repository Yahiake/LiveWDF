#include "ChainView.h"
#include "ChainSlots.h"
#include "Fonts.h"
#include "gui/glow/LoadGlyphs.h"
#include "gui/DevicePicture.h"

#include <limits>
#include <vector>

namespace livewdf {

namespace {

constexpr float gap = 16.0f;
const juce::Colour gold{0xFFE3B85E}, muted{0xFF91A1AC}, line{0xFF354956}, unitFill{0xFF223039};
// Slot titles and the strip's knob labels share the size of the circuit's knob labels.
constexpr float titleSize = 12.5f, nameSize = 14.0f;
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

ChainView::ChainView(juce::AudioProcessorValueTreeState& parameters, juce::AudioProcessorValueTreeState* delaySlot)
    : parameters_(parameters) {
    setOpaque(true);
    const std::array<std::tuple<VintageKnob*, juce::AudioProcessorValueTreeState*, const char*>, 4> knobs{{
        {&inputKnob_, &parameters, "input_trim"}, {&outputKnob_, &parameters, "output_master"},
        {&delayKnob_, delaySlot, "mix"}, {&reverbKnob_, &parameters, "reverb_mix"}}};
    for (size_t i = 0; i < (chain::rig ? knobs.size() : 2); ++i) {
        auto& [knob, tree, id] = knobs[i];
        knob->setAccentColor(gold);
        knob->setViewportIgnoreDragFlag(true);
        addAndMakeVisible(*knob);
        knobAttachments_[i] = std::make_unique<juce::AudioProcessorValueTreeState::SliderAttachment>(*tree, id, knob->slider());
    }
    inputKnob_.slider().setDoubleClickReturnValue(true, 0.0f);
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
    delayKnob_.setEnabled(models[delay].isNotEmpty());
    repaint();
}

void ChainView::setOrder(const chain::Order& order) {
    if (dragged_ >= 0 || order == order_)
        return;
    order_ = shown_ = order;
    repaint();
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
    const bool level = slot == reverb;
    const juce::String id = slot == cab ? "cab_enabled" : slot == reverb ? "reverb_mix" : circuitBypassId(slot);
    auto& parameter = *parameters_.getParameter(id);
    float target = parameter.getValue() > 0.5f ? 0.0f : 1.0f;
    if (level) {
        const float current = parameters_.getRawParameterValue(id)->load();
        if (current > 0.0f)
            restoreLevel_ = current;
        target = parameter.convertTo0to1(current > 0.0f ? 0.0f : restoreLevel_);
    }
    parameter.beginChangeGesture();
    parameter.setValueNotifyingHost(target);
    parameter.endChangeGesture();
    refresh();
}

// Rows: one on a desktop window. Narrower, three when the height lets blocks stay tall enough for two lines of name,
// else two that break in the middle but never inside the amp unit. Three rows may split the unit's box.
std::vector<int> ChainView::rowStarts(const chain::Order& order) const {
    if (!narrow(getWidth()))
        return {0, slotCount};
    if (static_cast<float>(getHeight() - topStrip() - 16 - 36 - 2 * 28) / 3 >= 110.0f)
        return {0, slotCount / 3, 2 * slotCount / 3, slotCount};
    return {0, rowBreak(order), slotCount};
}

// The block at place `at`.
juce::Rectangle<float> ChainView::blockBounds(int at, const chain::Order& order) const {
    auto area = getLocalBounds().toFloat().withTrimmedTop(static_cast<float>(topStrip() + (narrow(getWidth()) ? editor::Ui::gap : 0)))
                    .reduced(static_cast<float>(editor::Ui::gap));
    const auto starts = rowStarts(order);
    const int rows = static_cast<int>(starts.size()) - 1;
    const int row = static_cast<int>(std::upper_bound(starts.begin(), starts.end(), at) - starts.begin()) - 1;
    if (rows == 1) {
        area.removeFromLeft(30.0f);
        area.removeFromRight(38.0f);
        area.removeFromTop(4.0f);
    } else {
        area.removeFromTop(14.0f);
    }
    const float height = rows == 1 ? std::min(static_cast<float>(blockHeight), area.getHeight())
                                   : std::min(160.0f, (area.getHeight() - 22.0f - static_cast<float>(rows - 1) * 28.0f) / static_cast<float>(rows));
    const float count = static_cast<float>(starts[static_cast<size_t>(row) + 1] - starts[static_cast<size_t>(row)]);
    const float column = static_cast<float>(at - starts[static_cast<size_t>(row)]);
    const float width = (area.getWidth() - (count - 1.0f) * gap) / count;
    return {area.getX() + column * (width + gap), area.getY() + static_cast<float>(row) * (height + 28.0f), width, height};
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

// On touch both are at least 44 wide. A short card (a landscape phone) has its bypass light in the title row, the
// clear cross left of it, so name, picture and light never share space.
juce::Rectangle<float> ChainView::bypassBounds(juce::Rectangle<float> block) const {
    const bool touch = narrow(getWidth());
    const float width = touch ? 44.0f : 30.0f;
    return shortCard(block) ? block.removeFromTop(touch ? 32.0f : 24.0f).removeFromRight(width)
                            : block.removeFromBottom(touch ? 34.0f : 26.0f).removeFromRight(width);
}

juce::Rectangle<float> ChainView::clearBounds(juce::Rectangle<float> block) const {
    const bool touch = narrow(getWidth());
    auto row = block.withHeight(touch ? 32.0f : 24.0f);
    if (shortCard(block))
        row.setRight(bypassBounds(block).getX());
    return row.removeFromRight(touch ? 44.0f : 24.0f);
}

void ChainView::setSlimStrip(bool slim) {
    if (slim == slim_)
        return;
    slim_ = slim;
    resized();
    repaint();
}

void ChainView::resized() {
    const auto band = getLocalBounds().removeFromTop(topStrip());
    auto strip = narrow(getWidth()) ? band.reduced(0, editor::Ui::gap / 2) : band.reduced(4, 3);
    // The size of the circuit's own knobs, or as large as four fit across a phone.
    const int count = chain::rig ? 4 : 2;
    const int cell = slim_ ? slimKnobCell : juce::jmin(92, strip.getWidth() / count);
    strip = knobsRightInset > 0 || slim_ ? strip.withTrimmedRight(knobsRightInset).removeFromRight(cell * count)
                                         : strip.withSizeKeepingCentre(cell * count, strip.getHeight());
    for (auto* knob : {&inputKnob_, &outputKnob_, &delayKnob_, &reverbKnob_}) {
        knob->setCompact(narrow(getWidth()));
        knob->setBounds(strip.removeFromLeft(cell));
    }
}

void ChainView::paint(juce::Graphics& g) {
    // On a phone the knob band and the chain are two rounded panels a gap apart, inside the page's gutter.
    if (narrow(getWidth())) {
        const auto corner = editor::Ui::corner;
        g.fillAll(juce::Colour(0xFF0F1216));
        g.setColour(juce::Colour(0xFF202D37));
        g.fillRoundedRectangle(getLocalBounds().removeFromTop(topStrip()).toFloat(), corner);
        g.setColour(juce::Colour(0xFF17212A));
        g.fillRoundedRectangle(getLocalBounds().withTrimmedTop(topStrip() + editor::Ui::gap).toFloat(), corner);
    } else {
        g.fillAll(juce::Colour(0xFF17212A));
        g.setColour(juce::Colour(0xFF202D37));
        g.fillRect(getLocalBounds().removeFromTop(topStrip()));
        g.setColour(line);
        g.drawHorizontalLine(topStrip(), 0.0f, static_cast<float>(getWidth()));
    }
    // The phone's device page shows only the strip.
    if (!chain::rig || getHeight() <= topStrip())
        return;

    const auto& order = shown_;
    const auto starts = rowStarts(order);
    const int rows = static_cast<int>(starts.size()) - 1;
    const int ampAt = place(order, amp), cabAt = place(order, cab);
    g.setFont(editor::Fonts::bold(narrow(getWidth()) ? editor::Ui::smallFont : titleSize));
    g.setColour(gold);
    const auto first = blockBounds(0, order), last = blockBounds(slotCount - 1, order);
    if (rows > 1) {
        g.drawText("IN", first.withY(first.getY() - 18.0f).withHeight(14.0f), juce::Justification::centredLeft);
        g.drawText("OUT", last.withY(last.getBottom() + 4.0f).withHeight(14.0f), juce::Justification::centredRight);
    } else {
        g.drawText("IN", first.withX(first.getX() - 32.0f).withWidth(28.0f), juce::Justification::centred);
        g.drawText("OUT", last.withX(last.getRight() + 4.0f).withWidth(36.0f), juce::Justification::centred);
    }
    for (int row = 1; row < rows; ++row) {
        const auto rowEnd = blockBounds(starts[static_cast<size_t>(row)] - 1, order);
        const auto rowStart = blockBounds(starts[static_cast<size_t>(row)], order);
        const float top = rowEnd.getBottom(), run = top + 14.0f, bottom = rowStart.getY();
        juce::Path back;
        back.startNewSubPath(rowEnd.getCentreX(), top);
        back.lineTo(rowEnd.getCentreX(), run);
        back.lineTo(rowStart.getCentreX(), run);
        back.lineTo(rowStart.getCentreX(), bottom - 6.0f);
        g.strokePath(back, juce::PathStrokeType(2.0f));
        g.fillPath(juce::Path([&] { juce::Path p; p.addTriangle(rowStart.getCentreX() - 5.0f, bottom - 7.0f,
                                                                rowStart.getCentreX() + 5.0f, bottom - 7.0f,
                                                                rowStart.getCentreX(), bottom - 1.0f); return p; }()));
    }

    // The amp and its cab are one unit: a shared fill behind it and its loop, reaching half a gap into the gaps beside
    // them but never past the card column's edges; a row break splits it.
    for (int row = 0; row < rows; ++row) {
        const int rowFirst = starts[static_cast<size_t>(row)], rowLast = starts[static_cast<size_t>(row) + 1] - 1;
        if (std::max(ampAt, rowFirst) > std::min(cabAt, rowLast))
            continue;
        const int unitFirst = std::max(ampAt, rowFirst), unitLast = std::min(cabAt, rowLast);
        const float half = static_cast<float>(editor::Ui::gap) / 2.0f;
        const auto unit = blockBounds(unitFirst, order).getUnion(blockBounds(unitLast, order))
                              .withTrimmedLeft(unitFirst > rowFirst ? -half : 0.0f).withTrimmedRight(unitLast < rowLast ? -half : 0.0f)
                              .expanded(0.0f, 2.0f * half);
        g.setColour(unitFill);
        g.fillRoundedRectangle(unit, editor::Ui::corner);
        const int loopFirst = std::max(ampAt + 1, rowFirst), loopLast = std::min(cabAt - 1, rowLast);
        if (loopFirst > loopLast)
            continue;
        // The loop is a named bracket over its devices in the unit's top margin, so the cab reads as the unit's end. Split
        // by a row break, only the first part has it, open towards the next row; the shared fill carries the rest.
        const auto span = blockBounds(loopFirst, order).getUnion(blockBounds(loopLast, order));
        if (loopFirst > ampAt + 1)
            continue;
        const float y = span.getY() - half, edge = editor::Ui::corner;
        const bool onAfter = loopLast < cabAt - 1;
        juce::Path bracket;
        bracket.startNewSubPath(span.getX(), y + 3.0f);
        bracket.lineTo(span.getX(), y);
        bracket.lineTo(onAfter ? unit.getRight() - edge : span.getRight(), y);
        bracket.lineTo(onAfter ? unit.getRight() - edge : span.getRight(), onAfter ? y : y + 3.0f);
        g.setColour(muted.withAlpha(0.6f));
        g.strokePath(bracket, juce::PathStrokeType(1.0f));
        g.setFont(editor::Fonts::bold(narrow(getWidth()) ? editor::Ui::smallFont : 9.5f));
        const float width = juce::GlyphArrangement::getStringWidth(g.getCurrentFont(), "LOOP") + 8.0f;
        if (width > span.getWidth())
            continue;
        const juce::Rectangle<float> legend{span.getCentreX() - width / 2.0f, y - 6.0f, width, 12.0f};
        g.setColour(unitFill);
        g.fillRect(legend);
        g.setColour(muted);
        g.drawText("LOOP", legend, juce::Justification::centred);
    }

    const bool touch = narrow(getWidth());
    for (int at = 0; at < slotCount; ++at) {
        const int slot = order[static_cast<size_t>(at)];
        const auto index = static_cast<size_t>(slot);
        const auto block = blockBounds(at, order);
        const auto& model = models_[index];
        const bool inUnit = at >= ampAt && at <= cabAt;
        const bool rowEnd = std::find(starts.begin(), starts.end(), at + 1) != starts.end();
        if (!rowEnd && !(at >= ampAt && at < cabAt)) {
            g.setColour(gold);
            g.setFont(editor::Fonts::bold(14.0f));
            g.drawText(juce::String::charToString(0x2192), block.withX(block.getRight()).withWidth(gap), juce::Justification::centred);
        }
        const bool empty = slot < cab && model.isEmpty();
        const bool moving = dragged_ == slot || (inUnit && (dragged_ == amp || dragged_ == cab));
        g.beginTransparencyLayer((bypassed_[index] ? 0.42f : 1.0f) * (moving ? 0.6f : 1.0f));
        const bool selected = slot == selected_;
        g.setColour(selected ? juce::Colour(0xFF302C24) : juce::Colour(0xFF1D2A34));
        g.fillRoundedRectangle(block, editor::Ui::corner);
        g.setColour(selected ? gold : line);
        g.drawRoundedRectangle(block.reduced(0.5f), editor::Ui::corner, selected ? 2.0f : 1.0f);

        // Title left, clear cross right; the CPU ring and the bypass light share the bottom row.
        auto content = block.reduced(6.0f, 5.0f);
        auto title = content.removeFromTop(touch ? 22.0f : 16.0f);
        const bool low = shortCard(block);
        if (clearable(slot))
            title.setRight(clearBounds(block).getX() + 6.0f);
        else if (low && !empty)
            title.setRight(bypassBounds(block).getX() + 6.0f);
        g.setColour(muted);
        editor::DevicePicture::drawName(g, titles[index], title, touch ? editor::Ui::smallFont : titleSize, 1, juce::Justification::centredLeft);
        if (!low)
            content.removeFromBottom(20.0f);
        // Two lines of name first, one on a short card; the picture takes what is left.
        const float textSize = touch ? editor::Ui::bodyFont : nameSize;
        const auto name = content.removeFromBottom(juce::jmin(content.getHeight() - 22.0f, (low ? 1.0f : 2.0f) * textSize * 1.25f));
        const float artHeight = juce::jlimit(22.0f, 72.0f, content.getHeight() - 4.0f);
        const auto art = content.withSizeKeepingCentre(empty ? juce::jmin(artHeight * 1.45f, content.getWidth()) : content.getWidth(), artHeight);
        if (!empty) {
            const auto kind = slot == cab ? "Cabinet: " : slot == reverb ? "Reverb: " : "";
            editor::DevicePicture::draw(g, art, kind + model);
        } else {
            g.setColour(muted);
            g.drawRoundedRectangle(art, 6.0f, 1.5f);
            g.setColour(full_[index].isEmpty() ? gold : muted.withAlpha(0.5f));
            g.setFont(editor::Fonts::bold(24.0f));
            g.drawText("+", art, juce::Justification::centred);
        }
        g.setColour(juce::Colour(0xFFEDF3F6));
        editor::DevicePicture::drawName(g, empty ? juce::String("Add") : model, name, textSize,
                                        juce::jlimit(1, 2, static_cast<int>(name.getHeight() / (textSize * 1.15f))), juce::Justification::centredTop);
        if (!empty) {
            g.setColour(bypassed_[index] ? juce::Colour(0xFFE77870) : juce::Colour(0xFF7FC48A));
            g.drawEllipse(bypassBounds(block).withSizeKeepingCentre(11.0f, 11.0f), 2.0f);
        }
        // On touch an idle ring reads as broken, and the detail page shows the load anyway.
        if (const auto& load = loads_[index]; !touch && !empty && slot < cab)
            glow::drawCpuRing(g, cpuRingBounds(block), load.level, load.peak, load.budget);
        g.endTransparencyLayer();
        // Outside the dimmed layer: removing a device is how a greyed chain gets back within budget.
        if (clearable(slot)) {
            g.setColour(juce::Colour(0xFFEDF3F6));
            g.setFont(editor::Fonts::bold(touch ? 16.0f : 14.0f));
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
