#include "ChainView.h"
#include "ChainSlots.h"
#include "Fonts.h"
#include "gui/glow/LoadGlyphs.h"
#include "gui/DevicePicture.h"

#include <limits>
#include <vector>

namespace livewdf {

namespace {

// The narrowest gap between blocks, which still holds a "+".
constexpr float minGap = 20.0f;
const juce::Colour gold{0xFFE3B85E}, muted{0xFF91A1AC}, line{0xFF354956}, unitFill{0xFF223039};
// Slot titles and the strip's knob labels share the size of the circuit's knob labels.
constexpr float titleSize = 12.5f, nameSize = 14.0f;
static_assert(ChainView::cab == chain::cabUnit && ChainView::slotCount == chain::unitCount);
constexpr int longPressMs = 350;
// Cables take the colour of what they feed, never the main signal's: a detector blue, a return purple. Each runs in a
// lane of its own under the cards, clear of the row turn's run at 14.
const juce::Colour sidechainCable{0xFF4EA8DE}, returnCable{0xFFB07CE8};
constexpr float laneBand = 32.0f, deskLanes[] = {6.0f, 13.0f, 20.0f, 27.0f}, phoneLanes[] = {5.0f, 10.0f, 19.0f, 24.0f};

int indexOf(const std::vector<int>& units, int slot) {
    return static_cast<int>(std::ranges::find(units, slot) - units.begin());
}

// Two rows break in the middle, but never inside the amp unit.
int rowBreak(const std::vector<int>& units, int unitLast) {
    const int amp = indexOf(units, ChainView::amp), middle = static_cast<int>(units.size()) / 2;
    return amp >= middle || unitLast < middle ? middle : amp > 0 ? amp : unitLast + 1;
}

juce::String circuitBypassId(int slot) {
    return slot == ChainView::amp ? juce::String("circuit_bypass") : juce::String(chain::circuitSlots[static_cast<size_t>(slot)].id) + "_bypass";
}

} // namespace

ChainView::ChainView(juce::AudioProcessorValueTreeState& parameters, juce::AudioProcessorValueTreeState* delaySlot)
    : parameters_(parameters), delay_(delaySlot) {
    setOpaque(true);
    const std::array<std::tuple<VintageKnob*, juce::AudioProcessorValueTreeState*, const char*>, 4> knobs{{
        {&inputKnob_, &parameters, "input_trim"}, {&outputKnob_, &parameters, "output_master"},
        {&delayKnob_, delaySlot, "mix"}, {&reverbKnob_, &parameters, "reverb_mix"}}};
    for (size_t i = 0; i < knobs.size(); ++i) {
        auto& [knob, tree, id] = knobs[i];
        if (!chain::rig && i >= 2 && !(chain::synth && knob == &reverbKnob_))
            continue;
        knob->setAccentColor(gold);
        knob->setViewportIgnoreDragFlag(true);
        addAndMakeVisible(*knob);
        knobAttachments_[i] = std::make_unique<juce::AudioProcessorValueTreeState::SliderAttachment>(*tree, id, knob->slider());
    }
    inputKnob_.slider().setDoubleClickReturnValue(true, 0.0f);
    outputKnob_.slider().setDoubleClickReturnValue(true, 0.0f);
    if (chain::synth) {
        reverbKnob_.setLabel("REVERB " + juce::String::charToString(0x25BE));
        reverbKnob_.slider().setDoubleClickReturnValue(true, 0.0f);
        reverbKnob_.addMouseListener(this, true);
        cabName_.setFont(editor::Fonts::semiBold(titleSize));
        cabName_.setColour(juce::Label::textColourId, juce::Colour(0xFFCBD5E1));
        cabName_.setJustificationType(juce::Justification::centred);
        cabName_.addMouseListener(this, false);
        cabOn_.onStateChange = [this] { cabOn_.setButtonText(cabOn_.getToggleState() ? "On" : "Off"); };
        addAndMakeVisible(cabName_);
        addAndMakeVisible(cabOn_);
        cabAttachment_ = std::make_unique<juce::AudioProcessorValueTreeState::ButtonAttachment>(parameters, "cab_enabled", cabOn_);
        keysName_.setFont(editor::Fonts::semiBold(titleSize));
        keysName_.setColour(juce::Label::textColourId, juce::Colour(0xFFCBD5E1));
        keysName_.setJustificationType(juce::Justification::centred);
        keys_.setClickingTogglesState(true);
        keys_.setTooltip("Real: the keys play as on the instrument. Modern: the last key plays, and every key strikes.");
        keys_.onStateChange = [this] { keys_.setButtonText(keys_.getToggleState() ? "Modern" : "Real"); };
        addChildComponent(keysName_);
        addChildComponent(keys_);
        keysAttachment_ = std::make_unique<juce::AudioProcessorValueTreeState::ButtonAttachment>(parameters, "keys", keys_);
    }
}

ChainView::~ChainView() = default;

int ChainView::heightFor(int width) {
    return stripHeight + (!chain::rig ? 0 : narrow(width) ? 2 * blockHeight + 90 : blockHeight + 16);
}

void ChainView::setModels(const Models& models, const Models& titles, int selected) {
    if (models == models_ && titles == titles_ && selected == selected_)
        return;
    models_ = models;
    titles_ = titles;
    selected_ = selected;
    repaint();
}

void ChainView::setDelay(juce::AudioProcessorValueTreeState* delay) {
    delayKnob_.setEnabled(delay != nullptr);
    if (delay == nullptr || delay == std::exchange(delay_, delay))
        return;
    knobAttachments_[2].reset();
    knobAttachments_[2] = std::make_unique<juce::AudioProcessorValueTreeState::SliderAttachment>(*delay, "mix", delayKnob_.slider());
}

void ChainView::setOrder(const chain::Order& order) {
    if (dragged_ >= 0 || order == order_)
        return;
    order_ = shown_ = order;
    repaint();
}

void ChainView::setAddable(const juce::String& reason) {
    if (reason != addReason_) {
        addReason_ = reason;
        repaint();
    }
}

// An amp whose preamp and power amp play differently shows both, the preamp first.
juce::String ChainView::liteText(int lite, bool words) {
    const auto word = [words](int on) { return juce::String(on != 0 ? words ? "Lite" : "LITE" : words ? "Full" : "FULL"); };
    if (!(lite & 4) || (lite & 1) == (lite >> 1 & 1))
        return word(lite & 1);
    return words ? "preamp " + word(lite & 2) + ", power amp " + word(lite & 1) : word(lite & 2) + "\n" + word(lite & 1);
}

juce::String ChainView::getTooltip() {
    const auto mouse = getMouseXYRelative().toFloat();
    if (gapAt(mouse) >= 0)
        return addReason_.isNotEmpty() ? addReason_ : "Add a device here";
    const auto units = shownUnits(order_);
    for (int at = 0; at < std::ssize(units); ++at)
        if (const auto block = blockBounds(at, units); block.contains(mouse)) {
            if (const int lite = loads_[static_cast<size_t>(units[static_cast<size_t>(at)])].lite; lite >= 0 && liteBounds(block).contains(mouse))
                return "Plays now: " + liteText(lite, true);
            return cpuRingBounds(block).contains(mouse) ? "CPU: how much of this core's audio time the device needs" : "";
        }
    return {};
}

// Only the rings that changed repaint: a whole chain repainted at the editor's frame rate kept the UI thread busy.
void ChainView::setLoads(const std::array<Load, slotCount>& loads) {
    const auto units = shownUnits(shown_);
    for (int at = 0; at < std::ssize(units); ++at) {
        const auto i = static_cast<size_t>(units[static_cast<size_t>(at)]);
        // The peak holds and falls back slowly, so a single late block stays readable.
        const Load next{loads[i].level, std::max(loads[i].peak, loads_[i].peak * .97f), loads[i].budget, loads[i].lite, loads[i].tag};
        if (std::exchange(loads_[i], next) != next)
            repaint(cpuRingBounds(blockBounds(at, units)).getUnion(liteBounds(blockBounds(at, units))).getSmallestIntegerContainer());
    }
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
        if (chain::synth)
            reverbKnob_.setAlpha(now[reverb] ? 0.55f : 1.0f);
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

std::vector<int> ChainView::shownUnits(const chain::Order& order) const {
    std::vector<int> units;
    for (const int unit : order)
        if (models_[static_cast<size_t>(unit)].isNotEmpty())
            units.push_back(unit);
    return units;
}

int ChainView::unitLast(const std::vector<int>& units, const chain::Order& order) {
    return indexOf(units, amp) + static_cast<int>(std::count_if(std::ranges::find(order, amp), std::ranges::find(order, loopEnd), [&](int unit) {
        return unit != amp && std::ranges::find(units, unit) != units.end();
    }));
}

// Rows: one on a desktop window or for a few blocks. Narrower, three when the height lets blocks stay tall enough for
// two lines of name, else two that break in the middle but never inside the amp unit. Three rows may split the unit's box.
std::vector<int> ChainView::rowStarts(const std::vector<int>& units) const {
    const int count = static_cast<int>(units.size());
    if (!narrow(getWidth()) || count <= 4)
        return {0, count};
    if (count > 6 && static_cast<float>(getHeight() - topStrip() - 16 - 36 - 2 * 28) / 3 >= 110.0f)
        return {0, count / 3, 2 * count / 3, count};
    return {0, rowBreak(units, unitLast(units, shownUnits(order_) == units ? order_ : shown_)), count};
}

// A row's blocks share its width up to a card's most, each with a gap before it and the row's last also after it; the
// gaps take what a short chain leaves, so its "+"s grow, and the row sits centred.
ChainView::Place ChainView::place(int at, const std::vector<int>& units) const {
    const int count = static_cast<int>(units.size());
    // An empty rig is one gap from IN to OUT.
    if (count == 0)
        return {{}, getLocalBounds().toFloat().withTrimmedTop(static_cast<float>(topStrip())).withSizeKeepingCentre(64.0f, 64.0f)};
    const bool end = at >= count;
    at = std::min(at, count - 1);
    auto area = getLocalBounds().toFloat().withTrimmedTop(static_cast<float>(topStrip() + (narrow(getWidth()) ? editor::Ui::gap : 0)))
                    .reduced(static_cast<float>(editor::Ui::gap));
    const auto starts = rowStarts(units);
    const int rows = static_cast<int>(starts.size()) - 1;
    const int row = static_cast<int>(std::upper_bound(starts.begin(), starts.end(), at) - starts.begin()) - 1;
    if (!narrow(getWidth())) {
        area.removeFromLeft(30.0f);
        area.removeFromRight(38.0f);
        area.removeFromTop(4.0f);
    } else {
        area.removeFromTop(14.0f);
    }
    const float height = !narrow(getWidth()) ? std::min(static_cast<float>(blockHeight), area.getHeight()) - (cableBand() ? laneBand : 0.0f)
                                             : std::min(160.0f, (area.getHeight() - 22.0f - static_cast<float>(rows - 1) * 28.0f) / static_cast<float>(rows));
    const float inRow = static_cast<float>(starts[static_cast<size_t>(row) + 1] - starts[static_cast<size_t>(row)]);
    const float column = static_cast<float>(at - starts[static_cast<size_t>(row)]);
    const float width = std::min(narrow(getWidth()) ? 140.0f : 180.0f, (area.getWidth() - (inRow + 1.0f) * minGap) / inRow);
    const float spacing = std::min(64.0f, (area.getWidth() - inRow * width) / (inRow + 1.0f));
    const float left = area.getCentreX() - (inRow * width + (inRow + 1.0f) * spacing) / 2.0f;
    const juce::Rectangle<float> block{left + spacing + column * (width + spacing), area.getY() + static_cast<float>(row) * (height + 28.0f), width, height};
    return {block, block.withX(end ? block.getRight() : block.getX() - spacing).withWidth(spacing)};
}

// The "+" on a gap's signal line; a touch target reaches past it to 44 points.
juce::Rectangle<float> ChainView::plusBounds(juce::Rectangle<float> gap) const {
    const float size = juce::jlimit(16.0f, 30.0f, gap.getWidth() - 2.0f);
    return juce::Rectangle<float>(size, size).withCentre(gap.getCentre());
}

int ChainView::gapAt(juce::Point<float> point) const {
    if (!chain::rig || routing_ || getHeight() <= topStrip())
        return -1;
    const auto units = shownUnits(order_);
    const float reach = narrow(getWidth()) ? 22.0f : 12.0f;
    for (int at = 0; at <= std::ssize(units); ++at)
        if (const auto gap = place(at, units).gap; std::abs(point.x - gap.getCentreX()) <= std::max(reach, gap.getWidth() / 2.0f)
            && std::abs(point.y - gap.getCentreY()) <= std::max(reach, gap.getWidth() / 2.0f))
            return at;
    return -1;
}

int ChainView::nearest(juce::Point<float> point) const {
    const auto units = shownUnits(order_);
    int best = 0;
    float distance = std::numeric_limits<float>::max();
    for (int at = 0; at < std::ssize(units); ++at) {
        const auto centre = blockBounds(at, units).getCentre();
        if (const float d = std::abs(point.x - centre.x) + 4.0f * std::abs(point.y - centre.y); d < distance) {
            distance = d;
            best = at;
        }
    }
    return best;
}

// The order with `slot` dropped at `point`: just beside the block nearest to it, on the side the point is. The amp
// moves with its loop, up to the loop's end, so the amp's right half or a loop device's drops into the loop.
chain::Order ChainView::dropped(int slot, juce::Point<float> point) const {
    const auto units = shownUnits(order_);
    const int at = nearest(point), target = units[static_cast<size_t>(at)];
    std::vector<int> order(order_.begin(), order_.end());
    const auto from = std::ranges::find(order, slot), to = slot == amp ? std::ranges::find(order, loopEnd) + 1 : from + 1;
    if (std::find(from, to, target) != to)
        return order_;
    const std::vector<int> moving(from, to);
    order.erase(from, to);
    const bool after = point.x > blockBounds(at, units).getCentreX();
    order.insert(std::ranges::find(order, target) + (after ? 1 : 0), moving.begin(), moving.end());
    chain::Order next{};
    std::ranges::copy(order, next.begin());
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
    const int count = knobCells;
    const int cell = slim_ ? slimKnobCell : juce::jmin(92, strip.getWidth() / count);
    strip = knobsRightInset > 0 || slim_ ? strip.withTrimmedRight(knobsRightInset).removeFromRight(cell * count)
                                         : strip.withSizeKeepingCentre(cell * count, strip.getHeight());
    auto keysCell = strip.removeFromRight(chain::synth ? cell : 0);
    keysName_.setBounds(keysCell.removeFromTop(20));
    keys_.setBounds(keysCell.withSizeKeepingCentre(cell - 4, 28));
    for (auto* knob : {&inputKnob_, &outputKnob_, &delayKnob_, &reverbKnob_}) {
        knob->setCompact(narrow(getWidth()));
        knob->setBounds(strip.removeFromLeft(cell));
    }
    auto cabCell = delayKnob_.getBounds(); // the synth has no delay
    cabName_.setBounds(cabCell.removeFromTop(20));
    cabOn_.setBounds(cabCell.withSizeKeepingCentre(48, 28));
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

    const auto order = shownUnits(shown_);
    const int count = static_cast<int>(order.size());
    const auto starts = rowStarts(order);
    const int rows = static_cast<int>(starts.size()) - 1;
    const int ampAt = indexOf(order, amp), endAt = unitLast(order, shown_);
    g.setFont(editor::Fonts::bold(narrow(getWidth()) ? editor::Ui::smallFont : titleSize));
    g.setColour(gold);
    const auto first = place(0, order).gap, last = place(count, order).gap;
    if (narrow(getWidth())) {
        g.drawText("IN", first.withY(first.getY() - 18.0f).withHeight(14.0f).withTrimmedLeft(4.0f).withWidth(40.0f), juce::Justification::centredLeft);
        g.drawText("OUT", last.withY(last.getBottom() + 4.0f).withHeight(14.0f).withLeft(last.getRight() - 40.0f), juce::Justification::centredRight);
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

    // The amp and its loop are one unit: a shared fill behind them, reaching half a gap into the gaps on both sides; a
    // row break splits it.
    for (int row = 0; row < rows; ++row) {
        const int rowFirst = starts[static_cast<size_t>(row)], rowLast = starts[static_cast<size_t>(row) + 1] - 1;
        if (std::max(ampAt, rowFirst) > std::min(endAt, rowLast))
            continue;
        const int unitFirst = std::max(ampAt, rowFirst), unitEnd = std::min(endAt, rowLast);
        const float half = static_cast<float>(editor::Ui::gap) / 2.0f;
        const auto unit = blockBounds(unitFirst, order).getUnion(blockBounds(unitEnd, order)).expanded(half, 2.0f * half);
        g.setColour(unitFill);
        g.fillRoundedRectangle(unit, editor::Ui::corner);
        const int loopFirst = std::max(ampAt + 1, rowFirst), loopLast = std::min(endAt, rowLast);
        if (loopFirst > loopLast)
            continue;
        // The loop is a named bracket over its devices in the unit's top margin, so the cab reads as the unit's end. Split
        // by a row break, only the first part has it, open towards the next row; the shared fill carries the rest.
        const auto span = blockBounds(loopFirst, order).getUnion(blockBounds(loopLast, order));
        if (loopFirst > ampAt + 1)
            continue;
        const float y = span.getY() - half, edge = editor::Ui::corner;
        const bool onAfter = loopLast < endAt;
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

    // The signal line through each gap between blocks, but in the amp unit, with a "+" on it.
    for (int at = 0; at <= count && dragged_ < 0 && !routing_; ++at) {
        const auto gap = place(at, order).gap;
        const bool inUnit = at > ampAt && at <= endAt;
        if (at > 0 && at < count && !inUnit && std::ranges::find(starts, at) == starts.end()) {
            g.setColour(gold.withAlpha(0.6f));
            g.fillRect(gap.withSizeKeepingCentre(gap.getWidth(), 2.0f));
        }
        const auto plus = plusBounds(gap);
        g.setColour(inUnit ? unitFill : juce::Colour(0xFF17212A));
        g.fillEllipse(plus);
        g.setColour(addReason_.isEmpty() ? gold : muted.withAlpha(0.45f));
        g.drawEllipse(plus.reduced(0.75f), 1.5f);
        const float arm = plus.getWidth() * 0.26f;
        g.drawLine(plus.getCentreX() - arm, plus.getCentreY(), plus.getCentreX() + arm, plus.getCentreY(), 2.0f);
        g.drawLine(plus.getCentreX(), plus.getCentreY() - arm, plus.getCentreX(), plus.getCentreY() + arm, 2.0f);
    }

    const bool touch = narrow(getWidth());
    if (touch && count == 3 && addReason_.isEmpty()) {
        g.setColour(muted);
        g.setFont(editor::Fonts::semiBold(editor::Ui::bodyFont));
        g.drawText("Tap + to add a pedal", last.withY(last.getBottom() + 40.0f).withHeight(24.0f).withX(16.0f).withRight(static_cast<float>(getWidth()) - 16.0f),
                   juce::Justification::centred);
    }
    for (int at = 0; at < count; ++at) {
        const int slot = order[static_cast<size_t>(at)];
        const auto index = static_cast<size_t>(slot);
        const auto block = blockBounds(at, order);
        const auto& model = models_[index];
        const bool inUnit = at >= ampAt && at <= endAt;
        if (!g.clipRegionIntersects(block.getSmallestIntegerContainer()))
            continue;
        const bool empty = slot < cab && model.isEmpty();
        const bool moving = dragged_ == slot || (inUnit && dragged_ == amp);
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
        // A short card's title row can be too narrow for the kind's name at the smallest size; no title then, not "...".
        if (juce::GlyphArrangement::getStringWidth(editor::Fonts::semiBold(9.0f), titles_[index]) <= title.getWidth())
            editor::DevicePicture::drawName(g, titles_[index], title, touch ? editor::Ui::smallFont : titleSize, 1, juce::Justification::centredLeft);
        // Routing mode names the jacks in rows above the bottom row, so the name and picture sit above them.
        if (const int labels = labelRows(slot); !low || labels > 0)
            content.removeFromBottom(20.0f + 14.0f * static_cast<float>(labels));
        // Two lines of name first, one on a short card; the picture takes what is left.
        const float textSize = touch ? editor::Ui::bodyFont : nameSize;
        const auto name = content.removeFromBottom(juce::jmin(content.getHeight() - 22.0f, (low ? 1.0f : 2.0f) * textSize * 1.25f));
        const float artHeight = juce::jlimit(22.0f, 72.0f, content.getHeight() - 4.0f);
        const auto art = content.withSizeKeepingCentre(empty ? juce::jmin(artHeight * 1.45f, content.getWidth()) : content.getWidth(), artHeight);
        if (!empty) {
            const auto kind = slot == cab ? "Cabinet: " : slot == reverb ? "Reverb: " : "";
            editor::DevicePicture::draw(g, art, kind + model, titles_[index] == titles[amp]);
        } else {
            g.setColour(muted);
            g.drawRoundedRectangle(art, 6.0f, 1.5f);
            g.setColour(gold);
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
        // A capture that does not play has no load, so its tag takes the ring's place and stays clear of the switch.
        const bool silent = loads_[index].tag.isNotEmpty() && loads_[index].tag != "NAM";
        if (const auto& load = loads_[index]; !touch && !empty && slot < cab && !silent)
            glow::drawCpuRing(g, cpuRingBounds(block), load.level, load.peak, load.budget);
        // A phone's short cards have no room beside the name; its detail page shows the switch.
        if (const auto& load = loads_[index]; !touch && !empty && slot < cab && load.tag.isNotEmpty()) {
            const auto area = liteBounds(block).withLeft(silent ? cpuRingBounds(block).getX() : liteBounds(block).getX())
                                  .withRight(bypassBounds(block).getCentreX() - 10.0f);
            const auto colour = silent ? juce::Colour(0xFFB5473F) : juce::Colour(0xFF2A7F92);
            // A narrow card has room for the word only.
            if (editor::DevicePicture::dspTagWidth(editor::Fonts::bold(13.0f), load.tag) <= area.getWidth()) {
                editor::DevicePicture::drawDspTag(g, area.getX(), area.getCentreY(), editor::Fonts::bold(13.0f), load.tag, colour);
            } else {
                g.setColour(colour.brighter(0.6f));
                g.setFont(editor::Fonts::bold(8.0f));
                g.drawText(load.tag, area, juce::Justification::centredLeft);
            }
        } else if (!touch && !empty && slot < cab && load.lite >= 0) {
            g.setColour(muted);
            g.setFont(editor::Fonts::bold(8.0f));
            const auto area = liteBounds(block).withRight(bypassBounds(block).getCentreX() - 7.0f);
            g.drawFittedText(liteText(load.lite, false), area.toNearestInt(), juce::Justification::centredLeft, 2);
        }
        g.endTransparencyLayer();
        // Outside the dimmed layer: removing a device is how a greyed chain gets back within budget.
        if (clearable(slot)) {
            g.setColour(juce::Colour(0xFFEDF3F6));
            g.setFont(editor::Fonts::bold(touch ? 16.0f : 14.0f));
            // A short card's cross can sit in a sliver narrower than the glyph, which JUCE would drop or turn into "...".
            const auto cross = clearBounds(block);
            g.drawText(juce::String::charToString(0x00D7), cross.withSizeKeepingCentre(std::max(cross.getWidth(), 20.0f), cross.getHeight()),
                       juce::Justification::centred);
        }
    }
    paintCables(g);
}

void ChainView::setCables(const Jacks& jacks, const Sends& sends, bool sidechain, const std::vector<Cable>& cables) {
    if (jacks == jacks_ && sends == sends_ && sidechain == sidechain_ && cables == cables_)
        return;
    sends_ = sends;
    const bool band = cableBand();
    jacks_ = jacks;
    sidechain_ = sidechain;
    cables_ = cables;
    if (band != cableBand())
        resized();
    repaint();
}

void ChainView::setRouting(bool routing) {
    routing_ = routing;
    cableFrom_.reset();
    repaint();
}

// A main input takes a cable only when the device has another path for the chain to play, or from a send, which puts
// the device in that send's loop.
bool ChainView::offered(int slot, int jack) const {
    const auto& jacks = jacks_[static_cast<size_t>(slot)];
    return jack > 0 || (slot != amp && ((cableFrom_ && *cableFrom_ >= sendSource) || std::ranges::any_of(cables_, [&](const Cable& c) { return c.to == slot && c.jack == 0; })
        || std::any_of(jacks.begin() + std::min<std::ptrdiff_t>(1, std::ssize(jacks)), jacks.end(), [](const Jack& j) { return !j.detector; })));
}

std::vector<int> ChainView::sources() const {
    std::vector<int> from{rigInput};
    if (sidechain_)
        from.push_back(hostSidechain);
    for (int slot = 0; slot < cab; ++slot)
        if (models_[static_cast<size_t>(slot)].isNotEmpty()) {
            if (slot != amp)
                from.push_back(slot);
            if (sends_[static_cast<size_t>(slot)].isNotEmpty())
                from.push_back(sendSource + slot);
        }
    return from;
}

// The rig's own sources sit by the IN label, a device's output and input jacks on its card's bottom edge.
juce::Point<float> ChainView::sourcePort(int from) const {
    const auto units = shownUnits(shown_);
    const auto first = blockBounds(0, units);
    if (from < 0) {
        const float step = from == rigInput ? 0.0f : 14.0f;
        return !narrow(getWidth()) ? juce::Point{first.getX() - 24.0f + step, first.getBottom()}
                                              : juce::Point{first.getX() + 2.0f + step, first.getY() - 11.0f};
    }
    // The amp has no output jack, so its Loop Send takes that place.
    const auto block = blockBounds(indexOf(units, from % sendSource), units);
    return {block.getRight() - block.getWidth() * (from >= sendSource && from != sendSource + amp ? 0.42f : 0.22f), block.getBottom()};
}

// The amp's Input takes no cable, so its jacks start in that place.
int ChainView::column(int slot, int jack) { return slot == amp ? jack - 1 : jack; }

// Each jack's name takes its column's row, a send's the third.
int ChainView::labelRows(int slot) const {
    if (!routing_ || slot >= cab || models_[static_cast<size_t>(slot)].isEmpty())
        return 0;
    int rows = sends_[static_cast<size_t>(slot)].isNotEmpty() ? 3 : 0;
    for (int jack = 0; jack < static_cast<int>(jacks_[static_cast<size_t>(slot)].size()); ++jack)
        if (offered(slot, jack))
            rows = std::max(rows, column(slot, jack) + 1);
    return rows;
}

juce::Point<float> ChainView::jackPort(int slot, int jack) const {
    const auto units = shownUnits(shown_);
    const auto block = blockBounds(indexOf(units, slot), units);
    return {block.getX() + block.getWidth() * (0.2f + 0.18f * static_cast<float>(column(slot, jack))), block.getBottom()};
}

// Down from the source to its lane under its row, along the chain's left edge to the target's row, then up into the jack.
std::vector<juce::Point<float>> ChainView::cableRoute(const Cable& cable, int lane) const {
    const auto units = shownUnits(shown_);
    const auto starts = rowStarts(units);
    const auto rowOf = [&](int slot) {
        return static_cast<int>(std::upper_bound(starts.begin(), starts.end(), indexOf(units, slot)) - starts.begin()) - 1;
    };
    const auto laneY = [&](int row) {
        return blockBounds(starts[static_cast<size_t>(row)], units).getBottom() + (!narrow(getWidth()) ? deskLanes : phoneLanes)[lane % 4];
    };
    const float edge = blockBounds(0, units).getX() - 2.0f - 3.5f * static_cast<float>(lane % 2);
    const auto from = sourcePort(cable.from), to = jackPort(cable.to, cable.jack);
    const int targetRow = rowOf(cable.to), sourceRow = cable.from < 0 ? -1 : rowOf(cable.from % sendSource);
    std::vector<juce::Point<float>> route{from};
    // Cables from one jack fan out a step apart before they drop, so each can be followed.
    const float fan = 7.0f * static_cast<float>(lane % 4);
    if (cable.from < 0 && starts.size() > 2) {
        route.push_back({edge, from.y});
    } else {
        if (fan > 0.0f)
            route.insert(route.end(), {{from.x, from.y + 3.0f}, {from.x + fan, from.y + 3.0f}});
        route.push_back({from.x + fan, laneY(std::max(sourceRow, 0))});
    }
    if (sourceRow >= 0 && sourceRow != targetRow)
        route.push_back({edge, route.back().y});
    if (juce::approximatelyEqual(route.back().x, edge))
        route.push_back({edge, laneY(targetRow)});
    route.push_back({to.x, laneY(targetRow)});
    route.push_back(to);
    return route;
}

void ChainView::paintCables(juce::Graphics& g) {
    if (!chain::rig || (cables_.empty() && !routing_))
        return;
    std::vector<std::vector<juce::Point<float>>> routes;
    for (size_t i = 0; i < cables_.size(); ++i)
        routes.push_back(cableRoute(cables_[i], static_cast<int>(i)));
    // The risers a lane hops over: every other cable's, and the main signal's at a row turn.
    std::vector<std::pair<size_t, juce::Line<float>>> risers;
    for (size_t i = 0; i < routes.size(); ++i)
        for (size_t k = 1; k < routes[i].size(); ++k)
            if (juce::approximatelyEqual(routes[i][k - 1].x, routes[i][k].x))
                risers.push_back({i, {routes[i][k - 1], routes[i][k]}});
    const auto units = shownUnits(shown_);
    const auto starts = rowStarts(units);
    for (size_t row = 1; row + 1 < starts.size(); ++row) {
        const auto end = blockBounds(starts[row] - 1, units), start = blockBounds(starts[row], units);
        risers.push_back({routes.size(), {end.getCentreX(), end.getBottom(), end.getCentreX(), end.getBottom() + 14.0f}});
        risers.push_back({routes.size(), {start.getCentreX(), end.getBottom() + 14.0f, start.getCentreX(), start.getY()}});
    }
    constexpr float hop = 5.0f;
    const auto kindOf = [&](int slot, int jack) {
        const auto& jacks = jacks_[static_cast<size_t>(slot)];
        return jack < static_cast<int>(jacks.size()) && jacks[static_cast<size_t>(jack)].detector ? sidechainCable : returnCable;
    };
    for (size_t i = 0; i < routes.size(); ++i) {
        const auto& route = routes[i];
        juce::Path path;
        path.startNewSubPath(route.front());
        for (size_t k = 1; k < route.size(); ++k) {
            const auto a = route[k - 1], b = route[k];
            if (juce::approximatelyEqual(a.y, b.y)) {
                const float direction = b.x > a.x ? 1.0f : -1.0f;
                std::vector<float> crossings;
                for (const auto& [owner, riser] : risers)
                    if (owner != i && (riser.getStartX() - a.x) * direction > hop && (b.x - riser.getStartX()) * direction > hop
                        && std::min(riser.getStartY(), riser.getEndY()) < a.y && std::max(riser.getStartY(), riser.getEndY()) > a.y)
                        crossings.push_back(riser.getStartX());
                std::ranges::sort(crossings, [&](float l, float r) { return l * direction < r * direction; });
                for (const float x : crossings) {
                    path.lineTo(x - direction * hop, a.y);
                    path.cubicTo(x - direction * hop, a.y - 1.33f * hop, x + direction * hop, a.y - 1.33f * hop, x + direction * hop, a.y);
                }
            }
            path.lineTo(b);
        }
        const auto& cable = cables_[i];
        const auto colour = kindOf(cable.to, cable.jack).withMultipliedAlpha(cable.plays ? 1.0f : 0.5f);
        g.setColour(colour);
        const auto rounded = path.createPathWithRoundedCorners(5.0f);
        if (cable.plays) {
            g.strokePath(rounded, juce::PathStrokeType(2.0f));
        } else {
            juce::Path dashed;
            const float dashes[] = {5.0f, 4.0f};
            juce::PathStrokeType(2.0f).createDashedStroke(dashed, rounded, dashes, 2);
            g.fillPath(dashed);
        }
        // Along the lane towards the jack.
        const auto lane = route[route.size() - 2], before = route[route.size() - 3];
        juce::Path arrows;
        if (const float run = lane.x - before.x; std::abs(run) > 40.0f) {
            const float x = before.x + run * 0.5f, d = run > 0.0f ? 1.0f : -1.0f;
            arrows.addTriangle(x - d * 3.5f, lane.y - 3.5f, x - d * 3.5f, lane.y + 3.5f, x + d * 3.5f, lane.y);
        }
        g.fillPath(arrows);
    }

    const bool touch = narrow(getWidth());
    const float radius = touch ? 5.5f : 4.5f;
    g.setFont(editor::Fonts::bold(touch ? editor::Ui::smallFont : 9.5f));
    // A card's jack names stack upwards in the rows its name left above its bottom row, inside the card.
    const auto label = [&](juce::Point<float> port, const juce::String& text, juce::Colour colour, int row, juce::Rectangle<float> card) {
        const float width = juce::GlyphArrangement::getStringWidth(g.getCurrentFont(), text) + 6.0f;
        juce::Rectangle<float> box{port.x - width / 2.0f, port.y - radius - 15.0f - 14.0f * static_cast<float>(row), width, 13.0f};
        if (!card.isEmpty())
            box.setPosition(std::max(card.getX(), std::min(card.getRight() - width, box.getX())), card.getBottom() - 38.0f - 14.0f * static_cast<float>(row));
        g.setColour(juce::Colour(0xE60F1216));
        g.fillRoundedRectangle(box, 3.0f);
        g.setColour(colour);
        g.drawText(text, box, juce::Justification::centred);
    };
    const auto port = [&](juce::Point<float> at, juce::Colour colour, bool plugged) {
        g.setColour(juce::Colour(0xFF0F1216));
        g.fillEllipse(juce::Rectangle<float>(2.0f * radius, 2.0f * radius).withCentre(at));
        g.setColour(colour);
        g.drawEllipse(juce::Rectangle<float>(2.0f * radius, 2.0f * radius).withCentre(at), 1.5f);
        if (plugged)
            g.fillEllipse(juce::Rectangle<float>(radius, radius).withCentre(at));
    };
    for (const auto& cable : cables_)
        port(sourcePort(cable.from), juce::Colour(0xFFEDF3F6), true);
    for (int slot = 0; slot < cab; ++slot)
        for (int jack = 0; jack < static_cast<int>(jacks_[static_cast<size_t>(slot)].size()); ++jack) {
            const bool plugged = std::ranges::any_of(cables_, [&](const Cable& c) { return c.to == slot && c.jack == jack; });
            if (!offered(slot, jack) || !(plugged || routing_))
                continue;
            port(jackPort(slot, jack), kindOf(slot, jack), plugged);
            if (routing_)
                label(jackPort(slot, jack), jacks_[static_cast<size_t>(slot)][static_cast<size_t>(jack)].name, kindOf(slot, jack), column(slot, jack),
                      blockBounds(indexOf(units, slot), units));
        }
    if (!routing_)
        return;
    for (const int from : sources()) {
        port(sourcePort(from), juce::Colour(0xFFEDF3F6), false);
        if (from == hostSidechain || from >= sendSource)
            label(sourcePort(from), from >= sendSource ? sends_[static_cast<size_t>(from - sendSource)] : "Sidechain", juce::Colour(0xFFEDF3F6), 2,
                  from >= sendSource ? blockBounds(indexOf(units, from - sendSource), units) : juce::Rectangle<float>());
    }
    if (cableFrom_) {
        g.setColour(juce::Colour(0xFFEDF3F6));
        g.drawLine({sourcePort(*cableFrom_), cableEnd_}, 2.0f);
    }
}

void ChainView::mouseDown(const juce::MouseEvent& event) {
    pressed_ = dragged_ = pressedGap_ = -1;
    const float reach = event.source.isTouch() ? 16.0f : 9.0f;
    for (const int from : routing_ ? sources() : std::vector<int>{})
        if (sourcePort(from).getDistanceFrom(event.position) < reach) {
            cableFrom_ = from;
            cableEnd_ = event.position;
            return;
        }
    if ((pressedGap_ = gapAt(event.position)) >= 0)
        return;
    const auto units = shownUnits(order_);
    for (int at = 0; at < std::ssize(units); ++at)
        if (blockBounds(at, units).contains(event.position))
            pressed_ = units[static_cast<size_t>(at)];
}

void ChainView::mouseDrag(const juce::MouseEvent& event) {
    if (cableFrom_) {
        cableEnd_ = event.position;
        return repaint();
    }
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
    if (chain::synth) {
        const auto* name = event.eventComponent;
        const int page = name == &cabName_ ? cab
            : name->getParentComponent() == &reverbKnob_ && name != &reverbKnob_.slider() ? reverb : -1;
        if (page >= 0 && event.mouseWasClicked() && onSelect)
            onSelect(page == selected_ ? amp : page);
        return;
    }
    pressed_ = -1;
    const float reach = event.source.isTouch() ? 16.0f : 9.0f;
    for (int slot = 0; routing_ && slot < cab; ++slot)
        for (int jack = 0; jack < static_cast<int>(jacks_[static_cast<size_t>(slot)].size()); ++jack)
            if (offered(slot, jack) && jackPort(slot, jack).getDistanceFrom(event.position) < reach) {
                const bool plugged = std::ranges::any_of(cables_, [&](const Cable& c) { return c.to == slot && c.jack == jack; });
                if (cableFrom_ && *cableFrom_ % sendSource != slot && onCable)
                    onCable({*cableFrom_, slot, jack});
                else if (!cableFrom_ && plugged && onUnplug)
                    onUnplug(slot, jack);
                cableFrom_.reset();
                return repaint();
            }
    if (std::exchange(cableFrom_, std::nullopt))
        return repaint();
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
    if (const int gap = std::exchange(pressedGap_, -1); gap >= 0) {
        const auto units = shownUnits(order_);
        if (gap == gapAt(event.position) && addReason_.isEmpty() && onAdd)
            onAdd(gap < std::ssize(units) ? units[static_cast<size_t>(gap)] : -1);
        return;
    }
    const auto units = shownUnits(order_);
    for (int at = 0; at < std::ssize(units); ++at) {
        const int slot = units[static_cast<size_t>(at)];
        const auto block = blockBounds(at, units);
        if (!block.contains(event.position))
            continue;
        if (bypassBounds(block).contains(event.position) && !(slot < cab && models_[static_cast<size_t>(slot)].isEmpty()))
            toggleBypass(slot);
        else if (clearBounds(block).contains(event.position) && clearable(slot) && onClear)
            onClear(slot);
        else if (onSelect)
            onSelect(slot);
        return;
    }
}

void ChainTypeWall::setTiles(std::vector<int> tiles, std::vector<juce::String> reasons) {
    tiles_ = std::move(tiles);
    reasons_ = std::move(reasons);
    repaint();
}

// Four tiles a row, three for nine, where they keep a card's width, else two, under a line that says what to do.
juce::Rectangle<float> ChainTypeWall::tile(size_t i) const {
    const bool phone = getWidth() < 640;
    const int count = static_cast<int>(tiles_.size()), columns = phone ? 2 : count == 9 ? 3 : 4, rows = (count + columns - 1) / columns;
    auto area = getLocalBounds().toFloat().withTrimmedTop(phone ? 28.0f : 34.0f);
    const float gap = phone ? static_cast<float>(editor::Ui::gap) : 14.0f;
    const float width = (area.getWidth() - static_cast<float>(columns - 1) * gap) / static_cast<float>(columns);
    const float height = std::min(width * 0.72f, (area.getHeight() - static_cast<float>(rows - 1) * gap) / static_cast<float>(rows));
    const int column = static_cast<int>(i) % columns, row = static_cast<int>(i) / columns;
    return {area.getX() + static_cast<float>(column) * (width + gap), area.getY() + static_cast<float>(row) * (height + gap), width, height};
}

int ChainTypeWall::tileAt(juce::Point<float> point) const {
    for (size_t i = 0; i < tiles_.size(); ++i)
        if (tile(i).contains(point))
            return static_cast<int>(i);
    return -1;
}

void ChainTypeWall::paint(juce::Graphics& g) {
    static constexpr const char* kindNames[] = {"Compressor", "Overdrive", "Distortion & fuzz", "Noise gate", "Amp", "Modulation", "EQ", "Wah", "Delay",
                                                "Cabinet", "Reverb"};
    const bool phone = getWidth() < 640;
    g.setColour(muted);
    g.setFont(editor::Fonts::semiBold(phone ? editor::Ui::bodyFont : 15.0f));
    g.drawText("Add a device: choose its type", getLocalBounds().removeFromTop(phone ? 22 : 26), juce::Justification::centredLeft);
    for (size_t i = 0; i < tiles_.size(); ++i) {
        const int kind = tiles_[i];
        const char* name = kind == nam ? "NAM capture" : kindNames[kind];
        const auto area = tile(i);
        g.setColour(juce::Colour(0xFF1D2A34));
        g.fillRoundedRectangle(area, editor::Ui::corner);
        g.setColour(line);
        g.drawRoundedRectangle(area.reduced(0.5f), editor::Ui::corner, 1.0f);
        auto content = area.reduced(10.0f, 8.0f);
        const auto font = editor::Fonts::bold(phone ? editor::Ui::bodyFont : 16.0f);
        // A short tile (a landscape phone) has its words in a column left of the pictures.
        auto words = area.getHeight() < 90.0f ? content.removeFromLeft(juce::GlyphArrangement::getStringWidth(font, name) + 12.0f) : content;
        g.setColour(juce::Colour(0xFFEDF3F6));
        g.setFont(font);
        g.drawText(name, words.removeFromTop(phone ? 20.0f : 24.0f), juce::Justification::centredLeft);
        if (reasons_[i].isNotEmpty()) {
            g.setColour(gold);
            g.setFont(editor::Fonts::semiBold(phone ? editor::Ui::smallFont : 12.0f));
            g.drawFittedText(reasons_[i], words.removeFromBottom(phone ? 30.0f : 32.0f).toNearestInt(), juce::Justification::bottomLeft, 2);
        }
        if (area.getHeight() >= 90.0f)
            content = words;
        // The kind's first featured devices, two where a tile is narrow.
        std::vector<juce::String> typical;
        for (const auto& [id, device] : chain::featuredDevices)
            if (kind >= 0 && kind < chain::cabUnit && id == chain::circuitSlots[static_cast<size_t>(kind)].id && typical.size() < (area.getWidth() < 220.0f ? 2u : 3u))
                typical.emplace_back(std::string(device));
        if (kind == nam || kind >= chain::cabUnit)
            typical.emplace_back(kind == nam ? std::string(chain::namCapture) : std::string(kindNames[kind]) + ": " + kindNames[kind]);
        const float each = content.getWidth() / static_cast<float>(std::max<size_t>(1, typical.size()));
        for (const auto& device : typical)
            editor::DevicePicture::draw(g, content.removeFromLeft(each).reduced(4.0f, 2.0f), device);
    }
}

void ChainTypeWall::mouseUp(const juce::MouseEvent& event) {
    if (const int i = tileAt(event.position); i >= 0 && event.mouseWasClicked() && onKind)
        onKind(tiles_[static_cast<size_t>(i)]);
}

juce::String ChainTypeWall::getTooltip() {
    const int i = tileAt(getMouseXYRelative().toFloat());
    return i >= 0 ? reasons_[static_cast<size_t>(i)] : juce::String();
}

} // namespace livewdf
