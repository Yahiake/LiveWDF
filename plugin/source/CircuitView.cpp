#include "CircuitView.h"

#include <algorithm>
#include <cmath>
#include <deque>

#include "Fonts.h"
#include "UiLookAndFeel.h"
#include "format/ValueFormat.h"

namespace livewdf {

namespace Ui = editor::Ui;

struct CircuitView::PartPanel final : juce::Component {
    struct Row {
        std::string param, key;
        juce::String name;
        double scale = 1.;  // shown = value * scale: hFE from the card's Bf, a factor as percent, a value as is
        std::function<juce::String(double)> text;
        juce::Label caption;
        juce::Slider slider{juce::Slider::LinearHorizontal, juce::Slider::TextBoxRight};
    };

    PartPanel(CircuitView& owner, const wdf::SchematicComponent& part) : view(owner), id(part.id) {
        const auto property = [&](const char* key) {
            const auto it = part.properties.find(key);
            return it != part.properties.end() ? juce::String(it->second) : juce::String();
        };
        const auto label = property("label");
        title.setText((label.isEmpty() ? juce::String(part.id) : label) + "  " + property("model"), juce::dontSendNotification);
        title.setFont(editor::Fonts::bold(Ui::bodyFont));
        for (auto* child : std::initializer_list<juce::Component*>{&title, &note, &left, &right, &reset})
            addChildComponent(child);
        title.setVisible(true);
        note.setFont(editor::Fonts::regular(Ui::smallFont));
        note.setColour(juce::Label::textColourId, juce::Colour(0xFF94A3B8));
        left.onClick = [this] { view.side_ = 0; view.show(false); };
        right.onClick = [this] { view.side_ = 1; view.show(false); };
        for (auto* side : {&left, &right})
            side->setTooltip("The left and right units differ: which one to adjust");
        const auto unitSymbol = part.type == "cap" ? "F" : part.type == "ind" ? "H" : part.type == "res" || part.type == "pot" || part.type == "varres" ? "Ω" : "";
        for (const auto& [param, graded] : wdf::gradedParams(view.drawn_, part, 0)) {
            auto& row = rows.emplace_back();
            row.param = param;
            row.key = part.id + '.' + param;
            const auto* card = param == "hfe" ? wdf::findBjtByName(property("model").toStdString()) : nullptr;
            const double bf = part.values.contains("bf") ? part.values.at("bf") : card != nullptr ? card->model.Bf : 0.;
            const bool factor = param == "hfe" || param == "ia" || param == "vf";
            row.name = param == "hfe" ? "hFE: " : param == "ia" ? "Plate current: " : param == "vf" ? "Forward voltage: "
                     : param == "value" || param == "totalR" || param == "maxR" ? "" : param + ": ";
            const bool percent = factor && !(param == "hfe" && bf > 0.);
            row.scale = !factor ? 1. : percent ? 100. : bf;
            if (!factor)
                row.text = [unitSymbol](double v) { return juce::String::fromUTF8(editor::formatValue(v, unitSymbol).c_str()); };
            else if (percent)
                row.text = [](double v) { return juce::String(v, 0) + " %"; };
            else
                row.text = [](double v) { return juce::String(juce::roundToInt(v)); };
            row.slider.textFromValueFunction = row.text;
            row.slider.valueFromTextFunction = [factor](const juce::String& typed) {
                return factor ? typed.retainCharacters("0123456789.-").getDoubleValue() : editor::parseValue(typed.toStdString());
            };
            row.slider.setTextBoxStyle(juce::Slider::TextBoxRight, false, 100, 22);
            row.slider.onValueChange = [this, &row] {
                if (!row.slider.isMouseButtonDown())
                    view.pin({row.key}, row.slider.getValue() / row.scale);
            };
            row.slider.onDragEnd = [this, &row] { view.pin({row.key}, row.slider.getValue() / row.scale); };
            row.caption.setFont(editor::Fonts::regular(Ui::smallFont));
            row.caption.setColour(juce::Label::textColourId, juce::Colour(0xFFCBD5E1));
            addAndMakeVisible(row.caption);
            addChildComponent(row.slider);
        }
        reset.onClick = [this] {
            std::vector<std::string> keys;
            for (const auto& row : rows)
                keys.push_back(row.key);
            view.pin(keys, std::nullopt);
        };
    }

    void refresh() {
        const auto& part = *std::ranges::find(view.drawn_.components, id, &wdf::SchematicComponent::id);
        const auto graded = wdf::gradedParams(view.drawn_, part, view.unit().serial);
        const bool ideal = view.unit().ideal();
        for (auto& row : rows) {
            const auto& range = graded.at(row.param);
            const double lo = range.lo() * row.scale, hi = range.hi() * row.scale;
            row.caption.setText(row.name + "drawn " + row.text(range.nominal * row.scale)
                                    + (ideal ? juce::String() : ", this unit " + row.text(view.valueOf(row.key, range) * row.scale))
                                    + "\nAllowed " + row.text(lo) + " to " + row.text(hi),
                                juce::dontSendNotification);
            row.slider.setRange(std::min(lo, hi), std::max(lo, hi), 0.);
            row.slider.setValue(view.valueOf(row.key, range) * row.scale, juce::dontSendNotification);
            row.slider.setVisible(!ideal);
        }
        reset.setVisible(!ideal && !rows.empty());
        note.setText(rows.empty() ? "No tolerance on this part: it plays as drawn."
                     : ideal      ? "The Ideal unit plays the drawing. Reroll or type a serial to adjust parts."
                                  : "",
                     juce::dontSendNotification);
        note.setVisible(note.getText().isNotEmpty());
        const bool differ = view.units_[0].toJson() != view.units_[1].toJson();
        for (size_t side = 0; side < 2; ++side) {
            auto& button = side == 0 ? left : right;
            button.setVisible(differ);
            button.setToggleState(view.side_ == side, juce::dontSendNotification);
        }
        int height = 2 * Ui::gap + 24 + (note.isVisible() ? 34 : 0) + (reset.isVisible() ? 36 : 0);
        for (const auto& row : rows)
            height += 34 + (row.slider.isVisible() ? 30 : 0);
        setSize(getWidth(), height);
        resized();
    }

    void resized() override {
        auto area = getLocalBounds().reduced(Ui::gap);
        auto top = area.removeFromTop(24);
        if (right.isVisible()) {
            right.setBounds(top.removeFromRight(28));
            left.setBounds(top.removeFromRight(32).withTrimmedRight(4));
        }
        title.setBounds(top);
        for (auto& row : rows) {
            row.caption.setBounds(area.removeFromTop(34));
            if (row.slider.isVisible())
                row.slider.setBounds(area.removeFromTop(30).reduced(0, 3));
        }
        if (note.isVisible())
            note.setBounds(area.removeFromTop(34));
        if (reset.isVisible())
            reset.setBounds(area.removeFromTop(36).withTrimmedTop(6).removeFromLeft(190));
    }

    void paint(juce::Graphics& g) override {
        g.setColour(juce::Colour(0xF0151A21));
        g.fillRoundedRectangle(getLocalBounds().toFloat(), Ui::corner);
        g.setColour(juce::Colour(0xFF354956));
        g.drawRoundedRectangle(getLocalBounds().toFloat().reduced(.5f), Ui::corner, 1.f);
    }

    CircuitView& view;
    std::string id;
    juce::Label title, note;
    juce::TextButton left{"L"}, right{"R"}, reset{"Back to this unit's draw"};
    std::deque<Row> rows;
};

CircuitView::CircuitView(editor::SchematicEditor& canvas) : canvas_(canvas) {
    addAndMakeVisible(canvas_);
    setViewportIgnoreDragFlag(true);
}

CircuitView::~CircuitView() = default;

void CircuitView::setDocument(const wdf::LiveWDFDocument& drawn) {
    drawn_ = drawn;
    refit_ = true;
    side_ = 0;
    panel_.reset();
}

void CircuitView::setUnits(const std::array<wdf::Unit, 2>& units, bool litePlays) {
    litePlays_ = litePlays;
    if (!refit_ && units[0].toJson() == units_[0].toJson() && units[1].toJson() == units_[1].toJson())
        return repaint();
    units_ = units;
    if (units[0].toJson() == units[1].toJson())
        side_ = 0;
    show(std::exchange(refit_, false));
}

double CircuitView::valueOf(const std::string& key, const wdf::GradedParam& graded) const {
    const auto pinned = unit().set.find(key);
    return pinned != unit().set.end() ? pinned->second : graded.draw;
}

void CircuitView::show(bool refit) {
    const auto view = canvas_.viewState();
    canvas_.setDocument(wdf::withUnit(drawn_, unit()));
    refit ? fit() : canvas_.setViewState(view);
    marked_.clear();
    if (!unit().ideal())
        for (const auto& part : drawn_.components)
            for (const auto& [param, graded] : wdf::gradedParams(drawn_, part, unit().serial)) {
                const double value = valueOf(part.id + '.' + param, graded);
                if (std::abs(value - graded.nominal) > .5 * std::abs((value > graded.nominal ? graded.hi() : graded.lo()) - graded.nominal)) {
                    marked_.push_back(part.id);
                    break;
                }
            }
    if (panel_ != nullptr) {
        canvas_.setSelection(panel_->id);
        panel_->refresh();
        resized();
    }
    repaint();
}

void CircuitView::pin(const std::vector<std::string>& keys, std::optional<double> value) {
    auto units = units_;
    const bool same = units_[0].toJson() == units_[1].toJson();
    for (size_t side = 0; side < 2; ++side)
        for (const auto& key : keys)
            if (same || side == side_)
                value ? void(units[side].set[key] = *value) : void(units[side].set.erase(key));
    if (onUnits)
        onUnits(units);
}

void CircuitView::openPart(const std::string& id) {
    const auto part = std::ranges::find(drawn_.components, id, &wdf::SchematicComponent::id);
    canvas_.setSelection(part != drawn_.components.end() ? id : std::string());
    if (part == drawn_.components.end()) {
        panel_.reset();
        return repaint();
    }
    panel_ = std::make_unique<PartPanel>(*this, *part);
    addAndMakeVisible(*panel_);
    resized();
    panel_->refresh();
    resized();
    // Bring the part out from under the panel.
    const auto box = panel_->getBounds().toFloat();
    auto free = getLocalBounds().toFloat();
    free = (box.getWidth() < free.getWidth() - 2 * Ui::gap ? free.withRight(box.getX()) : free.withBottom(box.getY())).reduced(12.f);
    if (const auto at = canvas_.partCentrePixel(*part); !free.contains(at))
        move(at, free.getCentre(), 1.f);
}

void CircuitView::fit() {
    canvas_.frameAll();
    fitGrid_ = canvas_.viewState().gridSize;
}

void CircuitView::move(juce::Point<float> from, juce::Point<float> to, float scale) {
    const auto view = canvas_.viewState();
    const float grid = juce::jlimit(fitGrid_ * .8f, juce::jmax(64.f, fitGrid_), view.gridSize * scale);
    const auto origin = to - (from - juce::Point(view.originX, view.originY)) / view.gridSize * grid;
    canvas_.setViewState({grid, origin.x, origin.y});
    repaint();
}

void CircuitView::resized() {
    if (canvas_.getBounds() != getLocalBounds()) {
        canvas_.setBounds(getLocalBounds());
        fit();
    }
    if (panel_ == nullptr)
        return;
    const bool narrow = getWidth() < 520;
    panel_->setSize(narrow ? getWidth() - 2 * Ui::gap : 300, panel_->getHeight());
    panel_->setTopLeftPosition(getWidth() - panel_->getWidth() - Ui::gap, narrow ? getHeight() - panel_->getHeight() - Ui::gap : Ui::gap);
}

void CircuitView::visibilityChanged() {
    if (isVisible())
        fit();
}

void CircuitView::paintOverChildren(juce::Graphics& g) {
    const float grid = canvas_.viewState().gridSize, radius = juce::jlimit(2.5f, 5.f, grid * .2f);
    g.setColour(juce::Colour(0xFFE3B85E).withAlpha(.85f));
    for (const auto& id : marked_)
        if (const auto part = std::ranges::find(drawn_.components, id, &wdf::SchematicComponent::id); part != drawn_.components.end())
            g.fillEllipse(juce::Rectangle<float>(2 * radius, 2 * radius).withCentre(canvas_.partCentrePixel(*part) + juce::Point(grid, -grid) * .9f));
    if (litePlays_ && !unit().ideal()) {
        const juce::String text = "Lite plays the Ideal unit: part edits are heard on Full";
        const auto font = editor::Fonts::regular(Ui::smallFont);
        const auto box = getLocalBounds().removeFromTop(22 + Ui::gap).reduced(Ui::gap, 0).withTrimmedTop(Ui::gap)
                             .removeFromLeft(juce::roundToInt(juce::GlyphArrangement::getStringWidth(font, text)) + 16).toFloat();
        g.setColour(juce::Colour(0xE0151A21));
        g.fillRoundedRectangle(box, Ui::corner);
        g.setColour(juce::Colour(0xFFE3B85E));
        g.setFont(font);
        g.drawText(text, box, juce::Justification::centred);
    }
}

void CircuitView::mouseDown(const juce::MouseEvent& e) {
    if (touches_.empty())
        pinched_ = false;
    touches_[e.source.getIndex()] = e.position;
    pinched_ = pinched_ || touches_.size() > 1;
}

void CircuitView::mouseDrag(const juce::MouseEvent& e) {
    const auto at = touches_.find(e.source.getIndex());
    if (at == touches_.end())
        return;
    const auto before = std::exchange(at->second, e.position);
    if (touches_.size() == 1)
        return move(before, e.position, 1.f);
    const auto other = (at == touches_.begin() ? std::next(at) : touches_.begin())->second;
    move((before + other) * .5f, (e.position + other) * .5f, e.position.getDistanceFrom(other) / juce::jmax(1.f, before.getDistanceFrom(other)));
}

void CircuitView::mouseUp(const juce::MouseEvent& e) {
    touches_.erase(e.source.getIndex());
    if (!pinched_ && touches_.empty() && !e.mouseWasDraggedSinceMouseDown() && e.getNumberOfClicks() < 2)
        openPart(canvas_.partAtPixel(e.position));
}

void CircuitView::mouseDoubleClick(const juce::MouseEvent&) {
    fit();
    repaint();
}

void CircuitView::mouseWheelMove(const juce::MouseEvent& e, const juce::MouseWheelDetails& wheel) {
    move(e.position, e.position, std::pow(2.f, wheel.deltaY * 2.f));
}

void CircuitView::mouseMagnify(const juce::MouseEvent& e, float scale) {
    move(e.position, e.position, scale);
}

}  // namespace livewdf
