#include "CircuitView.h"

#include <algorithm>
#include <cmath>
#include <deque>

#include "Fonts.h"
#include "UiLookAndFeel.h"
#include "format/Calibrate.h"
#include "format/ValueFormat.h"

namespace livewdf {

namespace Ui = editor::Ui;

namespace {

const juce::Colour amber(0xFFE3B85E);

bool isFactor(const std::string& param) { return param == "hfe" || param == "ia" || param == "vf"; }

/// What a unit may pin on a part: its graded parameters, and on a part without them its main value, untoleranced.
std::map<std::string, CircuitView::Range> editable(const wdf::LiveWDFDocument& drawn, const wdf::SchematicComponent& part, std::uint64_t serial) {
    std::map<std::string, CircuitView::Range> params;
    for (const auto& [param, graded] : wdf::gradedParams(drawn, part, serial))
        params[param] = {graded.nominal, graded.draw, graded};
    const auto& type = part.type;
    const std::string main = type == "pot" ? "totalR" : type == "varres" ? "maxR" : type == "bjt" ? "hfe" : type == "triode" ? "ia"
                           : type == "diode" ? "vf" : type == "res" || type == "cap" || type == "ind" ? "value" : "";
    if (!main.empty() && params.empty() && (isFactor(main) || part.values.contains(main))) {
        const double nominal = isFactor(main) ? 1. : part.values.at(main);
        params[main] = {nominal, nominal, std::nullopt};
    }
    std::erase_if(params, [](const auto& entry) { return !(entry.second.nominal > 0.); });
    return params;
}

}  // namespace

double CircuitView::Range::value(const wdf::Unit& unit, const std::string& key) const {
    const auto pinned = unit.set.find(key);
    return pinned != unit.set.end() ? pinned->second : draw;
}

bool CircuitView::Range::mod(double value) const {
    return graded ? value < graded->lo() * (1. - 1e-9) || value > graded->hi() * (1. + 1e-9) : std::abs(value - nominal) > 1e-9 * nominal;
}

int CircuitView::mods(const wdf::LiveWDFDocument& drawn, const wdf::Unit& unit) {
    if (unit.set.empty())
        return 0;
    return static_cast<int>(std::ranges::count_if(drawn.components, [&](const auto& part) {
        return std::ranges::any_of(editable(drawn, part, unit.serial), [&](const auto& entry) {
            const auto key = part.id + '.' + entry.first;
            return unit.set.contains(key) && entry.second.mod(unit.set.at(key));
        });
    }));
}

struct CircuitView::PartPanel final : juce::Component {
    struct Row {
        std::string param, key;
        juce::String name;
        double scale = 1.;  // shown = value * scale
        std::function<juce::String(double)> text;
        juce::Label caption;
        juce::Slider slider{juce::Slider::LinearHorizontal, juce::Slider::NoTextBox};
        juce::TextEditor field;
        juce::String shown;
    };

    PartPanel(CircuitView& owner, const wdf::SchematicComponent& part) : view(owner), id(part.id) {
        const auto property = [&](const char* key) {
            const auto it = part.properties.find(key);
            return it != part.properties.end() ? juce::String(it->second) : juce::String();
        };
        const auto label = property("label");
        title.setText((label.isEmpty() ? juce::String(part.id) : label) + "  " + property("model"), juce::dontSendNotification);
        title.setFont(editor::Fonts::bold(Ui::bodyFont));
        for (auto* child : std::initializer_list<juce::Component*>{&title, &note, &warning, &left, &right, &reset, &beyond})
            addChildComponent(child);
        title.setVisible(true);
        for (auto* text : {&note, &warning})
            text->setFont(editor::Fonts::regular(Ui::smallFont));
        note.setColour(juce::Label::textColourId, juce::Colour(0xFF94A3B8));
        warning.setColour(juce::Label::textColourId, amber);
        left.onClick = [this] { view.side_ = 0; view.show(false); };
        right.onClick = [this] { view.side_ = 1; view.show(false); };
        for (auto* side : {&left, &right})
            side->setTooltip("The left and right units differ: which one to adjust");
        beyond.setTooltip("Let the slider go past what the real part varies by, to mod the device");
        beyond.onClick = [this] { refresh(); };
        const auto unitSymbol = part.type == "cap" ? "F" : part.type == "ind" ? "H" : part.type == "res" || part.type == "pot" || part.type == "varres" ? "Ω" : "";
        for (const auto& [param, range] : editable(view.drawn_, part, 0)) {
            auto& row = rows.emplace_back();
            row.param = param;
            row.key = part.id + '.' + param;
            const bool factor = isFactor(param);
            row.name = param == "hfe" ? "hFE: " : param == "ia" ? "Plate current: " : param == "vf" ? "Forward voltage: "
                     : param == "value" || param == "totalR" || param == "maxR" ? "" : param + ": ";
            // A factor reads as percent of the typical part the drawing's model card describes.
            row.scale = factor ? 100. : 1.;
            if (factor)
                row.text = [](double v) { return juce::String(juce::roundToInt(v)) + " %"; };
            else
                row.text = [unitSymbol](double v) { return juce::String::fromUTF8(editor::formatValue(v, unitSymbol).c_str()); };
            row.slider.onValueChange = [this, &row] {
                row.field.setText(row.text(row.slider.getValue()), false);
                if (!row.slider.isMouseButtonDown())
                    view.pin({row.key}, row.slider.getValue() / row.scale);
            };
            row.slider.onDragEnd = [this, &row] { view.pin({row.key}, row.slider.getValue() / row.scale); };
            // Typed values may leave the tolerance without the unlock; only what the solver cannot take is clamped.
            const auto typed = [this, &row, factor] {
                const auto text = row.field.getText();
                const double shown = factor ? text.retainCharacters("0123456789.").getDoubleValue() : editor::parseValue(text.toStdString());
                const double nominal = nominalOf(row);
                if (text == row.shown)
                    return;
                if (std::isfinite(shown) && shown > 0.)
                    view.pin({row.key}, std::clamp(shown / row.scale, nominal / (factor ? 4. : 10.), nominal * (factor ? 4. : 10.)));
                else
                    refresh();
            };
            row.field.onReturnKey = typed;
            row.field.onFocusLost = typed;
            row.field.setJustification(juce::Justification::centredRight);
            row.caption.setFont(editor::Fonts::regular(Ui::smallFont));
            row.caption.setColour(juce::Label::textColourId, juce::Colour(0xFFCBD5E1));
            addAndMakeVisible(row.caption);
            addChildComponent(row.slider);
            addChildComponent(row.field);
        }
        reset.onClick = [this] {
            std::vector<std::string> keys;
            for (const auto& row : rows)
                keys.push_back(row.key);
            view.pin(keys, std::nullopt);
        };
    }

    ~PartPanel() override {
        for (auto& row : rows)
            row.field.onFocusLost = nullptr;
    }

    const wdf::SchematicComponent& part() const { return *std::ranges::find(view.drawn_.components, id, &wdf::SchematicComponent::id); }
    double nominalOf(const Row& row) const { return editable(view.drawn_, part(), 0).at(row.param).nominal; }

    void refresh() {
        const auto ranges = editable(view.drawn_, part(), view.unit().serial);
        const bool ideal = view.unit().ideal();
        juce::String mod;
        for (auto& row : rows) {
            const auto& range = ranges.at(row.param);
            const double now = range.value(view.unit(), row.key), wide = isFactor(row.param) ? 4. : 10.;
            const bool outside = range.mod(now);
            juce::String caption = (row.name.isEmpty() ? juce::String("Drawn ") : row.name + "drawn ") + row.text(range.nominal * row.scale);
            if (!ideal)
                caption << ", this unit " << row.text(now * row.scale);
            caption << "\n" << (range.graded ? "Real part " + row.text(range.graded->lo() * row.scale) + " to " + row.text(range.graded->hi() * row.scale)
                                            : juce::String("No tolerance on this part, it plays as drawn"));
            row.caption.setText(caption, juce::dontSendNotification);
            const bool open = !range.graded || outside || beyond.getToggleState();
            const double lo = open ? range.nominal / wide : range.graded->lo(), hi = open ? range.nominal * wide : range.graded->hi();
            row.slider.setRange(lo * row.scale, hi * row.scale, 0.);
            row.slider.setSkewFactorFromMidPoint(open ? range.nominal * row.scale : (lo + hi) / 2. * row.scale);
            row.slider.setValue(now * row.scale, juce::dontSendNotification);
            row.shown = row.text(now * row.scale);
            row.field.setText(row.shown, false);
            row.field.setColour(juce::TextEditor::textColourId, outside ? amber : juce::Colours::white);
            row.field.applyColourToAllText(outside ? amber : juce::Colours::white);
            if (outside && mod.isEmpty())
                mod = range.graded ? "Outside the real part's " + spread(*range.graded) + ": a mod, not this unit's spread" : "Changed from the drawing: a mod";
            for (auto* control : std::initializer_list<juce::Component*>{&row.slider, &row.field})
                control->setVisible(!ideal);
        }
        warning.setText(failed ? "No working point with that value: the last working value keeps playing" : mod, juce::dontSendNotification);
        warning.setVisible(!ideal && warning.getText().isNotEmpty());
        beyond.setVisible(!ideal && std::ranges::any_of(ranges, [](const auto& entry) { return entry.second.graded.has_value(); }));
        reset.setVisible(!ideal && !rows.empty());
        note.setText(rows.empty() ? "Nothing on this part to adjust."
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
        int height = 2 * Ui::gap + 24 + (note.isVisible() ? 34 : 0) + (warning.isVisible() ? 34 : 0) + (reset.isVisible() ? 36 : 0);
        for (const auto& row : rows)
            height += 34 + (row.slider.isVisible() ? 30 : 0);
        setSize(getWidth(), height);
        resized();
    }

    static juce::String spread(const wdf::GradedParam& graded) {
        const auto percent = [](double fraction) { return juce::String(juce::roundToInt(fraction * 100.)); };
        if (!graded.spec.relative)
            return "range";
        return std::abs(graded.spec.lo + graded.spec.hi) < 1e-9 ? percent(graded.spec.hi) + " %"
                                                                 : percent(graded.spec.lo) + "/+" + percent(graded.spec.hi) + " %";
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
            if (row.slider.isVisible()) {
                auto line = area.removeFromTop(30).reduced(0, 3);
                row.field.setBounds(line.removeFromRight(90));
                row.slider.setBounds(line.withTrimmedRight(Ui::gap));
            }
        }
        if (warning.isVisible())
            warning.setBounds(area.removeFromTop(34));
        if (note.isVisible())
            note.setBounds(area.removeFromTop(34));
        if (reset.isVisible()) {
            auto line = area.removeFromTop(36).withTrimmedTop(6);
            reset.setBounds(line.removeFromLeft(170));
            beyond.setBounds(line.withTrimmedLeft(Ui::gap));
        }
    }

    void paint(juce::Graphics& g) override {
        g.setColour(juce::Colour(0xF0151A21));
        g.fillRoundedRectangle(getLocalBounds().toFloat(), Ui::corner);
        g.setColour(juce::Colour(0xFF354956));
        g.drawRoundedRectangle(getLocalBounds().toFloat().reduced(.5f), Ui::corner, 1.f);
    }

    CircuitView& view;
    std::string id;
    bool failed = false;
    juce::Label title, note, warning;
    juce::TextButton left{"L"}, right{"R"}, reset{"Back to this unit's draw"};
    juce::ToggleButton beyond{"Beyond tolerance"};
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

void CircuitView::show(bool refit) {
    const auto view = canvas_.viewState();
    canvas_.setDocument(wdf::withUnit(drawn_, unit()));
    refit ? fit() : canvas_.setViewState(view);
    marked_.clear();
    if (!unit().ideal())
        for (const auto& part : drawn_.components)
            for (const auto& [param, range] : editable(drawn_, part, unit().serial)) {
                const double value = range.value(unit(), part.id + '.' + param);
                if (range.mod(value) || (range.graded && std::abs(value - range.nominal) > .5 * std::abs((value > range.nominal ? range.graded->hi() : range.graded->lo()) - range.nominal))) {
                    marked_[part.id] = range.mod(value);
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

// The value is tried on the device first, its DC search seeded from the drawing as the player builds it, so a value
// with no working point never reaches the player and the last working one keeps playing.
static bool solves(const wdf::LiveWDFDocument& drawn, const wdf::Unit& unit) {
    try {
        const auto circuit = [&](const wdf::Unit& build) {
            auto built = wdf::withUnit(drawn, build).toCircuit();
            wdf::replaceMainsSupplies(built, drawn, 48000., true);
            return built;
        };
        const wdf::Engine seed(circuit({}), 48000.);
        const wdf::Engine engine(circuit(unit), 48000.);
        std::vector<double> nodes, roots;
        return engine.solveDc(nodes, roots);
    } catch (const std::exception&) {
        return false;
    }
}

void CircuitView::pin(const std::vector<std::string>& keys, std::optional<double> value) {
    auto units = units_;
    const bool same = units_[0].toJson() == units_[1].toJson();
    for (size_t side = 0; side < 2; ++side)
        for (const auto& key : keys)
            if (same || side == side_)
                value ? void(units[side].set[key] = *value) : void(units[side].set.erase(key));
    const bool works = !value || solves(drawn_, units[side_]);
    if (panel_ != nullptr)
        panel_->failed = !works;
    if (!works)
        return panel_->refresh();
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
    for (const auto& [id, mod] : marked_)
        if (const auto part = std::ranges::find(drawn_.components, id, &wdf::SchematicComponent::id); part != drawn_.components.end()) {
            g.setColour(mod ? amber : juce::Colour(0xFF94A3B8));
            g.fillEllipse(juce::Rectangle<float>(2 * radius, 2 * radius).withCentre(canvas_.partCentrePixel(*part) + juce::Point(grid, -grid) * .9f));
        }
    if (litePlays_ && !unit().ideal()) {
        const juce::String text = "Lite plays the Ideal unit: part edits are heard on Full";
        const auto font = editor::Fonts::regular(Ui::smallFont);
        const auto box = getLocalBounds().removeFromTop(22 + Ui::gap).reduced(Ui::gap, 0).withTrimmedTop(Ui::gap)
                             .removeFromLeft(juce::roundToInt(juce::GlyphArrangement::getStringWidth(font, text)) + 16).toFloat();
        g.setColour(juce::Colour(0xE0151A21));
        g.fillRoundedRectangle(box, Ui::corner);
        g.setColour(amber);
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
