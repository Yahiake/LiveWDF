#pragma once

// The shown device's circuit as the chosen unit plays it: wheel, pinch and drag zoom and pan, a double click fits.
// A click on a part opens its panel, which pins the part inside its tolerance in the unit's `set`.

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "SchematicEditor.h"
#include "format/Unit.h"

namespace livewdf {

class CircuitView final : public juce::Component {
public:
    explicit CircuitView(editor::SchematicEditor& canvas);
    ~CircuitView() override;

    void setDocument(const wdf::LiveWDFDocument& drawn);
    void setUnits(const std::array<wdf::Unit, 2>& units, bool litePlays);
    void openPart(const std::string& id);
    void zoomAt(juce::Point<float> at, float scale) { move(at, at, scale); }
    std::function<void(const std::array<wdf::Unit, 2>&)> onUnits;

    /// A part parameter a unit may pin; a value outside its tolerance, or any change on a part without one, is a mod.
    struct Range {
        double nominal = 1., draw = 1.;
        std::optional<wdf::GradedParam> graded;
        double value(const wdf::Unit& unit, const std::string& key) const;
        bool mod(double value) const;
    };
    /// How many parts the unit mods.
    static int mods(const wdf::LiveWDFDocument& drawn, const wdf::Unit& unit);

    void resized() override;
    void visibilityChanged() override;
    void paintOverChildren(juce::Graphics& g) override;
    void mouseDown(const juce::MouseEvent& e) override;
    void mouseDrag(const juce::MouseEvent& e) override;
    void mouseUp(const juce::MouseEvent& e) override;
    void mouseDoubleClick(const juce::MouseEvent& e) override;
    void mouseWheelMove(const juce::MouseEvent& e, const juce::MouseWheelDetails& wheel) override;
    void mouseMagnify(const juce::MouseEvent& e, float scale) override;

private:
    struct PartPanel;
    void show(bool fit);
    void fit();
    void move(juce::Point<float> from, juce::Point<float> to, float scale);
    void pin(const std::vector<std::string>& keys, std::optional<double> value);
    const wdf::Unit& unit() const { return units_[side_]; }

    editor::SchematicEditor& canvas_;
    wdf::LiveWDFDocument drawn_;
    std::array<wdf::Unit, 2> units_;
    size_t side_ = 0;
    bool litePlays_ = false, refit_ = true, pinched_ = false;
    float fitGrid_ = 4.f;
    std::map<std::string, bool> marked_;  // parts away from the drawing, true for a mod
    std::map<int, juce::Point<float>> touches_;
    std::unique_ptr<PartPanel> panel_;
};

}  // namespace livewdf
