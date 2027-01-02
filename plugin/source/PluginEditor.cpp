#include "PluginEditor.h"
#include "Calibration.h"
#include "FactorySchematics.h"
#include "Fonts.h"
#if LIVEWDF_GP50
#include "LinkDevice.h"
#endif
#include "RigPresets.h"
#include "StandaloneInput.h"
#include "format/Calibrate.h"
#include "format/PortImpedance.h"
#include "format/ValueFormat.h"
#include "gui/AboutDialog.h"
#include "gui/DevicePicture.h"
#include <juce_audio_utils/juce_audio_utils.h>
#include <juce_audio_plugin_client/Standalone/juce_StandaloneFilterWindow.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <set>
#include <map>
#include <optional>

namespace livewdf {

namespace {

constexpr int sourceRowHeight = 30;
constexpr int sourceRowsHeight = sourceRowHeight + 8;

namespace Ui = editor::Ui;
// The phone's device knobs, three across even a narrow phone.
int phoneKnobColumns(int width) { return juce::jmax(3, width / 120); }

const char* outputParameter(bool reverb) { return reverb ? "reverb_mix" : "cab_enabled"; }

const char* namTag(LiveWDFPluginProcessor::NamStatus status) {
    using enum LiveWDFPluginProcessor::NamStatus;
    return status == missing ? "MISSING" : status == broken ? "BROKEN" : "NAM";
}

int switchTextWidth(const juce::String& text) {
    return juce::roundToInt(juce::GlyphArrangement::getStringWidth(editor::Fonts::semiBold(Ui::bodyFont), text));
}

/// A switch that chooses between named positions: every position on show with the playing one lit, or the
/// dropdown when they do not fit the width it is given.
class SwitchSelector : public juce::Component {
public:
    SwitchSelector(const juce::String& caption, const juce::StringArray& positions, int position, std::function<void(int)> pick)
        : box_(caption) {
        caption_.setText(caption, juce::dontSendNotification);
        caption_.setFont(editor::Fonts::semiBold(12.5f));
        caption_.setColour(juce::Label::textColourId, juce::Colour(0xFFCBD5E1));
        caption_.setJustificationType(juce::Justification::centredRight);
        addAndMakeVisible(caption_);
        for (int i = 0; i < positions.size(); ++i) {
            auto& segment = *segments_.add(new juce::TextButton(positions[i]));
            editor::UiLookAndFeel::setLevel(segment, editor::UiLookAndFeel::ButtonLevel::device);
            segment.setClickingTogglesState(true);
            segment.setRadioGroupId(1);
            segment.setToggleState(i == position, juce::dontSendNotification);
            segment.setTitle(caption + " " + positions[i]);
            segment.setConnectedEdges((i > 0 ? juce::Button::ConnectedOnLeft : 0)
                                      | (i + 1 < positions.size() ? juce::Button::ConnectedOnRight : 0));
            segment.onClick = [&segment, pick, i] { if (segment.getToggleState()) pick(i); };
            addChildComponent(segment);
        }
        box_.setTitle(caption);
        box_.addItemList(positions, 1);
        box_.onChange = [this, pick] { pick(box_.getSelectedItemIndex()); };
        box_.setSelectedItemIndex(position, juce::dontSendNotification);
        addChildComponent(box_);
    }

    int captionWidth() const { return switchTextWidth(caption_.getText()) + caption_.getBorderSize().getLeftAndRight() + Ui::gap; }
    int preferredWidth() const {
        int width = captionWidth();
        for (const auto* segment : segments_)
            width += switchTextWidth(segment->getButtonText()) + 2 * Ui::gutter + Ui::gap;
        return width;
    }
    int dropdownWidth() const {
        int widest = 0;
        for (const auto* segment : segments_)
            widest = juce::jmax(widest, switchTextWidth(segment->getButtonText()));
        return captionWidth() + widest + 2 * Ui::gutter + Ui::deviceButton;
    }

    void resized() override {
        auto area = getLocalBounds();
        caption_.setBounds(area.removeFromLeft(captionWidth()).withTrimmedRight(Ui::gap));
        const bool fits = area.getWidth() >= preferredWidth() - captionWidth();
        box_.setVisible(!fits);
        box_.setBounds(area);
        for (int i = 0; i < segments_.size(); ++i) {
            segments_[i]->setVisible(fits);
            segments_[i]->setBounds(area.getX() + area.getWidth() * i / segments_.size(), area.getY(),
                                    area.getWidth() * (i + 1) / segments_.size() - area.getWidth() * i / segments_.size(),
                                    area.getHeight());
        }
    }

private:
    juce::Label caption_;
    juce::OwnedArray<juce::TextButton> segments_;
    juce::ComboBox box_;
};

/// **The loader's own words, on the line that says what is playing.** Reading
/// a geometry-only sheet can be successful and still worth saying something:
/// a part type the library does not have, or a sheet with no `in`/`out` part
/// so its terminals come from the stale names in the io block. Those answers
/// live on the document, which is what makes one helper cover every load.
juce::String loadNoteSuffix(const wdf::LiveWDFDocument& doc) {
    juce::String suffix;
    constexpr const size_t kMaxNotesShown = 3;
    for (size_t i = 0; i < doc.loadWarnings.size() && i < kMaxNotesShown; ++i)
        suffix += " -- " + juce::String(doc.loadWarnings[i]);
    if (doc.loadWarnings.size() > kMaxNotesShown)
        suffix += " ...";
    return suffix;
}

bool loadImpulseFromUrl(LiveWDFPluginProcessor& processor, bool reverb, const juce::URL& url) {
    if (url.isLocalFile())
        return processor.loadOutputImpulse(reverb, url.getLocalFile());

#if JUCE_ANDROID
    const auto document = juce::AndroidDocument::fromDocument(url);
    auto input = document.createInputStream();
    if (input == nullptr)
        return false;

    const auto folder = juce::File::createTempFile({});
    if (folder.createDirectory().failed())
        return false;
    const auto cleanup = juce::ScopeGuard{[&folder] { folder.deleteRecursively(); }};
    auto name = juce::File::createLegalFileName(document.getInfo().getName());
    if (name.isEmpty())
        name = "Impulse.wav";
    const auto file = folder.getChildFile(name);
    auto output = file.createOutputStream();
    if (output == nullptr || output->writeFromInputStream(*input, -1) <= 0)
        return false;
    output->flush();
    if (output->getStatus().failed())
        return false;
    output.reset();
    return processor.loadOutputImpulse(reverb, file);
#else
    return false;
#endif
}

// A knob of the rig's own DSP devices in its effect's units, as the processor maps the pot to it
// (outputEffectSettings for the echoes, playDsp for the others). None for a circuit's pot.
struct DspUnit {
    float offset, step, steps;
    const char* units;
    const char *off = nullptr, *on = nullptr;
    float (*tapered)(float) = nullptr;
};

std::optional<DspUnit> dspUnit(const std::string& device, size_t knob) {
    static constexpr DspUnit echo[] = {{0.0f, 1.0f, OutputEffects::maxEchoDelayMs, " ms"}, {0.0f, 0.5f, 190.0f, " %"},
                                       {0.0f, 0.0f, 1.0f, "", "Off", "On"}, {0.1f, 0.01f, 490.0f, " Hz"}, {0.0f, 0.5f, 200.0f, " %"},
                                       {0.0f, 1.0f, 100.0f, " %"}, {0.0f, 0.0f, 1.0f, "", "Off", "On"}, {0.0f, 0.0f, 1.0f, "", "Stereo", "Mono"}};
    static constexpr DspUnit gate[] = {{0.0f, 1.0f, 0.0f, " dB", nullptr, nullptr, NoiseGate::thresholdDb},
                                       {0.0f, 1.0f, 0.0f, " ms", nullptr, nullptr, NoiseGate::decayMs}, {0.0f, 0.0f, 1.0f, "", "Reduction", "Mute"}};
    static constexpr DspUnit nam[] = {{-24.0f, 1.0f, 48.0f, " dB"}, {-24.0f, 1.0f, 48.0f, " dB"}};
    static constexpr DspUnit leslie[] = {{0.0f, 0.0f, 1.0f, "", "Slow", "Fast"}, {0.0f, 1.0f, 100.0f, " %"}, {0.0f, 1.0f, 100.0f, " %"}};
    if ((device == chain::digitalEcho || device == chain::tapeEcho) && knob < std::size(echo))
        return echo[knob];
    if (device == chain::noiseGate && knob < std::size(gate))
        return gate[knob];
    if (device == chain::leslie && knob < std::size(leslie))
        return leslie[knob];
    if (device == chain::namCapture && knob < std::size(nam))
        return nam[knob];
    return std::nullopt;
}

void askName(juce::Component& editor, const juce::String& title, std::function<void(const juce::String&)> named) {
    auto* window = new juce::AlertWindow(title, "Name", juce::MessageBoxIconType::NoIcon, &editor);
    window->addTextEditor("name", {});
    window->addButton("Save", 1, juce::KeyPress(juce::KeyPress::returnKey));
    window->addButton("Cancel", 0, juce::KeyPress(juce::KeyPress::escapeKey));
    window->enterModalState(true, juce::ModalCallbackFunction::create(
        [safe = juce::Component::SafePointer(&editor), window, named = std::move(named)](int result) {
            const auto name = juce::File::createLegalFileName(window->getTextEditorContents("name").trim());
            if (safe != nullptr && result == 1 && name.isNotEmpty())
                named(name);
        }), true);
}

} // anonymous

// The cab and reverb pages, laid out as a circuit's: the slot bar, the device's picture where a circuit shows
// its schematic, and the knob row at the same height. Clicking the name swaps the picture and knobs for a grid of the choices.
class LiveWDFPluginEditor::OutputEffectsPanel final : public juce::Component {
public:
    explicit OutputEffectsPanel(LiveWDFPluginEditor& editor)
        : editor_(editor), parameters_(editor.processor_.getAPVTS()),
          cabAdjustAttachment_(parameters_, "cab_adjust_on", cabAdjust_) {
        setOpaque(true);
        constexpr struct {
            const char* id;
            const char* label;
            const char* units;
        } controls[] = {
            {"cab_tightness", "TIGHTNESS", " %"}, {"cab_transparency", "TRANSPARENCY", " %"},
            {"reverb_size", "SIZE", " %"}, {"reverb_predelay", "PRE-DELAY", " ms"}, {"reverb_mix", "LEVEL", " %"},
        };
        for (size_t i = 0; i < knobs_.size(); ++i) {
            knobs_[i].setLabel(controls[i].label);
            knobs_[i].setSuffix(controls[i].units);
            knobs_[i].setAccentColor(juce::Colour(0xFFFFB800));
            knobs_[i].setViewportIgnoreDragFlag(true);
            attachments_[i] = std::make_unique<SliderAttachment>(parameters_, controls[i].id, knobs_[i].slider());
            addChildComponent(knobs_[i]);
        }
        cabAdjust_.onClick = cabAdjust_.onStateChange = [this] {
            for (size_t i = 0; i < 2; ++i)
                knobs_[i].setEnabled(cabAdjust_.getToggleState());
        };
        cabAdjust_.onClick();
        addChildComponent(cabAdjust_);
        title_.setFont(editor::Fonts::bold(compactLayout ? Ui::titleFont : 13.0f));
        name_.setFont(editor::Fonts::bold(compactLayout ? Ui::titleFont : 15.0f));
        name_.setColour(juce::Label::textColourId, juce::Colour(0xFFEDF3F6));
        previous_.onClick = [this] { step(-1); };
        next_.onClick = [this] { step(1); };
        name_.setInterceptsMouseClicks(false, false);
        more_.setTooltip("Suggested cabinet, your own WAV, credits");
        more_.onClick = [this] { editor_.showOutputImpulseMenu(slot_ == ChainView::reverb, more_); };
        for (auto* child : std::initializer_list<juce::Component*>{&title_, &name_, &previous_, &next_, &more_})
            addAndMakeVisible(child);
        for (auto* button : {&previous_, &next_, &more_})
            editor::UiLookAndFeel::setLevel(*button, editor::UiLookAndFeel::ButtonLevel::device);
    }

    void show(int slot) {
        slot_ = slot;
        if (slot < ChainView::cab)
            picking_ = false;
        refresh(true);
    }

    /// Follows the chosen impulse; cheap when nothing changed, as the editor's timer calls it.
    void refresh(bool force = false) {
        if (!force && currentName() == name_.getText())
            return;
        const bool output = slot_ >= ChainView::cab;
        for (auto* child : getChildren())
            child->setVisible(output);
        title_.setText(output ? ChainView::titles[slot_] : "", juce::dontSendNotification);
        name_.setText(currentName(), juce::dontSendNotification);
        resized();
        repaint();
    }

    void paint(juce::Graphics& g) override {
        g.fillAll(juce::Colour(0xFF0F1216));
        if (slot_ < ChainView::cab)
            return;
        if (!compactLayout) {
            g.setColour(juce::Colour(0xFF12151A));
            g.fillRect(bar_);
            g.setColour(juce::Colour(0xFF262E3B));
            g.drawHorizontalLine(bar_.getBottom(), 0.0f, static_cast<float>(getWidth()));
        }
        const auto kind = slot_ == ChainView::cab ? "Cabinet: " : "Reverb: ";
        if (!picking_) {
            g.setColour(juce::Colour(0xFF14171C));
            g.fillRect(knobRow_);
            g.setColour(juce::Colour(0xFF262E3B));
            g.drawHorizontalLine(knobRow_.getY(), 0.0f, static_cast<float>(getWidth()));
            return editor::DevicePicture::draw(g, picture_, kind + pictureName(current()));
        }
        const auto names = choices();
        const auto drawCard = [&](juce::Rectangle<float> card, const juce::String& label, const juce::String& picture, bool chosen) {
            g.setColour(juce::Colour(0xFF1D2A34).withMultipliedAlpha(picture.isEmpty() ? 0.5f : 1.0f));
            g.fillRoundedRectangle(card, 8.0f);
            g.setColour(chosen ? juce::Colour(0xFFE3B85E) : juce::Colour(0xFF354956));
            g.drawRoundedRectangle(card.reduced(0.5f), 8.0f, chosen ? 2.0f : 1.0f);
            card.reduce(6.0f, 6.0f);
            const auto text = card.removeFromBottom(18.0f);
            if (picture.isNotEmpty())
                editor::DevicePicture::draw(g, card.reduced(2.0f), kind + picture);
            g.setColour(juce::Colour(0xFFEDF3F6).withMultipliedAlpha(picture.isEmpty() ? 0.5f : 1.0f));
            g.setFont(editor::Fonts::semiBold(12.0f));
            g.drawFittedText(label, text.toNearestInt(), juce::Justification::centred, 1, 0.8f);
        };
        const bool following = slot_ == ChainView::cab && editor_.processor_.shown().cabinetFollowsSuggestion();
        if (!suggestedCard_.isEmpty()) {
            const auto name = names[suggested()];
            drawCard(suggestedCard_, "Suggested - " + (name.isEmpty() ? "no match for this amp" : name), name, following);
            g.setColour(juce::Colour(0xFF262E3B));
            g.drawHorizontalLine(juce::roundToInt(suggestedCard_.getBottom() + 8.0f), 12.0f, static_cast<float>(getWidth() - 12));
        }
        for (size_t i = 0; i < cards_.size(); ++i)
            drawCard(cards_[i], names[static_cast<int>(i)], names[static_cast<int>(i)], !following && static_cast<int>(i) == current());
    }

    void resized() override {
        auto area = getLocalBounds();
        // The slot bar: one row on desktop as the circuit's, a title row over a big name on a phone.
        if (compactLayout) {
            title_.setBounds(area.removeFromTop(Ui::deviceButton));
            area.removeFromTop(Ui::gap);
        }
        bar_ = compactLayout ? area.removeFromTop(Ui::deviceButton) : area.removeFromTop(sourceRowsHeight);
        auto bar = compactLayout ? bar_ : bar_.reduced(12, 6);
        if (!compactLayout)
            title_.setBounds(bar.removeFromLeft(72));
        more_.setBounds(bar.removeFromRight(compactLayout ? Ui::deviceButton : 52).reduced(compactLayout ? 0 : 4, 0));
        bar.removeFromRight(compactLayout ? Ui::gap : 0);
        const int arrow = compactLayout ? Ui::deviceButton : 24;
        previous_.setBounds(bar.removeFromLeft(arrow).reduced(1, 0));
        const int text = juce::roundToInt(juce::GlyphArrangement::getStringWidth(name_.getFont(), name_.getText())) + 12;
        name_.setBounds(bar.removeFromLeft(juce::jmin(text, bar.getWidth() - arrow)));
        next_.setBounds(bar.removeFromLeft(arrow).reduced(1, 0));

        const auto shown = knobsShown();
        for (auto& knob : knobs_)
            knob.setVisible(!picking_ && std::find(shown.begin(), shown.end(), &knob) != shown.end());
        cabAdjust_.setVisible(!picking_ && slot_ == ChainView::cab);
        cards_.clear();
        suggestedCard_ = {};
        if (picking_)
            return layoutCards(compactLayout ? area.withTrimmedTop(Ui::gap) : area.reduced(12, 8));

        juce::Component* toggle = cabAdjust_.isVisible() ? &cabAdjust_ : nullptr;
        if (compactLayout) {
            picture_ = area.removeFromTop(juce::jmin(180, area.getHeight() / 3)).reduced(0, Ui::gap).toFloat();
            if (toggle != nullptr)
                toggle->setBounds(area.removeFromTop(Ui::deviceButton));
            const int columns = phoneKnobColumns(area.getWidth());
            for (size_t i = 0; i < shown.size(); ++i) {
                const int column = static_cast<int>(i) % columns, row = static_cast<int>(i) / columns;
                shown[i]->setBounds(area.getX() + area.getWidth() * column / columns, area.getY() + row * Ui::deviceKnob,
                                    area.getWidth() / columns, Ui::deviceKnob);
            }
            knobRow_ = {};
            return;
        }
        knobRow_ = area.removeFromBottom(140);
        picture_ = area.reduced(12, 10).toFloat();
        picture_ = picture_.withSizeKeepingCentre(juce::jmin(picture_.getWidth(), picture_.getHeight() * 1.8f), picture_.getHeight());
        auto row = knobRow_.reduced(12, 4);
        if (toggle != nullptr)
            toggle->setBounds(row.removeFromLeft(150).withSizeKeepingCentre(150, 28));
        for (auto* knob : shown)
            knob->setBounds(row.removeFromLeft(92));
    }

    void mouseUp(const juce::MouseEvent& event) override {
        if (name_.getBounds().contains(event.getPosition())) {
            picking_ = !picking_;
            return refresh(true);
        }
        if (suggestedCard_.contains(event.position) && editor_.processor_.selectSuggestedCabinet()) {
            editor_.setOutputEnabled(false, true);
            picking_ = false;
            return refresh(true);
        }
        for (size_t i = 0; i < cards_.size(); ++i)
            if (cards_[i].contains(event.position)) {
                choose(static_cast<int>(i));
                picking_ = false;
                return refresh(true);
            }
    }

private:
    std::vector<VintageKnob*> knobsShown() {
        const size_t from = slot_ == ChainView::cab ? 0 : 2, to = slot_ == ChainView::cab ? 2 : 5;
        std::vector<VintageKnob*> shown;
        for (size_t i = from; slot_ >= ChainView::cab && i < to; ++i)
            shown.push_back(&knobs_[i]);
        return shown;
    }

    juce::StringArray choices() const {
        juce::StringArray names;
        for (const auto& entry : editor_.processor_.factoryOutputImpulses(slot_ == ChainView::reverb))
            names.add(entry.name);
        return names;
    }

    int current() const { return indexOf(editor_.processor_.shown().outputImpulseId(slot_ == ChainView::reverb)); }
    int suggested() const { return indexOf(editor_.processor_.shown().suggestedCabinetId()); }

    int indexOf(const juce::String& id) const {
        const auto entries = editor_.processor_.factoryOutputImpulses(slot_ == ChainView::reverb);
        const auto at = std::find_if(entries.begin(), entries.end(), [&](const auto& entry) { return id == entry.id; });
        return at == entries.end() ? -1 : static_cast<int>(at - entries.begin());
    }

    // An imported impulse is not among the choices; it shows by its own name.
    juce::String pictureName(int index) const {
        return index >= 0 ? choices()[index] : editor_.processor_.shown().outputImpulseName(slot_ == ChainView::reverb);
    }

    juce::String currentName() const {
        if (slot_ < ChainView::cab)
            return {};
        const bool suggested = slot_ == ChainView::cab && editor_.processor_.shown().cabinetFollowsSuggestion();
        return (suggested ? "Suggested - " : "") + pictureName(current()) + " " + juce::String::charToString(0x25BE);
    }

    void choose(int index) {
        const bool reverb = slot_ == ChainView::reverb;
        if (editor_.processor_.selectFactoryOutputImpulse(reverb, editor_.processor_.factoryOutputImpulses(reverb)[static_cast<size_t>(index)].id))
            editor_.setOutputEnabled(reverb, true);
    }

    void step(int offset) {
        const int count = choices().size();
        if (count > 0) {
            choose((juce::jmax(0, current()) + offset + count) % count);
            refresh(true);
        }
    }

    void layoutCards(juce::Rectangle<int> area) {
        const int count = choices().size(), top = slot_ == ChainView::cab ? 1 : 0;
        const int columns = juce::jmax(2, area.getWidth() / 150);
        const int rows = (count + columns - 1) / columns + top;
        const int height = juce::jlimit(64, 130, (area.getHeight() - (rows - 1 + top) * 8) / juce::jmax(1, rows));
        const int width = (area.getWidth() - (columns - 1) * 8) / columns;
        // The amp's suggestion sits alone above the choices, two cards wide so its longer name fits.
        suggestedCard_ = top == 0 ? juce::Rectangle<float>() : area.removeFromTop(height + 16).withSize(2 * width + 8, height).toFloat();
        for (int i = 0; i < count; ++i)
            cards_.push_back(juce::Rectangle<int>(area.getX() + (i % columns) * (width + 8), area.getY() + (i / columns) * (height + 8),
                                                  width, height).toFloat());
    }

    LiveWDFPluginEditor& editor_;
    juce::AudioProcessorValueTreeState& parameters_;
    int slot_ = ChainView::cab;
    bool picking_ = false;
    juce::Label title_, name_;
    juce::TextButton previous_{juce::String::charToString(0x2039)}, next_{juce::String::charToString(0x203a)};
    juce::TextButton more_{juce::String::fromUTF8("•••")};
    juce::ToggleButton cabAdjust_{"Cab adjustments"};
    ButtonAttachment cabAdjustAttachment_;
    std::array<VintageKnob, 5> knobs_;
    std::array<std::unique_ptr<SliderAttachment>, 5> attachments_;
    juce::Rectangle<int> bar_, knobRow_;
    juce::Rectangle<float> picture_, suggestedCard_;
    std::vector<juce::Rectangle<float>> cards_;
};

LiveWDFPluginEditor::LiveWDFPluginEditor(LiveWDFPluginProcessor& p)
    : AudioProcessorEditor(&p), processor_(p), restoredDocumentRevision_(p.getRestoredDocumentRevision()) {
    VintageKnob::dialHitsOnly = compactLayout;
    setLookAndFeel(&lookAndFeel_);

    // 1. Title Label
    titleLabel_.setText("LIVEWDF", juce::dontSendNotification);
    titleLabel_.setFont(editor::Fonts::bold(16.0f));
    titleLabel_.setColour(juce::Label::textColourId, juce::Colour(0xFFFFFFFF));
    addAndMakeVisible(titleLabel_);

    // The plugin editor is often opened before the standalone editor, so it is
    // also a valid first run. Install the factory set here; the marker makes
    // this a cheap no-op after the first binary has done it.
    if (const auto factory = FactorySchematics::ensureInstalled(); factory.failed())
        juce::Logger::writeToLog("Factory schematics: " + factory.getErrorMessage());
    presetStepper_.setFactoryFolder(FactorySchematics::folder());
    presetStepper_.setCurrentFile(processor_.getCurrentCircuitFile());
    presetStepper_.onPresetChosen = [this](const juce::File& file) { loadCircuitFile(file); };
    presetStepper_.skips = [](const juce::File& file) { return file.getFileNameWithoutExtension() == juce::String(std::string(chain::namCapture)); };

    // 2. Circuit and output selectors
    editor::UiLookAndFeel::setLevel(moreBtn_, editor::UiLookAndFeel::ButtonLevel::device);
    addChildComponent(powerAmpSelector_);
    powerAmpSelector_.addItemList({"Preamp", "Power amp", "Both"}, 1);
    powerAmpSelector_.setTooltip("Choose the preamp, power amp, or complete amp circuit.");
    powerAmpAttach_ = std::make_unique<ComboBoxAttachment>(processor_.getAPVTS(), "power_amp", powerAmpSelector_);
    addAndMakeVisible(circuitLabel_);
    effectsPanel_ = std::make_unique<OutputEffectsPanel>(*this);
    addChildComponent(*effectsPanel_);
    refreshOutputSelectors();

    loadFileBtn_.onClick = [this] { openCircuitFileChooser(); };
    addAndMakeVisible(loadFileBtn_);
    if (chain::rig || chain::synth) {
        rigPresetsBtn_.setTooltip(chain::synth ? "Load a preset: the voice's knobs and the reverb"
                                               : "Load a whole rig: every device, its knobs, the cab and reverb");
        rigPresetsBtn_.onClick = [this] { showRigPresets(); };
        if (compactLayout || chain::synth)
            addAndMakeVisible(rigPresetsBtn_);
        else for (int i = 0; i < LiveWDFPluginProcessor::kQuickRigs; ++i) {
            auto& block = quickRigBtns_[static_cast<size_t>(i)];
            block.setTooltip("Click to play this rig, right-click to change or clear it");
            block.onPress = [this, i, &block](bool rightClick) {
                if (processor_.quickRigFile(i) == juce::File())
                    return showRigPresets(i);
                if (!rightClick)
                    return processor_.selectQuickRig(i);
                juce::PopupMenu menu;
                menu.addItem("Pick rig preset...", [this, i] { showRigPresets(i); });
                menu.addItem("Save this rig here...", [this, i] { saveRigPreset(i); });
                menu.addItem("Clear", [this, i] { processor_.assignQuickRig(i, {}); });
                menu.showMenuAsync(juce::PopupMenu::Options().withTargetComponent(&block));
            };
            addAndMakeVisible(block);
        }
        titleLabel_.setVisible(chain::synth);
    }

    // 3. Reload Button
    reloadBtn_.onClick = [this] {
        if (circuit().namStatus() >= LiveWDFPluginProcessor::NamStatus::missing)
            return chooseNamCapture([this](const juce::File& capture) { loadCircuitFile(capture); });
        if (processor_.slot(circuitSlot_).reloadCircuit()) {
            refreshCircuitView(" · Reloaded");
        } else {
            // **A reload that went dead says why**, because the usual reason
            // now is a file the format refuses outright, and the fix is in the
            // reason's words.
            const juce::String reason = circuit().lastError();
            presetStepper_.setName(reason.isEmpty() ? juce::String("Reload failed")
                                                    : "Reload failed -- " + reason);
        }
    };
    addAndMakeVisible(reloadBtn_);

    cpuMeter_.deviceName = [this](int unit) { return processor_.slot(unit).getCurrentCircuitFile().getFileNameWithoutExtension(); };
    cpuMeter_.tag = [this](int unit) {
        const auto& circuit = processor_.slot(unit);
        return circuit.playsNamCapture() ? juce::String("NAM") : juce::String(CpuMeterView::tags[static_cast<size_t>(circuit.kind())]);
    };
    cpuMeter_.deviceDropouts = [] {
        auto* standalone = juce::StandalonePluginHolder::getInstance();
        auto* device = standalone ? standalone->deviceManager.getCurrentAudioDevice() : nullptr;
        return device && device->isOpen() ? device->getXRunCount() : -1;
    };
    addAndMakeVisible(cpuMeter_);

    // 4. Oversampling ComboBox
    oversamplingCombo_.addItem("1x Direct", 1);
    oversamplingCombo_.addItem("2x Polyphase", 2);
    oversamplingCombo_.addItem("4x Polyphase", 3);
    oversamplingCombo_.addItem("8x Polyphase", 4);
    oversamplingCombo_.addItem("2x Halfband IIR", 5);
    oversamplingCombo_.addItem("4x Halfband IIR", 6);
    addAndMakeVisible(oversamplingCombo_);
    oversamplingAttach_ = std::make_unique<ComboBoxAttachment>(processor_.getAPVTS(), "oversampling", oversamplingCombo_);
    cardOversampling_.addItemList({"Card", "1x", "2x", "4x"}, 1);
    cardOversampling_.setTooltip("This card's oversampling: its top end is right at the card's factor, 1x plays it as before. The chain's oversampling stays the floor.");
    addChildComponent(cardOversampling_);

    solveQualityCombo_.addItemList({"Accurate", "Preview"}, 1);
    solveQualityCombo_.setTooltip("Preview uses compiled circuit approximations when available.");
    addAndMakeVisible(solveQualityCombo_);
    addChildComponent(tooHeavy_);
    solveQualityAttach_ = std::make_unique<ComboBoxAttachment>(processor_.getAPVTS(), "solve_quality", solveQualityCombo_);

    // 4b. Mono / stereo. Off (mono) is the default but for studio devices; the processor runs one
    // engine and folds the input to mono. Turning it on runs the right-hand
    // engine as well, at roughly twice the CPU.
    stereoBtn_.setClickingTogglesState(true);
    tunerBtn_.setClickingTogglesState(true);
    stereoBtn_.setTooltip("Runs every circuit twice, once per side, at double the CPU. Stereo effects like ping pong stay stereo either way.");
    addAndMakeVisible(stereoBtn_);
    stereoAttach_ = std::make_unique<ButtonAttachment>(processor_.getAPVTS(), "stereo", stereoBtn_);
    stereoBtn_.onClick = [this] { showUnits(); };
    tunerBtn_.setTooltip("Tune up with the output muted; Esc or the button again closes it");
    tunerBtn_.onClick = [this] {
        processor_.setTunerOpen(tunerBtn_.getToggleState());
        tuner_.setVisible(tunerBtn_.getToggleState());
        tuner_.toFront(tunerBtn_.getToggleState());
    };
    tuner_.onClose = [this] { tunerBtn_.triggerClick(); };
    addAndMakeVisible(tunerBtn_);
    addChildComponent(tuner_);

    // 5. Shared editor canvas, read-only. Mouse and keyboard gestures are
    //    disabled because the plugin is a player: editing belongs in the
    //    standalone editor, and a drag here must not silently diverge from the
    //    engine's document. The rig shows neither circuit nor scope, only controls.
    schematicCanvas_.setInterceptsMouseClicks(false, false);
    schematicCanvas_.setWantsKeyboardFocus(false);
    schematicCanvas_.setMouseClickGrabsKeyboardFocus(false);
    schematicCanvas_.setMouseCursor(juce::MouseCursor::NormalCursor);

    // 6. Dual-Trace Oscilloscope
    oscilloscope_.setBuffers(&processor_.getInputScopeBuffer(), &processor_.getOutputScopeBuffer());
    oscilloscope_.setSampleRate(processor_.getHostSampleRate());
    addChildComponent(circuitView_);
    if (!chain::rig)
        addAndMakeVisible(oscilloscope_);
    circuitView_.onUnits = [this](const std::array<wdf::Unit, 2>& units) {
        processor_.slot(circuitSlot_).setUnits(units[0], units[1]);
        showUnits();
    };
    circuitView_.trial = [this](const wdf::Unit& unit) { return [&circuit = circuit(), unit] { return circuit.unitSolves(unit); }; };
    circuitView_.onUnplayable = [this] { presetStepper_.setName("No working point with that unit: the last one that works keeps playing"); };
    circuitBtn_.setClickingTogglesState(true);
    circuitBtn_.setTooltip(chain::synth ? "Show a card per knob and the circuit in place of the front panel"
        : "Show the circuit in place of the picture: zoom in, and with a unit other than Ideal adjust its parts within their tolerance");
    circuitBtn_.onClick = [this] {
        showCircuit_ = circuitBtn_.getToggleState();
        refreshCircuitView();
        resized();
    };
    addChildComponent(circuitBtn_);
    deviceView_.midi = &processor_.liveMidi.keys;
    deviceView_.switchPosition = [this](int group) { return circuit().getSwitchGroupPosition(group); };
    deviceView_.throwSwitch = [this](int group, int position) {
        processor_.finishSwap();
        circuit().setSwitchGroupPosition(group, position);
    };
    addChildComponent(deviceView_);
    modViewport_.setViewedComponent(&modStrip_, false);
    modViewport_.setScrollBarsShown(false, true);
    addChildComponent(modViewport_);
    addChildComponent(modsLabel_);

    addChildComponent(previewPadBtn_);
    previewPadAttach_ = std::make_unique<ButtonAttachment>(
        processor_.getAPVTS(), "preview_pad", previewPadBtn_);

    backBtn_.onClick = [this] {
        detailOpen_ = compactLayout && browser_ != nullptr && circuit().hasCircuit();
        closeBrowser();
    };
    addChildComponent(backBtn_);
    addAndMakeVisible(chain_);
    addMouseListener(this, true);
    chain_.onSelect = [this](int slot) { selectSlot(slot); };
    chain_.onClear = [this](int slot) {
        processor_.clearSlot(slot);
        refreshCircuitView();
    };
    chain_.onAdd = [this](int before) { showTypeWall(before); };
    chain_.onOrder = [this](const chain::Order& order) { processor_.setChainOrder(order); };

    mixKnob_.setAccentColor(juce::Colour(0xFFD8DEE9)); // Platinum
    mixKnob_.slider().setDoubleClickReturnValue(true, 100.0f);
    addAndMakeVisible(mixKnob_);
    for (size_t i = 0; i < blockLite_.size(); ++i) {
        blockLite_[i].addItemList({"Full", "Auto", "Lite"}, 1);
        blockLite_[i].onChange = [this, i] {
            processor_.slot(circuitSlot_).setBlockLite(i == 1, blockLite_[i].getSelectedId() - 1);
            showUnits();
        };
        addChildComponent(blockLite_[i]);
    }
    addChildComponent(blockLiteCaption_);
    unitBox_.setEditableText(true);
    unitBox_.setTooltip("Which build of this device plays: Ideal is the drawing, a serial draws every part inside its tolerance. "
                        "Type a serial, or two for left / right. Calibrate sets the internal trimmers the way the service manual does, "
                        "Service moves them by hand. A Lite plays the Ideal unit.");
    unitBox_.onChange = [this] {
        processor_.finishSwap();
        auto& circuit = processor_.slot(circuitSlot_);
        auto units = circuit.units();
        const auto reroll = [] { return static_cast<std::uint64_t>(juce::Random::getSystemRandom().nextInt({1, 1000000})); };
        const int picked = unitBox_.getSelectedId();
        if (picked == 6)
            return saveUnit();
        if (picked > 100) {
            const auto& [file, saved] = savedUnits_[static_cast<size_t>(picked - 101)];
            if (!saved)
                presetStepper_.setName("Skipped " + file.getFileName() + ": not a unit file");
            else
                circuitView_.play(*saved);
            return showUnits();
        }
        if (picked == 1)
            for (auto& unit : units)
                unit.serial = 0, unit.set.clear();
        else if (picked == 2)
            units[0].serial = reroll();
        else if (picked == 3)
            units[1].serial = reroll();
        else if (picked == 4)
            return calibrate(circuitSlot_);
        else if (picked == 5) {
            showUnits();
            return showService();
        } else {
            const auto serials = juce::StringArray::fromTokens(unitBox_.getText().retainCharacters("0123456789 /"), " /", "");
            units[0].serial = static_cast<std::uint64_t>(serials[0].getLargeIntValue());
            units[1].serial = serials.size() > 1 ? static_cast<std::uint64_t>(serials[serials.size() - 1].getLargeIntValue()) : units[0].serial;
        }
        circuit.setUnits(units[0], units[1]);
        showUnits();
    };
    addChildComponent(unitBox_);
    temperature_.setRange(0., 60., 1.);
    temperature_.setIncDecButtonsMode(juce::Slider::incDecButtonsDraggable_AutoDirection);
    temperature_.setChangeNotificationOnlyOnRelease(true);
    temperature_.setTextBoxStyle(juce::Slider::TextBoxLeft, false, compactLayout ? 60 : 130, 24);
    temperature_.textFromValueFunction = [](double celsius) { return juce::String(compactLayout ? "" : "Temperature ") + juce::String(juce::roundToInt(celsius)) + juce::String::fromUTF8(" °C"); };
    temperature_.valueFromTextFunction = [](const juce::String& text) { return text.retainCharacters("0123456789.").getDoubleValue(); };
    temperature_.setTooltip("Temperature inside this device: type it or drag the buttons. Greyed out while nothing that plays responds to it.");
    temperature_.onValueChange = [this] {
        processor_.finishSwap();
        auto& circuit = processor_.slot(circuitSlot_);
        auto units = circuit.units();
        for (auto& unit : units)
            unit.temperature = temperature_.getValue();
        circuit.setUnits(units[0], units[1]);
        showUnits();
    };
    addChildComponent(temperature_);
    presetBox_.setTooltip("This device's presets");
    presetBox_.onChange = [this] {
        shownPreset_.clear();
        if (const int picked = presetBox_.getSelectedId(); picked > 0)
            return playPreset(picked - 1);
        showPreset();
        askName(*this, "Save preset", [this](const juce::String& name) {
            const auto folder = deviceFolder("Device presets");
            const bool saved = folder.createDirectory().wasOk() && folder.getChildFile(name + ".preset").replaceWithText(circuit().devicePreset().serialize());
            if (saved)
                circuit().getAPVTS().state.setProperty("device_preset", folder.getFileName() + "/user/" + name, nullptr);
            readPresets();
            presetStepper_.setName(saved ? "Saved preset " + name : "Could not save preset " + name);
        });
    };
    previousPreset_.setTooltip("Previous preset");
    nextPreset_.setTooltip("Next preset");
    previousPreset_.onClick = [this] { stepPreset(-1); };
    nextPreset_.onClick = [this] { stepPreset(1); };
    for (auto* button : {&previousPreset_, &nextPreset_})
        editor::UiLookAndFeel::setLevel(*button, editor::UiLookAndFeel::ButtonLevel::device);
    for (auto* control : std::initializer_list<juce::Component*>{&previousPreset_, &presetBox_, &nextPreset_})
        addChildComponent(control);
    if (chain::rig) {
        addAndMakeVisible(slotTrimKnob_);
        addChildComponent(slotMakeupBtn_);
        slotMakeupBtn_.setTooltip("Play this device at its level-matched loudness instead of its raw volume");
        addChildComponent(routingBtn_);
        editor::UiLookAndFeel::setLevel(routingBtn_, editor::UiLookAndFeel::ButtonLevel::device);
        routingBtn_.setClickingTogglesState(true);
        routingBtn_.setTooltip("Drag from an output to a jack to plug a cable; click a plugged jack to pull it");
        routingBtn_.onClick = [this] {
            chain_.setRouting(routingBtn_.getToggleState());
            // A phone shows the chain, where the cables are, in place of the device page.
            if (compactLayout && routingBtn_.getToggleState()) {
                detailOpen_ = false;
                resized();
            }
        };
        const auto replug = [this](int slot, int jack, std::optional<int> from) {
            processor_.finishSwap();
            const auto jacks = processor_.slot(slot).inputJacks();
            if (jack >= static_cast<int>(jacks.size()))
                return;
            processor_.plug(slot, jacks[static_cast<size_t>(jack)].name, from);
            refreshChain();
        };
        chain_.onCable = [replug](const ChainView::Cable& cable) { replug(cable.to, cable.jack, cable.from); };
        chain_.onUnplug = [replug](int slot, int jack) { replug(slot, jack, std::nullopt); };
        processor_.startCalibration(false);
        // Hidden until some device is flagged unfinished.
        addChildComponent(experimentalBtn_);
        experimentalBtn_.setVisible(!chain::experimentalDevices.empty());
        experimentalBtn_.setTooltip("Also offer devices whose model is unfinished or unverified");
        experimentalAttach_ = std::make_unique<ButtonAttachment>(processor_.getAPVTS(), "experimental_presets", experimentalBtn_);
    }
    slotTrimKnob_.slider().setDoubleClickReturnValue(true, 0.0f);
    if (chain::rig) {
        addChildComponent(ampMakeUpKnob_);
        ampMakeUpKnob_.slider().setDoubleClickReturnValue(true, 0.0f);
        ampMakeUpAttach_ = std::make_unique<SliderAttachment>(processor_.getAPVTS(), "amp_make_up", ampMakeUpKnob_.slider());
        inputRoute_.addItemList({"Input: Instrument", "Input: Studio level"}, 1);
        inputRoute_.setTooltip("Instrument takes a guitar at each circuit's own input calibration. Studio level takes -18 dBFS as +4 dBu, for re-amping and line gear.");
    } else {
        inputRoute_.addItemList({"Track", "Previous LiveWDF"}, 1);
        outputRoute_.addItemList({"Raw volume", "Level matched"}, 1);
        inputRoute_.setTooltip("Track uses the preset's input voltage scale. Previous LiveWDF receives the preceding circuit's output voltage.");
        addAndMakeVisible(inputRouteLabel_);
        addAndMakeVisible(outputRouteLabel_);
        addAndMakeVisible(outputRoute_);
        outputRouteAttach_ = std::make_unique<ComboBoxAttachment>(processor_.getAPVTS(), "match_output", outputRoute_);
        outputRoute_.onChange = [this] { updateScopeScales(); };
    }
    addAndMakeVisible(inputRoute_);
    inputRouteAttach_ = std::make_unique<ComboBoxAttachment>(processor_.getAPVTS(), "chain_input", inputRoute_);
    inputRoute_.onChange = [this] { updateScopeScales(); };
    mixAttach_ = std::make_unique<SliderAttachment>(processor_.getAPVTS(), "mix", mixKnob_.slider());

    if (compactLayout) {
        mobileControlsViewport_.setViewedComponent(&mobileControls_, false);
        mobileControlsViewport_.setScrollBarsShown(true, false);
        mobileControlsViewport_.setScrollBarThickness(10);
        mobileControlsViewport_.setScrollOnDragMode(juce::Viewport::ScrollOnDragMode::all);
        mobileControlsViewport_.setViewportIgnoreDragFlag(true);
        mixKnob_.setViewportIgnoreDragFlag(true);
        mobileControls_.addAndMakeVisible(mixKnob_);
        if (chain::rig) {
            slotTrimKnob_.setViewportIgnoreDragFlag(true);
            mobileControls_.addAndMakeVisible(slotTrimKnob_);
            ampMakeUpKnob_.setViewportIgnoreDragFlag(true);
            mobileControls_.addChildComponent(ampMakeUpKnob_);
        }
        addAndMakeVisible(mobileControlsViewport_);
        for (auto* control : {static_cast<juce::Component*>(&reloadBtn_),
                              static_cast<juce::Component*>(&loadFileBtn_),
                              static_cast<juce::Component*>(&titleLabel_)})
            control->setVisible(false);
    } else {
        switchStripViewport_.setViewedComponent(&switchStrip_, false);
        switchStripViewport_.setScrollBarsShown(true, false);
        addChildComponent(switchStripViewport_);
    }
    if (compactLayout || LiveWDFPluginProcessor::phoneSettings)
        for (auto* control : std::initializer_list<juce::Component*>{&inputRoute_, &oversamplingCombo_, &stereoBtn_, &solveQualityCombo_})
            control->setVisible(false);
    if (chain::synth)
        for (auto* control : std::initializer_list<juce::Component*>{&inputRouteLabel_, &inputRoute_, &tunerBtn_})
            control->setVisible(false);

    // The status line says what is playing, so the plugin is never a mystery.
    statusLabel_.setColour(juce::Label::textColourId, juce::Colour(0xFFEDF3F6));
    statusLabel_.setFont(editor::Fonts::bold(compactLayout ? Ui::titleFont : 15.0f));
    addAndMakeVisible(statusLabel_);

    // 8. Rebuild dynamic circuit potentiometers
    refreshCircuitView();

    // 9. Window configuration (spacious, wide layout)
    if (compactLayout) {
        setSize(380, 550);
    } else {
        constexpr int minHeight = 820;
        int height = 900;
        const auto* screen = juce::Desktop::getInstance().getDisplays().getPrimaryDisplay();
        if (processor_.wrapperType == juce::AudioProcessor::wrapperType_Standalone && screen != nullptr) {
            // The app's title bar, muted-input bar and borders. A screen too low for the smallest layout shows it scaled down.
            constexpr int around = 70;
            const float scale = juce::jmin(1.0f, screen->userBounds.getHeight() / static_cast<float>(minHeight + around));
            height = juce::jlimit(minHeight, height, static_cast<int>(screen->userBounds.getHeight()) - around);
            // Once: the app builds a new editor when it resets its state.
            if (static bool scaled = false; scale < 1.0f && !std::exchange(scaled, true))
                juce::Desktop::getInstance().setGlobalScaleFactor(juce::Desktop::getInstance().getGlobalScaleFactor() * scale);
        }
        setSize(chain::synth ? 1240 : 1080, height);
        setResizable(true, true);
        setResizeLimits(1000, minHeight, 1800, 1500);
    }

    // 10. Start UI update timer at 30 Hz
    startTimerHz(30);

    if (compactLayout) {
        moreBtn_.setButtonText(juce::String::fromUTF8("\u2022\u2022\u2022"));
        moreBtn_.setTooltip("More");
        moreBtn_.onClick = [this] {
            juce::PopupMenu menu;
            menu.addItem("Load .livewdf file...", [this] { openCircuitFileChooser(); });
            menu.addItem("Reload", circuit().canReload(), false, [this] { reloadBtn_.onClick(); });
            menu.showMenuAsync(juce::PopupMenu::Options().withTargetComponent(&moreBtn_));
        };
        addAndMakeVisible(moreBtn_);
        circuitLabel_.setFont(editor::Fonts::bold(Ui::titleFont));
        circuitLabel_.setBorderSize({});
        presetStepper_.buttonWidth = Ui::deviceButton;
    }
    settingsBtn_.setTooltip("Settings");
    settingsBtn_.onClick = [this] { showSettings(); };
    addAndMakeVisible(settingsBtn_);
    // tests/smoke/start_apps.sh opens the settings on every start, then closes them again: on Windows its close
    // request is ignored while the modal popup is up.
    if (std::getenv("LIVEWDF_OPEN_SETTINGS") != nullptr) {
        settingsBtn_.triggerClick();
        juce::Timer::callAfterDelay(5000, [] { juce::ModalComponentManager::getInstance()->cancelAllModalComponents(); });
    }
#if LIVEWDF_GP50
    // Tests open the link sheet in a given state: "<target>;<seconds> pick <slot> <model>;<seconds> send;<seconds> turn <unit> <knob> <0..1>".
    if (const char* link = std::getenv("LIVEWDF_OPEN_LINK"); link != nullptr && chain::rig) {
        const auto steps = juce::StringArray::fromTokens(link, ";", "");
        juce::Timer::callAfterDelay(1500, [this, target = steps[0]] {
            showLinkDevice();
            if (target.isNotEmpty())
                link_->connect(target);
        });
        for (int i = 1; i < steps.size(); ++i)
            juce::Timer::callAfterDelay(1500 + juce::roundToInt(steps[i].upToFirstOccurrenceOf(" ", false, false).getFloatValue() * 1000),
                                        [this, words = juce::StringArray::fromTokens(steps[i], false)] {
                if (words[1] == "pick")
                    link_->pick(words[2].getIntValue(), words[3].getIntValue());
                if (words[1] == "send")
                    link_->sendRig();
                if (words[1] == "turn")
                    if (auto* knob = processor_.slot(words[2].getIntValue()).knobParameters().getParameter(processor_.slot(words[2].getIntValue()).potParameterId(words[3].getIntValue())))
                        knob->setValueNotifyingHost(words[4].getFloatValue());
            });
    }
#endif
    if (!circuit().hasCircuit())
        showFactoryBrowser();
}

juce::String LiveWDFPluginEditor::currentCircuitDescription(const wdf::LiveWDFDocument& doc) const {
    const auto file = circuit().getCurrentCircuitFile();

    juce::String base;
    if (circuit().playsNamCapture())
        base = circuit().namName();
    else if (file.existsAsFile())
        base = file.getFileNameWithoutExtension();
    else if (doc.components.empty())
        base = "No circuit loaded";
    else
        base = doc.name.empty() ? juce::String("Restored circuit") : juce::String(doc.name);

    // **The status line answers "which circuit am I hearing, and did anything
    // about it not read cleanly".** A sheet that loads but carries a part the
    // library does not have, or no terminal part, is worth hearing about here
    // rather than nowhere.
    const auto nam = circuit().namStatus();
    return base + (nam == LiveWDFPluginProcessor::NamStatus::missing ? " (missing)" : nam == LiveWDFPluginProcessor::NamStatus::broken
        ? " (broken)" : "") + loadNoteSuffix(doc);
}

// A DSP device's name loses " (DSP)" and keeps room in its right border for the tag, so the stepper's arrows sit after it.
void LiveWDFPluginEditor::DeviceNameLabel::textWasChanged() {
    const bool dsp = editor::DevicePicture::isDsp(getText());
    if (dsp)
        setText(editor::DevicePicture::shownName(getText()), juce::dontSendNotification);
    setBorderSize({1, 5, 1, dsp ? 9 + juce::roundToInt(editor::DevicePicture::dspTagWidth(getFont())) : 5});
}

void LiveWDFPluginEditor::DeviceNameLabel::paint(juce::Graphics& g) {
    juce::Label::paint(g);
    if (getBorderSize().getRight() > 5)
        editor::DevicePicture::drawDspTag(g, static_cast<float>(getBorderSize().getLeft() + 4) + juce::jmin(
            juce::GlyphArrangement::getStringWidth(getFont(), getText()), static_cast<float>(getWidth() - getBorderSize().getLeftAndRight())),
            static_cast<float>(getHeight()) / 2.0f, getFont());
}

LiveWDFPluginEditor::~LiveWDFPluginEditor() {
    processor_.setTunerOpen(false);
    fileChooser_.reset();
    effectsPanel_.reset();
    if (factoryIrCredits_ != nullptr)
        factoryIrCredits_->dismiss();
    setLookAndFeel(nullptr);
    stopTimer();
    keyboard_.releaseAll();
    if (keyboardWindow_ != nullptr)
        keyboardWindow_->removeKeyListener(&keyboard_);
}

void LiveWDFPluginEditor::updateScopeScales() {
    constexpr auto chainVolts = static_cast<float>(wdf::LiveWDFDocument::kChainVoltsPerFullScale);
    oscilloscope_.setTerminalScales(inputRoute_.getSelectedItemIndex() == 1 ? chainVolts
                                        : static_cast<float>(schematicCanvas_.getDocument().inputVoltsPerFullScale()),
                                    chain::rig || outputRoute_.getSelectedItemIndex() == 1
                                        ? static_cast<float>(processor_.getCircuitOutputFullScaleVolts()) : chainVolts);
}

void LiveWDFPluginEditor::addImpedanceKnob(const wdf::LiveWDFDocument& doc, bool input) {
    const auto range = wdf::portImpedanceRange(doc, input);
    if (!range) return;

    const auto* name = input ? "Source impedance" : "Output load";
    const auto* parameter = input ? "source_impedance" : "load_impedance";
    auto knob = std::make_unique<VintageKnob>(input ? "SOURCE R" : "OUTPUT LOAD");
    knob->setAccentColor(juce::Colour(input ? 0xFF00E5A0 : 0xFFFFB800));
    auto& slider = knob->slider();
    slider.setName(name);
    auto attachment = std::make_unique<SliderAttachment>(processor_.slot(circuitSlot_).getAPVTS(), parameter, slider);

    const auto ohmSymbol = juce::String::charToString(0x03a9);
    const auto ohms = [ohmSymbol](double value) {
        return juce::String(editor::formatValue(value, "")) + ohmSymbol;
    };
    const juce::String description = input ? "Resistance of the source feeding this input"
                                           : "Resistance of the device connected to this output";
    slider.setDoubleClickReturnValue(true, range->defaultPosition);
    slider.setTooltip(description + ": " + ohms(range->minOhms) + " to " + ohms(range->maxOhms)
                      + ". Double-click for the preset impedance.");
    const bool open = !input && range->resistor.empty();
    slider.textFromValueFunction = [limits = *range, ohms, open](double position) {
        if (position <= 0.) return open ? juce::String("Open") : ohms(limits.wiredOhms);
        return ohms(limits.ohmsAt(position));
    };
    slider.valueFromTextFunction = [limits = *range, &slider, ohmSymbol, open](const juce::String& text) {
        if (text.trim().equalsIgnoreCase("As wired") || (open && text.trim().equalsIgnoreCase("Open")))
            return 0.;
        bool ok = false;
        auto number = text.replace(juce::String::charToString(0x2126), "").replace(ohmSymbol, "");
        const double value = editor::parseValue(number.trim().toStdString(), &ok);
        if (!ok || !std::isfinite(value) || value < 0.) return slider.getValue();
        if (!limits.resistor.empty() && value == limits.wiredOhms) return limits.defaultPosition;
        if (open && value == 0.) return slider.getValue();
        return limits.positionForOhms(value);
    };
    slider.updateText();
    knob->setViewportIgnoreDragFlag(mixKnob_.getViewportIgnoreDragFlag());
    mixKnob_.getParentComponent()->addAndMakeVisible(*knob);
    dynamicPotKnobs_.push_back(std::move(knob));
    dynamicPotAttachments_.push_back(std::move(attachment));
}

void LiveWDFPluginEditor::rebuildDynamicControls(const wdf::LiveWDFDocument& doc) {
    updateScopeScales();
    previewPadBtn_.setVisible(doc.previewPadDb > 0.);
    if (previewPadBtn_.isVisible()) {
        const auto amount = juce::String(doc.previewPadDb, 1) + " dB";
        previewPadBtn_.setTooltip("Lower circuit drive by " + amount + " and add " + amount
            + " back to the wet output. Requires Preview. Accurate export bypasses the pad.");
        previewPadBtn_.setEnabled(processor_.compiledPreviewRequested());
    }
    // Attachments first: they hold a reference to the knob's slider, so the
    // slider must outlive the attachment, not the other way round.
    dynamicPotAttachments_.clear();
    dynamicToggleAttachments_.clear();
    dynamicPotKnobs_.clear();
    dynamicSwitchButtons_.clear();
    dynamicSwitchNames_.clear();

    const bool panel = chain::synth && circuitBtn_.isVisible() && !showCircuit_
        && deviceView_.show(blockName(circuitSlot_), circuit(), doc, processor_.getAPVTS());
    if (!panel)
        deviceView_.clear();
    for (auto* shown : std::initializer_list<juce::Component*>{&deviceView_, &modViewport_, &modsLabel_})
        shown->setVisible(panel);
    auto& knobParent = compactLayout ? mobileControls_ : panel ? modStrip_ : static_cast<juce::Component&>(*this);
    auto& switchParent = compactLayout ? mobileControls_ : panel ? modStrip_ : switchStrip_;
    knobParent.addAndMakeVisible(mixKnob_);
    if (panel)
        circuitView_.setVisible(false);

    if (chain::rig) {
        const bool amp = circuitSlot_ == ChainView::amp;
        // Detach first: the new attachment sets the knob, and the old one would write that into the previous slot.
        slotTrimAttach_.reset();
        slotTrimAttach_ = std::make_unique<SliderAttachment>(processor_.slot(circuitSlot_).getAPVTS(),
                                                             amp ? "amp_input_trim" : "input_trim", slotTrimKnob_.slider());
        mixAttach_.reset();
        mixAttach_ = std::make_unique<SliderAttachment>(processor_.slot(circuitSlot_).getAPVTS(), "mix", mixKnob_.slider());
        slotMakeupAttach_.reset();
        slotMakeupBtn_.setVisible(!amp);
        ampMakeUpKnob_.setVisible(amp);
        if (!amp)
            slotMakeupAttach_ = std::make_unique<ButtonAttachment>(
                processor_.getAPVTS(), juce::String(chain::circuitSlots[static_cast<size_t>(circuitSlot_)].id) + "_makeup", slotMakeupBtn_);
    }
    cardOversamplingAttach_.reset();
    cardOversampling_.changeItemText(1, juce::String(doc.oversampling) + "x card");
    cardOversampling_.setVisible(doc.oversampling > 1);
    if (doc.oversampling > 1)
        cardOversamplingAttach_ = std::make_unique<ComboBoxAttachment>(processor_.slot(circuitSlot_).getAPVTS(), "card_oversampling", cardOversampling_);
    addImpedanceKnob(doc, true);
    // **One knob per pot group.** The processor grouped pots and rheostats by
    // their label; the group order is the parameter order (`pot_0`, ...), so a
    // ganged pair is one knob and one parameter driving both members.
    const auto potGroups = circuit().getPotGroups();
    for (size_t i = 0; i < potGroups.size() && i < static_cast<size_t>(kMaxDynamicPots); ++i) {
        const juce::String potLabel = juce::String(potGroups[i].name).toUpperCase();
        const auto unit = dspUnit(doc.name, i);
        // Two states are a switch, not a knob.
        if (unit && unit->off != nullptr) {
            auto button = std::make_unique<juce::TextButton>();
            button->setClickingTogglesState(true);
            editor::UiLookAndFeel::setLevel(*button, editor::UiLookAndFeel::ButtonLevel::device);
            button->onStateChange = [raw = button.get(), potLabel, unit = *unit] {
                raw->setButtonText(potLabel + ": " + (raw->getToggleState() ? unit.on : unit.off));
            };
            dynamicToggleAttachments_.push_back(std::make_unique<ButtonAttachment>(
                processor_.getAPVTS(), circuit().potParameterId(static_cast<int>(i)), *button));
            button->onStateChange();
            switchParent.addAndMakeVisible(*button);
            dynamicSwitchButtons_.push_back(std::move(button));
            continue;
        }

        auto knob = std::make_unique<VintageKnob>(potLabel, "");
        knob->setAccentColor(juce::Colour(0xFFFFB800)); // Warm Amber
        knob->slider().setDoubleClickReturnValue(true, 0.5f);

        auto attach = std::make_unique<SliderAttachment>(processor_.getAPVTS(), circuit().potParameterId(static_cast<int>(i)),
                                                         knob->slider());
        if (unit) {
            auto& slider = knob->slider();
            slider.textFromValueFunction = [unit = *unit](double position) {
                if (unit.off != nullptr)
                    return juce::String(position > 0.5 ? unit.on : unit.off);
                if (unit.tapered != nullptr)
                    return juce::String(unit.tapered(static_cast<float>(position)), 0) + unit.units;
                return juce::String(unit.offset + std::round(position * unit.steps) * unit.step, unit.step < 1.0f ? 1 : 0)
                       + unit.units;
            };
            slider.valueFromTextFunction = [unit = *unit](const juce::String& text) {
                if (unit.off != nullptr)
                    return text.trim().equalsIgnoreCase(unit.on) ? 1.0 : 0.0;
                if (unit.tapered != nullptr) {  // both tapers rise with the knob
                    double low = 0.0, high = 1.0;
                    for (int i = 0; i < 30; ++i)
                        (unit.tapered(static_cast<float>(0.5 * (low + high))) < text.getDoubleValue() ? low : high) = 0.5 * (low + high);
                    return low;
                }
                return juce::jlimit(0.0, 1.0, (text.getDoubleValue() - unit.offset) / (unit.step * unit.steps));
            };
            slider.updateText();
        } else if (const auto part = std::ranges::find(doc.components, potGroups[i].members.front().id, &wdf::SchematicComponent::id);
                   part != doc.components.end() && part->properties.contains("steps")) {
            auto& slider = knob->slider();
            slider.textFromValueFunction = [steps = juce::StringArray::fromTokens(juce::String(part->properties.at("steps")), "|", "")](double position) {
                return steps[juce::roundToInt(juce::jlimit(0.0, 1.0, position) * (steps.size() - 1))];
            };
            slider.updateText();
        }

        knob->setViewportIgnoreDragFlag(compactLayout);
        knobParent.addAndMakeVisible(*knob);
        knob->setVisible(!deviceView_.placesPot(static_cast<int>(i)));
        deviceView_.readAs(static_cast<int>(i), knob->slider());
        dynamicPotKnobs_.push_back(std::move(knob));
        dynamicPotAttachments_.push_back(std::move(attach));
    }

    addImpedanceKnob(doc, false);

    // **One button per switch group.** Clicking any ganged switch throws all of
    // them: the processor owns the state and writes every member's controlled
    // resistors, so the drawing, the document and the sound agree.
    const auto switchGroups = circuit().getSwitchGroups();
    const auto rotaryStem = [&](size_t g) {
        const auto words = juce::StringArray::fromTokens(juce::String(switchGroups[g].name), " ", "");
        const bool position = words.size() > 2 && circuit().getSwitchGroupThrowCount(static_cast<int>(g)) == 2
            && words[words.size() - 2].containsOnly("0123456789.") && juce::StringArray{"Hz", "kHz", "dB"}.contains(words[words.size() - 1]);
        return position ? words.joinIntoString(" ", 0, words.size() - 2) : juce::String();
    };
    for (size_t i = 0; i < switchGroups.size(); ++i) {
        const int groupIndex = static_cast<int>(i);
        const int throws = circuit().getSwitchGroupThrowCount(groupIndex);
        const auto part = std::ranges::find(doc.components, switchGroups[i].members.front().id, &wdf::SchematicComponent::id);
        // The label keys rigs and fitted Lites, so a clearer name for the player goes in `display`.
        dynamicSwitchNames_.push_back(juce::String(part != doc.components.end() && part->properties.contains("display")
            ? part->properties.at("display") : switchGroups[i].name).toUpperCase());
        const auto steps = juce::StringArray::fromTokens(
            part != doc.components.end() && part->properties.contains("steps") ? juce::String(part->properties.at("steps")) : "", "|", "");
        // A rotary still drawn as one toggle per position ("Bass 330 Hz", "Bass 180 Hz") is one selector, so it is
        // never in two positions; the toggles and their labels stay, so sessions and fitted Lites read as before.
        size_t end = i + 1;
        while (rotaryStem(i).isNotEmpty() && end < switchGroups.size() && rotaryStem(end) == rotaryStem(i))
            ++end;
        if (end > i + 1) {
            juce::StringArray positions{"Off"};
            int position = 0;
            for (size_t g = i; g < end; ++g) {
                positions.add(juce::String(switchGroups[g].name).fromFirstOccurrenceOf(rotaryStem(i) + " ", false, false));
                if (position == 0 && circuit().getSwitchGroupPosition(static_cast<int>(g)) == 1)
                    position = static_cast<int>(g - i) + 1;
            }
            auto selector = std::make_unique<SwitchSelector>(rotaryStem(i).toUpperCase(), positions, position,
                [this, groupIndex, count = static_cast<int>(end - i)](int picked) {
                    processor_.finishSwap();
                    for (int k = 0; k < count; ++k)
                        if (k + 1 != picked)
                            circuit().setSwitchGroupPosition(groupIndex + k, 0);
                    if (picked > 0)
                        circuit().setSwitchGroupPosition(groupIndex + picked - 1, 1);
                    syncSchematicLiveState();
                });
            switchParent.addAndMakeVisible(*selector);
            selector->setVisible(!deviceView_.placesSwitch(groupIndex));
            dynamicSwitchButtons_.push_back(std::move(selector));
            dynamicSwitchNames_.resize(end);
            i = end - 1;
            continue;
        }
        // Named positions that are a choice, not an on/off, are all shown at once.
        if (throws > 2 || (steps.size() == 2 && steps != juce::StringArray{"Off", "On"})) {
            juce::StringArray positions = steps;
            for (int position = steps.size(); position < throws; ++position)
                positions.add(juce::String::charToString(static_cast<juce::juce_wchar>('A' + position)));
            auto selector = std::make_unique<SwitchSelector>(dynamicSwitchNames_.back(), positions,
                circuit().getSwitchGroupPosition(groupIndex), [this, groupIndex](int position) {
                    processor_.finishSwap();
                    circuit().setSwitchGroupPosition(groupIndex, position);
                    syncSchematicLiveState();
                });
            switchParent.addAndMakeVisible(*selector);
            selector->setVisible(!deviceView_.placesSwitch(groupIndex));
            dynamicSwitchButtons_.push_back(std::move(selector));
            continue;
        }

        auto button = std::make_unique<juce::TextButton>();
        button->setClickingTogglesState(true);
        editor::UiLookAndFeel::setLevel(*button, editor::UiLookAndFeel::ButtonLevel::device);
        button->setTooltip("Throw every switch named " +
                           juce::String(switchGroups[i].name));

        auto* raw = button.get();
        button->onClick = [this, groupIndex, raw] {
            processor_.finishSwap();
            circuit().setSwitchGroupPosition(groupIndex, static_cast<int>(raw->getToggleState()));
            updateSwitchButton(groupIndex, *raw);
            // The canvas would catch up on the next timer tick; repainting it
            // now makes the throw land visually with the click.
            syncSchematicLiveState();
        };

        switchParent.addAndMakeVisible(*button);
        button->setVisible(!deviceView_.placesSwitch(groupIndex));
        updateSwitchButton(groupIndex, *button);
        dynamicSwitchButtons_.push_back(std::move(button));
    }

    resized();
}

void LiveWDFPluginEditor::updateSwitchButton(int index, juce::TextButton& button) {
    if (index < 0 || index >= static_cast<int>(dynamicSwitchNames_.size()))
        return;

    button.setButtonText(dynamicSwitchNames_[static_cast<size_t>(index)]);
    button.setToggleState(circuit().getSwitchGroupPosition(index) == 1, juce::dontSendNotification);
}

void LiveWDFPluginEditor::syncSchematicLiveState() {
    schematicCanvas_.setLiveControlState(circuit().getLivePotPositions(),
                                         circuit().getLiveSwitchPositions());
}

void LiveWDFPluginEditor::openCircuitFileChooser() {
#if JUCE_ANDROID
    // The system picker filters by MIME type. Some providers do not know
    // the .livewdf extension, so allow them to return the document as-is.
    const auto pattern = "*";
#else
    const auto pattern = "*.livewdf;*.json;*.nam";
#endif
    fileChooser_ = std::make_unique<juce::FileChooser>(
        "Select .livewdf Circuit File",
        juce::File::getSpecialLocation(juce::File::userDocumentsDirectory),
        pattern);

    const int chooserFlags = juce::FileBrowserComponent::openMode | juce::FileBrowserComponent::canSelectFiles;
    // The slot is taken now: while the dialog is open, a slot just added and still empty gives way to the amp.
    fileChooser_->launchAsync(chooserFlags, [this, slot = circuitSlot_](const juce::FileChooser& fc) {
        const auto load = [this, slot](const juce::File& file, std::function<void(bool)> then = {}) {
            if (circuitSlot_ != slot)
                selectedSlot_ = circuitSlot_ = slot;
            loadCircuitFile(file, std::move(then));
        };
#if JUCE_ANDROID
        const auto url = fc.getURLResult();
        if (url.isEmpty())
            return;
        if (url.isLocalFile()) {
            load(url.getLocalFile());
            return;
        }

        // Android's system picker can return content:// documents supplied by
        // another app. Import a bounded copy so the player can still reopen it.
        const auto document = juce::AndroidDocument::fromDocument(url);
        auto input = document.createInputStream();
        juce::MemoryOutputStream data;
        constexpr int maxBytes = 8 * 1024 * 1024;
        if (input == nullptr || data.writeFromInputStream(*input, maxBytes + 1) > maxBytes) {
            presetStepper_.setName("Could not import this circuit file");
            return;
        }
        const auto folder = juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory)
            .getChildFile("Imported circuits");
        auto name = juce::File::createLegalFileName(document.getInfo().getName());
        if (name.isEmpty())
            name = "Imported.livewdf";
        const auto file = folder.getNonexistentChildFile(folder.getChildFile(name).getFileNameWithoutExtension(),
                                                         name.endsWithIgnoreCase(".json") ? ".json" : ".livewdf");
        if (folder.createDirectory().failed() || !file.replaceWithData(data.getData(), data.getDataSize())) {
            presetStepper_.setName("Could not save the imported circuit");
            return;
        }
        load(file, [file](bool loaded) { if (!loaded) file.deleteFile(); });
#else
        const auto result = fc.getResult();
        if (result.existsAsFile())
            load(result);
#endif
    });
}

void LiveWDFPluginEditor::showRigPresets(int block) {
    auto panel = std::make_unique<RigPresetPanel>();
    panel->onChosen = [this, block](const juce::File& file) {
        if (rigPresetPage_ != nullptr) {
            detailOpen_ = false;
            closeBrowser();
        }
        if (block >= 0)
            return processor_.assignQuickRig(block, file);
        processor_.loadRig(file, [safe = juce::Component::SafePointer(this), file](bool loaded) {
            if (safe == nullptr)
                return;
            safe->refreshCircuitView();
            safe->refreshOutputSelectors();
            if (!loaded || !chain::synth)
                safe->presetStepper_.setName((loaded ? "" : "Could not load rig preset ") + file.getFileNameWithoutExtension());
        });
    };
    panel->onSave = [this, block] { saveRigPreset(block); };
    // A page where the device browser opens, not a pop-up: the factory rigs are a library to look through.
    browser_.reset();
    typeWall_.reset();
    rigPresetPage_ = std::move(panel);
    addAndMakeVisible(*rigPresetPage_);
    detailOpen_ = compactLayout;
    resized();
}

// The settings sheet holds the standalone window's audio settings; the state saves itself, so its Options menu goes.
void LiveWDFPluginEditor::parentHierarchyChanged() {
    if (auto* window = findParentComponentOfClass<juce::StandaloneFilterWindow>()) {
        for (auto* child : window->getChildren())
            if (auto* button = dynamic_cast<juce::TextButton*>(child); button != nullptr && button->getButtonText() == "Options")
                button->setVisible(false);
        auto& holder = *window->getPluginHolder();
        holder.deviceManager.removeMidiInputDeviceCallback({}, &holder.player);
        holder.deviceManager.addMidiInputDeviceCallback({}, &processor_.liveMidi);
        if (keyboardWindow_ == nullptr && (keyboard_.on = processor_.getAPVTS().getRawParameterValue("computer_keyboard")) != nullptr) {
            keyboard_.midi = &processor_.liveMidi.keys;
            window->addKeyListener(&keyboard_);
            keyboardWindow_ = window;
        }
    }
}

static constexpr const char* kBlockLiteTip =
    "What plays in Preview. Lite and Auto play a fitted copy: far less CPU, slightly less detail. Accurate plays Full.";

void LiveWDFPluginEditor::showSettings() {
    // Recalibrate CPU, the standalone's audio settings, Noise and hum, the exact output tube solve, every block's
    // Lite switch, the host's export choices, the app's USB audio settings, the standalone synth's computer keyboard, About.
    struct Sheet final : juce::Component, juce::Timer {
        explicit Sheet(LiveWDFPluginEditor& owner) : processor(owner.processor_) {
            static constexpr std::pair<const char*, const char*> exports[] = {
                {"accurate_export", "Accurate when the host renders offline"},
                {"export_4x", "4x Polyphase when the host renders offline"},
                {"report_latency", "Report oversampling delay to the host"},
                {"computer_keyboard", "Play notes on the computer keyboard"}};
            liteTitle.setText("Preview configuration", juce::dontSendNotification);
            addAndMakeVisible(liteTitle);
            // The blocks in chain order, an amp's preamp and power amp apart, under one row that sets them all.
            lite.emplace_back(-1, false);
            for (const int unit : processor.chainOrder())
                if (unit < chain::cabUnit && (chain::rig || unit == chain::ampSlot) && processor.slot(unit).hasCircuit()) {
                    if (processor.slot(unit).liteFitted() & 2)
                        lite.emplace_back(unit, true);
                    lite.emplace_back(unit, false);
                }
            for (auto& row : lite) {
                const auto name = row.slot < 0 ? juce::String("All blocks") : owner.blockName(row.slot);
                const bool amp = row.slot >= 0 && processor.slot(row.slot).liteFitted() & 2;
                row.kind.setText(amp ? name + (row.preamp ? " preamp" : " power amp") : name, juce::dontSendNotification);
                row.kind.setMinimumHorizontalScale(1.0f);
                row.choice.addItemList({"Full", "Auto", "Lite"}, 1);
                row.choice.setTooltip(row.slot >= 0 && processor.slot(row.slot).liteOnlySheet() ? LiveWDFPluginProcessor::kFullRefused : kBlockLiteTip);
                row.choice.onChange = [this, &row] {
                    for (auto& target : lite)
                        if (target.slot >= 0 && (row.slot < 0 || &target == &row) && fitted(target))
                            processor.slot(target.slot).setBlockLite(target.preamp, row.choice.getSelectedId() - 1);
                };
                list.addAndMakeVisible(row.kind);
                list.addAndMakeVisible(row.choice);
            }
            blocks.setViewedComponent(&list, false);
            blocks.setScrollBarsShown(true, false);
            addAndMakeVisible(blocks);
            for (size_t i = 0; !compactLayout && i < exportChoices.size(); ++i) {
                if (owner.processor_.getAPVTS().getParameter(exports[i].first) == nullptr)
                    continue;
                exportChoices[i].button.setButtonText(exports[i].second);
                exportChoices[i].attachment = std::make_unique<ButtonAttachment>(owner.processor_.getAPVTS(), exports[i].first,
                                                                                 exportChoices[i].button);
                addAndMakeVisible(exportChoices[i].button);
            }
            noiseHumAttachment = std::make_unique<ButtonAttachment>(owner.processor_.getAPVTS(), "noise_hum", noiseHum);
            noiseHum.setTooltip("Mains hum of amps with a drawn supply, in Accurate. Off: the supply still sags, without ripple.");
            pairSolveBtn.setToggleState(pairSolve::on(), juce::dontSendNotification);
            pairSolveBtn.setTooltip("Preview solves a push-pull output pair with separate grids exactly: closer to Accurate, hard blocks cheaper, "
                                    "typical blocks a little dearer.");
            pairSolveBtn.onClick = [this] { pairSolve::save(pairSolveBtn.getToggleState()); };
            apartBtn.setToggleState(sectionsApart::on.load(), juce::dontSendNotification);
            apartBtn.setTooltip("In Preview, run both Full sections separately to save CPU. Accurate keeps the whole circuit.");
            apartBtn.onClick = [this] { sectionsApart::save(apartBtn.getToggleState()); };
            recalibrate.onClick = [] { Calibration::start(true); };
            audio.onClick = [] { livewdf::StandaloneInput::showSettings(*juce::StandalonePluginHolder::getInstance()); };
            about.onClick = [this, safe = juce::Component::SafePointer(&owner)] {
                if (auto* box = findParentComponentOfClass<juce::CallOutBox>())
                    box->dismiss();
                if (safe != nullptr)
                    editor::AboutDialog::show(safe, editor::AboutDialog::Mode::Plugin);
            };
#if LIVEWDF_GP50
            linkDevice.onClick = [this, safe = juce::Component::SafePointer(&owner)] {
                if (auto* box = findParentComponentOfClass<juce::CallOutBox>())
                    box->dismiss();
                if (safe != nullptr)
                    safe->showLinkDevice();
            };
            if (chain::rig)
                addAndMakeVisible(linkDevice);
#endif
            for (auto* child : std::initializer_list<juce::Component*>{&recalibrate, &noiseHum, &pairSolveBtn, &apartBtn, &about, hostSettings,
                                                                     juce::StandalonePluginHolder::getInstance() ? &audio : nullptr})
                if (child != nullptr)
                    addAndMakeVisible(child);
            const int rows = 6 + audio.isVisible() + linkDevice.isVisible() + static_cast<int>(lite.size())
                           + static_cast<int>(std::ranges::count_if(exportChoices, [](const auto& c) { return c.button.isVisible(); }));
            setSize(juce::jmin(360, owner.getWidth() - 2 * Ui::gutter), juce::jmin(owner.getHeight() - 4 * Ui::globalButton,
                    rows * (Ui::gap + Ui::globalButton) + Ui::gap + (hostSettings != nullptr ? hostSettings->getHeight() + Ui::gap : 0)));
            timerCallback();
            startTimerHz(4);
        }
        void timerCallback() override {
            recalibrate.setButtonText(Calibration::running() ? "Calibrating..." : "Recalibrate CPU");
            std::set<long> values;
            for (auto& row : lite)
                if (row.slot >= 0) {
                    row.choice.setEnabled(fitted(row));
                    const auto value = fitted(row) ? processor.slot(row.slot).blockLite(row.preamp) : processor.slot(row.slot).liteOnlySheet() ? 2 : 0;
                    row.choice.setSelectedId(static_cast<int>(value) + 1, juce::dontSendNotification);
                    if (fitted(row))
                        values.insert(value);
                }
            if (values.size() == 1)
                lite.front().choice.setSelectedId(static_cast<int>(*values.begin()) + 1, juce::dontSendNotification);
            else
                lite.front().choice.setText(values.empty() ? "" : "Mixed", juce::dontSendNotification);
        }
        void resized() override {
            auto area = getLocalBounds().reduced(Ui::gap);
            const auto next = [&area] { area.removeFromTop(Ui::gap); return area.removeFromTop(Ui::globalButton); };
            recalibrate.setBounds(area.removeFromTop(Ui::globalButton));
            if (audio.isVisible())
                audio.setBounds(next());
            if (linkDevice.isVisible())
                linkDevice.setBounds(next());
            noiseHum.setBounds(next());
            pairSolveBtn.setBounds(next());
            apartBtn.setBounds(next());
            liteTitle.setBounds(next());
            about.setBounds(area.removeFromBottom(Ui::globalButton));
            area.removeFromBottom(Ui::gap);
            if (hostSettings != nullptr)
                hostSettings->setBounds(area.removeFromBottom(hostSettings->getHeight()));
            for (auto choice = exportChoices.rbegin(); choice != exportChoices.rend(); ++choice)
                if (choice->button.isVisible()) {
                    choice->button.setBounds(area.removeFromBottom(Ui::globalButton));
                    area.removeFromBottom(Ui::gap);
                }
            area.removeFromTop(Ui::gap);
            blocks.setBounds(area);
            const int height = static_cast<int>(lite.size()) * (Ui::gap + Ui::globalButton) - Ui::gap;
            list.setSize(area.getWidth() - (height > area.getHeight() ? blocks.getScrollBarThickness() : 0), height);
            for (int i = 0; auto& row : lite) {
                auto line = juce::Rectangle<int>(0, i++ * (Ui::gap + Ui::globalButton), list.getWidth(), Ui::globalButton);
                row.kind.setBounds(line.removeFromLeft(line.getWidth() / 2));
                row.choice.setBounds(line);
            }
        }
        juce::TextButton recalibrate, audio{"Audio / MIDI settings..."}, linkDevice{"Link device..."}, about{"About"};
        juce::ToggleButton noiseHum{"Noise and hum"},
            pairSolveBtn{"Exact output tube solve (experimental)"}, apartBtn{"Solve preamp and power amp apart"};
        std::unique_ptr<ButtonAttachment> noiseHumAttachment;
        juce::Label liteTitle;
        LiveWDFPluginProcessor& processor;
        struct LiteRow {
            LiteRow(int unit, bool pre) : slot(unit), preamp(pre) {}
            int slot;
            bool preamp;
            juce::Label kind;
            juce::ComboBox choice;
        };
        std::deque<LiteRow> lite;
        bool fitted(const LiteRow& row) const { return processor.slot(row.slot).liteFitted() & (row.preamp ? 4 : 1) && !processor.slot(row.slot).liteOnlySheet(); }
        juce::Viewport blocks;
        juce::Component list;
        struct ExportChoice { juce::ToggleButton button; std::unique_ptr<ButtonAttachment> attachment; };
        std::array<ExportChoice, 4> exportChoices;
    };
    juce::CallOutBox::launchAsynchronously(std::make_unique<Sheet>(*this), settingsBtn_.getBounds(), this);
}

#if LIVEWDF_GP50
void LiveWDFPluginEditor::showLinkDevice() {
    if (link_ == nullptr)
        link_ = std::make_unique<LinkDevice>(processor_, [this](int unit) { return blockName(unit); });
    juce::CallOutBox::launchAsynchronously(std::make_unique<LinkDevicePanel>(*link_), settingsBtn_.getBounds(), this);
}
#endif

void LiveWDFPluginEditor::saveRigPreset(int block) {
    askName(*this, "Save rig preset",
        [safe = juce::Component::SafePointer<LiveWDFPluginEditor>(this), block](const juce::String& name) {
            juce::MemoryBlock state;
            safe->processor_.getStateInformation(state);
            const auto xml = juce::AudioProcessor::getXmlFromBinary(state.getData(), static_cast<int>(state.getSize()));
            const auto file = RigPresetPanel::userFolder().getChildFile(name + ".rig");
            const bool saved = xml != nullptr && RigPresetPanel::userFolder().createDirectory().wasOk() && xml->writeTo(file);
            safe->presetStepper_.setName(saved ? "Saved rig preset " + name : "Could not save rig preset " + name);
            if (saved && block >= 0)
                safe->processor_.assignQuickRig(block, file);
        });
}

void LiveWDFPluginEditor::loadCircuitFile(const juce::File& file, std::function<void(bool)> then) {
    // Picking the NAM capture device asks for the capture, which loads the device with it.
    if (file.getFileNameWithoutExtension() == juce::String(std::string(chain::namCapture)))
        return chooseNamCapture([this, then, slot = circuitSlot_](const juce::File& capture) {
            selectedSlot_ = circuitSlot_ = slot;
            loadCircuitFile(capture, then);
        });
    auto& circuit = processor_.slot(circuitSlot_);
    adding_ |= circuit.hasCircuit() ? 0u : 1u << circuitSlot_;
    // Another device starts as its Ideal unit.
    processor_.changeRig([slot = circuitSlot_, file](LiveWDFPluginProcessor& rig) {
        auto& circuit = rig.slot(slot);
        return circuit.setUnits({}, {}), file.hasFileExtension("nam") ? circuit.importNamCapture(file) : circuit.loadCircuitFromFile(file);
    },
                         [safe = juce::Component::SafePointer(this), &circuit, then, slot = circuitSlot_](bool loaded) {
        if (then)
            then(loaded);
        if (safe == nullptr)
            return;
        safe->adding_ &= ~(1u << slot);
        if (!loaded) {
            // **Say why.** A file that does not load used to fail silently, which is
            // the worst way to fail: the user picked a file and nothing happened.
            // The reason is in the user's words -- which part is joined to nothing,
            // or which legacy sheet the format refuses outright -- and not the
            // engine's.
            const juce::String reason = circuit.lastError();
            safe->refreshCircuitView();
            safe->presetStepper_.setName(reason.isEmpty() ? juce::String("Could not open circuit")
                                                          : "Could not open circuit -- " + reason);
            return;
        }
        safe->processor_.shown().getAPVTS().state.removeProperty("preset", nullptr);
        safe->refreshCircuitView();
    }, &circuit, circuit.hasCircuit());
}

void LiveWDFPluginEditor::chooseNamCapture(std::function<void(const juce::File&)> chosen) {
    fileChooser_ = std::make_unique<juce::FileChooser>("Select a NAM capture",
        juce::File::getSpecialLocation(juce::File::userDocumentsDirectory), "*.nam");
    fileChooser_->launchAsync(juce::FileBrowserComponent::openMode | juce::FileBrowserComponent::canSelectFiles,
                              [chosen](const juce::FileChooser& fc) {
        // A chosen file that is gone still loads, so the player is told why nothing changed.
        if (fc.getResult() != juce::File())
            chosen(fc.getResult());
    });
}

void LiveWDFPluginEditor::calibrate(int slot) {
    auto& circuit = processor_.slot(slot);
    auto units = circuit.units();
    const auto& doc = circuit.getCurrentDocument();
    const bool same = units[0].toJson() == units[1].toJson();
    juce::MouseCursor::showWaitCursor();
    try {
        units[0] = wdf::calibrated(doc, units[0], 48000.);
        units[1] = same ? units[0] : wdf::calibrated(doc, units[1], 48000.);
    } catch (const std::exception&) {  // a unit whose DC does not settle keeps its trimmers
    }
    juce::MouseCursor::hideWaitCursor();
    circuit.setUnits(units[0], units[1]);
    showUnits();
}

void LiveWDFPluginEditor::showService() {
    struct Row {
        size_t side;
        std::string key, spec;
        juce::Label name, reading;
        juce::Slider trim{juce::Slider::LinearHorizontal, juce::Slider::TextBoxRight};
    };
    struct Panel : juce::Component {
        std::deque<Row> rows;
        juce::TextButton calibrate{"Calibrate"};
        void resized() override {
            auto area = getLocalBounds().reduced(8);
            for (auto& row : rows) {
                auto line = area.removeFromTop(28);
                row.name.setBounds(line.removeFromLeft(130));
                row.trim.setBounds(line);
                row.reading.setBounds(area.removeFromTop(row.spec.empty() ? 0 : 20).withTrimmedLeft(130));
            }
            if (calibrate.isVisible())
                calibrate.setBounds(area.removeFromTop(32).reduced(0, 4).removeFromRight(110));
        }
    };
    auto panel = std::make_unique<Panel>();
    auto* shown = panel.get();
    const int slot = circuitSlot_;
    const auto doc = circuit().getCurrentDocument();
    // The meter reading at the trimmer's test point, the one Calibrate solves for, with the procedure's target.
    const auto read = [this, slot, doc](Row& row) {
        auto unit = processor_.slot(slot).units()[row.side];
        unit.set[row.key] = row.trim.getValue();
        const auto tp = wdf::testPoint(row.spec);
        try {
            const double volts = wdf::testPointVolts(doc, unit, tp.point, 48000.);
            row.reading.setText(juce::String::fromUTF8((tp.name + ' ').c_str()) + juce::String(volts, 1) + " V, target "
                                    + juce::String::fromUTF8(tp.target.c_str()),
                                juce::dontSendNotification);
        } catch (const std::exception&) {
            row.reading.setText("no reading", juce::dontSendNotification);
        }
    };
    const bool stereo = stereoBtn_.getToggleState();
    const auto apply = [this, slot, stereo](const Row& row) {
        auto& circuit = processor_.slot(slot);
        auto now = circuit.units();
        const bool both = !stereo && now[0].toJson() == now[1].toJson();
        now[row.side].set[row.key] = row.trim.getValue();
        if (both)
            now[1] = now[0];
        circuit.setUnits(now[0], now[1]);
        showUnits();
    };
    const auto units = circuit().units();
    for (const auto& part : doc.components) {
        if (!wdf::isTrimmer(part))
            continue;
        for (size_t side = 0; side < (stereo ? 2u : 1u); ++side) {
            auto& row = panel->rows.emplace_back();
            row.side = side;
            row.key = part.id + ".pos";
            const auto label = part.properties.find("label"), spec = part.properties.find("calibrate");
            row.name.setText(juce::String(label != part.properties.end() ? label->second : part.id) + (!stereo ? "" : side == 0 ? ", left" : ", right"),
                             juce::dontSendNotification);
            row.trim.setRange(0., 1., 0.001);
            row.trim.setTextBoxStyle(juce::Slider::TextBoxRight, false, 50, 20);
            row.trim.setValue(units[side].set.contains(row.key) ? units[side].set.at(row.key) : part.values.at("pos"), juce::dontSendNotification);
            if (spec != part.properties.end()) {
                row.spec = spec->second;
                read(row);
                panel->calibrate.setVisible(true);
            }
            row.trim.onValueChange = [&row, read, apply] {
                if (!row.spec.empty())
                    read(row);
                if (!row.trim.isMouseButtonDown())
                    apply(row);
            };
            row.trim.onDragEnd = [&row, apply] { apply(row); };
            for (auto* child : std::initializer_list<juce::Component*>{&row.name, &row.trim, &row.reading})
                panel->addAndMakeVisible(child);
        }
    }
    panel->addChildComponent(panel->calibrate);
    panel->calibrate.onClick = [this, slot, shown, read] {
        calibrate(slot);
        const auto now = processor_.slot(slot).units();
        for (auto& row : shown->rows) {
            const auto& set = now[row.side].set;
            if (set.contains(row.key))
                row.trim.setValue(set.at(row.key), juce::dontSendNotification);
            if (!row.spec.empty())
                read(row);
        }
    };
    int height = 16 + (panel->calibrate.isVisible() ? 32 : 0);
    for (const auto& row : panel->rows)
        height += row.spec.empty() ? 28 : 48;
    panel->setSize(juce::jmin(440, getWidth() - 24), height);
    juce::CallOutBox::launchAsynchronously(std::move(panel), getLocalArea(&unitBox_, unitBox_.getLocalBounds()), this);
}

void LiveWDFPluginEditor::showUnits() {
    const auto units = circuit().units();
    const auto name = [](const wdf::Unit& unit) { return unit.serial == 0 ? juce::String("Ideal") : juce::String(static_cast<juce::int64>(unit.serial)); };
    const bool stereo = stereoBtn_.getToggleState(), ideal = units[0].drawn() && (!stereo || units[1].drawn());
    juce::String text = ideal ? "Ideal unit" : "Unit " + name(units[0]) + (stereo && units[0].serial != units[1].serial ? " / " + name(units[1]) : "");
    if (!units[0].set.empty() || !units[1].set.empty())
        text << ", trimmed";
    unitBox_.clear(juce::dontSendNotification);
    unitBox_.addItemList({"Ideal", "Reroll left/mono", "Reroll right", "Calibrate", "Service...", "Save unit..."}, 1);
    unitBox_.setItemEnabled(3, stereo);
    unitBox_.setItemEnabled(6, !ideal);
    if (!savedUnits_.empty())
        unitBox_.addSeparator();
    for (size_t i = 0; i < savedUnits_.size(); ++i) {
        const auto& [file, saved] = savedUnits_[i];
        unitBox_.addItem(file.getFileNameWithoutExtension(), 101 + static_cast<int>(i));
        // Quoted, so a unit named like a menu item never selects that item.
        if (!ideal && saved && (*saved)[0].toJson() == units[0].toJson() && (*saved)[1].toJson() == units[1].toJson())
            text = juce::String::fromUTF8("\u201c") + file.getFileNameWithoutExtension() + juce::String::fromUTF8("\u201d");
    }
    const auto drawn = circuit().getDocumentSnapshot();
    const int mods = std::max(CircuitView::mods(drawn, units[0]), CircuitView::mods(drawn, units[1]));
    if (mods > 0)
        text << ", " << mods << (mods == 1 ? " mod" : " mods");
    const auto [tuning, tuned] = unitLites_ = circuit().unitLites();
    const bool liteIdeal = !tuned && (circuit().liteFitted() & 1) != 0 && circuit().blockLite(false) != 0;
    if (tuning || (!ideal && liteIdeal))
        text << (tuning ? ", Lite tuning" : ", Lite Ideal");
    unitBox_.setText(text, juce::dontSendNotification);
    temperature_.setValue(units[0].temperature, juce::dontSendNotification);
    circuitView_.setUnits(units, liteIdeal);
    const auto& parts = drawn.components;
    const bool trimmable = std::ranges::any_of(parts, wdf::isTrimmer);
    unitBox_.setItemEnabled(4, std::ranges::any_of(parts, [](const auto& part) { return wdf::isTrimmer(part) && part.properties.contains("calibrate"); }));
    unitBox_.setItemEnabled(5, trimmable);
    if (const bool shown = circuit().unitsOffered() || trimmable; shown != unitBox_.isVisible()) {
        unitBox_.setVisible(shown);
        resized();
    }
}

juce::File LiveWDFPluginEditor::deviceFolder(const char* kind) const {
    const auto file = circuit().getCurrentCircuitFile();
    const auto device = file.existsAsFile() ? file.getFileNameWithoutExtension() : juce::String(circuit().getDocumentSnapshot().name);
    return RigPresetPanel::userFolder().getSiblingFile(kind).getChildFile(juce::File::createLegalFileName(device));
}

void LiveWDFPluginEditor::readSavedUnits() {
    auto files = deviceFolder("Units").findChildFiles(juce::File::findFiles, false, "*.unit");
    files.sort();
    savedUnits_.clear();
    for (const auto& file : files) {
        const auto xml = juce::parseXML(file);
        const auto unit = [&](const char* side) { return wdf::Unit::parse(xml->getStringAttribute(side).toStdString()); };
        savedUnits_.emplace_back(file, xml == nullptr ? std::nullopt : std::optional(std::array{unit("unit"), unit("unit_right")}));
    }
}

void LiveWDFPluginEditor::saveUnit() {
    showUnits();
    askName(*this, "Save unit",
        [safe = juce::Component::SafePointer<LiveWDFPluginEditor>(this), slot = circuitSlot_](const juce::String& name) {
            if (slot != safe->circuitSlot_)
                return;
            const auto folder = safe->deviceFolder("Units");
            const auto file = folder.getChildFile(name + ".unit");
            // The answer to the overwrite question may come after the slot changed device.
            const auto write = [safe, folder, file, name, slot] {
                if (safe == nullptr || slot != safe->circuitSlot_ || safe->deviceFolder("Units") != folder)
                    return;
                const auto units = safe->circuit().units();
                juce::XmlElement xml("Unit");
                xml.setAttribute("unit", juce::String(units[0].toJson()));
                xml.setAttribute("unit_right", juce::String(units[1].toJson()));
                const bool saved = folder.createDirectory().wasOk() && xml.writeTo(file);
                safe->readSavedUnits();
                safe->presetStepper_.setName(saved ? "Saved unit " + name : "Could not save unit " + name);
                safe->showUnits();
            };
            if (!file.existsAsFile())
                return write();
            juce::AlertWindow::showAsync(juce::MessageBoxOptions::makeOptionsOkCancel(juce::MessageBoxIconType::QuestionIcon, "Save unit",
                                                                                      name + " is already saved. Overwrite it?", "Overwrite", "Cancel", safe.getComponent()),
                                         [write](int overwrite) { if (overwrite == 1) write(); });
        });
}

void LiveWDFPluginEditor::readPresets() {
    const auto folder = deviceFolder("Device presets");
    const auto read = [](const juce::File& file) {
        wdf::json::Value json;
        std::string error;
        return wdf::json::Value::parse(file.loadFileAsString().toStdString(), json, error) ? json : wdf::json::Value();
    };
    const auto add = [&](const char* owner, const juce::String& name, const wdf::json::Value& preset) {
        presets_.push_back({folder.getFileName() + owner + name, preset});
        presetBox_.addItem(name.isEmpty() ? "Unnamed" : name, static_cast<int>(presets_.size()));
    };
    presets_.clear();
    presetBox_.clear(juce::dontSendNotification);
    const auto sheet = read(circuit().getCurrentCircuitFile());
    for (const auto& preset : sheet["presets"].arrVal)
        add("/", preset["name"].asString(), preset);
    presetBox_.addSeparator();
    auto files = folder.findChildFiles(juce::File::findFiles, false, "*.preset");
    files.sort();
    for (const auto& file : files)
        add("/user/", file.getFileNameWithoutExtension(), read(file));
    presetBox_.addSeparator();
    presetBox_.addItem("Save preset...", -1);
    previousPreset_.setEnabled(!presets_.empty());
    nextPreset_.setEnabled(!presets_.empty());
    shownPreset_.clear();
    showPreset();
}

// The preset recalled last, with a "*" once a control it names has moved.
void LiveWDFPluginEditor::showPreset() {
    const auto recalled = std::ranges::find(presets_, circuit().getAPVTS().state.getProperty("device_preset").toString(), &DevicePreset::key);
    deviceView_.showPreset(recalled == presets_.end() ? -1 : static_cast<int>(recalled - presets_.begin()));
    juce::String text = "Presets";
    if (recalled != presets_.end()) {
        const auto now = circuit().devicePreset();
        bool moved = false;
        for (const auto* kind : {"knobs", "switches"})
            for (const auto& [name, value] : std::as_const(recalled->preset)[kind].objVal)
                if (const auto at = now[kind].objVal.find(name); at != now[kind].objVal.end())
                    moved |= std::abs(at->second.asDouble() - value.asDouble()) > 1e-3;
        text = presetBox_.getItemText(static_cast<int>(recalled - presets_.begin())) + (moved ? " *" : "");
    }
    if (std::exchange(shownPreset_, text) != text)
        presetBox_.setText(text, juce::dontSendNotification);
}

void LiveWDFPluginEditor::playPreset(int index) {
    processor_.finishSwap();
    const auto& [key, preset] = presets_[static_cast<size_t>(index)];
    circuit().loadDevicePreset(preset);
    circuit().getAPVTS().state.setProperty("device_preset", key, nullptr);
    rebuildDynamicControls(circuit().getDocumentSnapshot());
    showPreset();
}

void LiveWDFPluginEditor::stepPreset(int by) {
    const int count = static_cast<int>(presets_.size());
    const auto recalled = std::ranges::find(presets_, circuit().getAPVTS().state.getProperty("device_preset").toString(), &DevicePreset::key);
    playPreset(recalled == presets_.end() ? (by > 0 ? 0 : count - 1) : (static_cast<int>(recalled - presets_.begin()) + by + count) % count);
}

void LiveWDFPluginEditor::layoutPresets(juce::Rectangle<int> bounds) {
    previousPreset_.setBounds(bounds.removeFromLeft(bounds.getHeight()));
    nextPreset_.setBounds(bounds.removeFromRight(bounds.getHeight()));
    presetBox_.setBounds(bounds.reduced(2, 0));
}

void LiveWDFPluginEditor::refreshCircuitView(const juce::String& suffix) {
    // A slot left empty (a rig without it, an add given up) does not show, so its page gives way to the amp's.
    if (chain::rig && circuitSlot_ != ChainView::amp && !circuit().hasCircuit() && browser_ == nullptr && !processor_.loading()) {
        if (selectedSlot_ == circuitSlot_)
            selectedSlot_ = ChainView::amp;
        circuitSlot_ = ChainView::amp;
    }
    const auto doc = circuit().getDocumentSnapshot();
    circuitView_.setDocument(doc);
    readSavedUnits();
    showUnits();
    readPresets();
    for (auto* control : std::initializer_list<juce::Component*>{&previousPreset_, &presetBox_, &nextPreset_})
        control->setVisible(circuit().hasCircuit() && !circuit().playsNamCapture());
    // The rig shows each device's picture where the plugin draws its circuit, as for a DSP device, which has none,
    // unless the player asked for the circuit.
    const bool drawable = circuit().hasCircuit() && !circuit().playsNamCapture() && !dspUnit(doc.name, 0);
    const bool circuitShown = chain::rig && showCircuit_ && drawable;
    const bool playable = chain::synth && !compactLayout && editor::DevicePicture::playableLook(blockName(circuitSlot_)).isObject();
    circuitBtn_.setVisible((chain::rig || playable) && drawable);
    temperature_.setVisible(drawable);
    circuitBtn_.setToggleState(showCircuit_, juce::dontSendNotification);
    devicePicture_ = chain::rig && !circuitShown ? blockName(circuitSlot_) : dspUnit(doc.name, 0) ? juce::String(doc.name) : juce::String();
    circuitView_.setVisible(compactLayout ? circuitShown : devicePicture_.isEmpty());
    repaint(circuitView_.getBounds());
    powerAmpSelector_.setVisible(doc.preampTap() != nullptr);
    chain_.showKeys(doc.instrument && doc.instrument->ownKeys());
    syncSchematicLiveState();
    rebuildDynamicControls(doc);
    if (chain::rig)
        circuitLabel_.setText(blockTitle(circuitSlot_), juce::dontSendNotification);
    presetStepper_.setName(currentCircuitDescription(doc) + suffix + " " + juce::String::charToString(0x25BE));
    if (chain::synth)
        rigPresetsBtn_.setButtonText(processor_.getAPVTS().state.getProperty("preset", "Presets").toString() + " " + juce::String::charToString(0x25BE));
    presetStepper_.setCurrentFile(circuit().getCurrentCircuitFile());
    refreshChain();
}

void LiveWDFPluginEditor::refreshChain() {
    // The single-circuit app has the amp slot only.
    const auto present = [](int slot) { return chain::rig || slot == chain::ampSlot; };
    ChainView::Models models, titles;
    for (int slot = 0; slot < ChainView::slotCount; ++slot) {
        titles[static_cast<size_t>(slot)] = slot < ChainView::cab && present(slot) ? blockTitle(slot) : ChainView::titles[slot];
        if (slot < ChainView::cab && present(slot))
            models[static_cast<size_t>(slot)] = blockName(slot);
    }
    for (const int unit : {ChainView::cab, ChainView::reverb})
        if (!processor_.shown().removed(unit))
            models[static_cast<size_t>(unit)] = processor_.shown().outputImpulseName(unit == ChainView::reverb);
    chain_.setModels(models, titles, selectedSlot_);
    const auto order = processor_.shown().chainOrder();
    const auto delay = std::ranges::find_if(order, [&](int unit) {
        return chain::rig && unit < chain::cabUnit && models[static_cast<size_t>(unit)].isNotEmpty() && processor_.shown().slot(unit).kind() == chain::delaySlot;
    });
    chain_.setDelay(delay != order.end() ? &processor_.shown().slot(*delay).getAPVTS() : nullptr);
    std::array<ChainView::Load, ChainView::slotCount> loads{};
    for (int slot = 0; slot < ChainView::cab; ++slot)
        if (present(slot) && processor_.shown().slot(slot).hasCircuit()) {
            const auto load = processor_.shown().slot(slot).takeLoad();
            const auto& circuit = processor_.shown().slot(slot);
            loads[static_cast<size_t>(slot)] = circuit.playsNamCapture()
                ? ChainView::Load{load.level, load.peak, load.budget, -1, namTag(circuit.namStatus())}
                : ChainView::Load{load.level, load.peak, load.budget, circuit.playingLite() | (circuit.liteFitted() & 2 ? 4 : 0), {}};
        }
    chain_.setLoads(loads);
    chain_.setAddable(std::ranges::any_of(ChainTypeWall::kinds, [&](int kind) { return models[static_cast<size_t>(kind)].isEmpty(); })
                          || std::ranges::any_of(std::array{ChainView::amp, ChainView::cab, ChainView::reverb}, [&](int unit) { return models[static_cast<size_t>(unit)].isEmpty(); })
                          ? juce::String() : "Every place holds a device: remove one to add another");
    chain_.setOrder(order);
    ChainView::Jacks jacks;
    ChainView::Sends sends;
    for (int slot = 0; chain::rig && slot < ChainView::cab; ++slot) {
        for (const auto& jack : processor_.shown().slot(slot).inputJacks())
            jacks[static_cast<size_t>(slot)].push_back({jack.name, jack.detector});
        sends[static_cast<size_t>(slot)] = processor_.shown().slot(slot).sendJack();
    }
    std::vector<ChainView::Cable> cables;
    // A loop's own cables are its order, so only the stored ones that patch over it are drawn.
    for (const auto& cable : processor_.shown().playedCables()) {
        const auto& to = jacks[static_cast<size_t>(cable.to)];
        if (const auto jack = std::ranges::find(to, cable.jack, &ChainView::Jack::name); jack != to.end())
            cables.push_back({cable.from, cable.to, static_cast<int>(jack - to.begin()), processor_.shown().cablePlays(cable, processor_.shown().chainOrder())});
    }
    chain_.setCables(jacks, sends, processor_.shown().sidechainBusEnabled(), cables);
    // The selected device's jacks: a detector's are its sidechain, any other its loop.
    const auto& selected = jacks[static_cast<size_t>(std::min<int>(circuitSlot_, ChainView::cab))];
    const bool routable = chain::rig && selectedSlot_ < ChainView::cab && selected.size() > 1;
    const auto text = std::ranges::any_of(selected, &ChainView::Jack::detector) ? "Sidechain routing" : "Loop routing";
    if (routable != routingBtn_.isVisible() || (routable && routingBtn_.getButtonText() != text)) {
        routingBtn_.setButtonText(text);
        routingBtn_.setVisible(routable);
        if (!routable && routingBtn_.getToggleState()) {
            routingBtn_.setToggleState(false, juce::dontSendNotification);
            chain_.setRouting(false);
        }
        resized();
    }
    chain_.refresh();
}

// A capture plays whatever it captured, so it is named for what it is, not for the kind that offers it.
juce::String LiveWDFPluginEditor::blockTitle(int slot) {
    auto& circuit = processor_.shown().slot(slot);
    return circuit.playsNamCapture() ? juce::String("NAM") : juce::String(ChainView::titles[circuit.kind()]);
}

juce::String LiveWDFPluginEditor::blockName(int slot) {
    auto& circuit = processor_.shown().slot(slot);
    const auto file = circuit.getCurrentCircuitFile();
    return !circuit.hasCircuit() ? juce::String()
        : circuit.playsNamCapture() ? circuit.namName()
        : file.existsAsFile() ? file.getFileNameWithoutExtension() : juce::String(circuit.getDocumentSnapshot().name);
}

void LiveWDFPluginEditor::selectSlot(int slot) {
    const bool picking = browser_ != nullptr;
    browser_.reset();
    typeWall_.reset();
    rigPresetPage_.reset();
    selectedSlot_ = slot;
    if (slot < ChainView::cab) {
        circuitSlot_ = slot;
        refreshCircuitView();
        if (picking || !circuit().hasCircuit()) {
            showFactoryBrowser();
            return;
        }
    }
    detailOpen_ = compactLayout;
    resized();
    refreshChain();
}

// Why circuit `name` cannot go in `slot` on this computer and this chain even with the amp on Light, or nothing.
juce::String LiveWDFPluginEditor::overloadedThread(int slot, const juce::String& name, std::optional<chain::Order> order) const {
    if (Calibration::factor() * chain::worstUs(slot, name.toStdString()) > chain::helperShare * processor_.blockMicros())
        return "Too heavy for this computer";
    const auto thread = processor_.overloaded(processor_.chainThreads(slot, &name, false, order));
    return thread.isEmpty() ? thread : "Would overload the " + thread + " thread";
}

void LiveWDFPluginEditor::showTypeWall(int before) {
    browser_.reset();
    rigPresetPage_.reset();
    typeWall_ = std::make_unique<ChainTypeWall>();
    // A new device takes its kind's own place while that is free, so the names a rig saves stay its kinds where they can.
    const auto place = [this](int kind) {
        const auto& kinds = ChainTypeWall::kinds;
        const auto empty = [&](int slot) { return !processor_.shown().slot(slot).hasCircuit() && !(adding_ >> slot & 1u); };
        const auto free = std::ranges::find_if(kinds, empty);
        return kind >= chain::cabUnit || empty(kind) ? kind : free != kinds.end() ? *free : -1;
    };
    // A capture goes where a drive would.
    const auto lightest = [](int kind) {
        return kind == ChainTypeWall::nam ? chain::namCapture
            : std::ranges::min_element(chain::circuitSlots[static_cast<size_t>(kind)].options, {}, &chain::Option::worstUs)->name;
    };
    std::vector<int> tiles;
    for (const int unit : {chain::ampSlot, chain::cabUnit, chain::reverbUnit})
        if (unit == chain::ampSlot ? !processor_.shown().hasCircuit() : processor_.shown().removed(unit))
            tiles.push_back(unit);
    tiles.insert(tiles.end(), ChainTypeWall::kinds.begin(), ChainTypeWall::kinds.end());
    if (LIVEWDF_NAM)
        tiles.push_back(ChainTypeWall::nam);
    std::vector<juce::String> reasons;
    for (const int kind : tiles) {
        const int slot = place(kind == ChainTypeWall::nam ? 1 : kind);
        reasons.push_back(kind >= chain::cabUnit ? juce::String() : slot < 0 ? "Every place holds a device"
            : overloadedThread(slot, juce::String(std::string(lightest(kind))), chain::moved(processor_.shown().chainOrder(), slot, before)));
    }
    typeWall_->setTiles(std::move(tiles), std::move(reasons));
    // Deferred: the wall calls this from its own click, and the device list or the capture's file chooser replaces it.
    typeWall_->onKind = [this, before, place](int kind) {
        juce::MessageManager::callAsync([safe = juce::Component::SafePointer(this), before, kind, slot = place(kind == ChainTypeWall::nam ? 1 : kind)] {
            if (safe == nullptr || slot < 0)
                return;
            // The amp comes back with an empty loop; a cab or reverb with what it played.
            if (kind >= chain::cabUnit) {
                safe->processor_.setRemoved(kind, false);
                safe->processor_.setChainOrder(chain::moved(safe->processor_.shown().chainOrder(), kind, before));
                return safe->closeBrowser();
            }
            const auto order = kind == chain::ampSlot ? chain::moved(safe->processor_.shown().chainOrder(), chain::loopEnd, before) : safe->processor_.shown().chainOrder();
            safe->processor_.setChainOrder(chain::moved(order, slot, kind == chain::ampSlot ? chain::loopEnd : before));
            safe->selectedSlot_ = safe->circuitSlot_ = slot;
            if (kind == ChainTypeWall::nam) {
                safe->loadCircuitFile(FactorySchematics::folder().getChildFile("pedals_fx").getChildFile(juce::String(std::string(chain::namCapture)) + ".livewdf"), {});
                return safe->closeBrowser();
            }
            safe->showFactoryBrowser(kind);
            safe->refreshCircuitView();
        });
    };
    addAndMakeVisible(*typeWall_);
    detailOpen_ = compactLayout;
    resized();
    refreshChain();
}

void LiveWDFPluginEditor::showFactoryBrowser(int shownKind) {
    if (const auto factory = FactorySchematics::ensureInstalled(); factory.failed()) {
        presetStepper_.setName("Factory circuits unavailable -- " + factory.getErrorMessage());
        return;
    }

    using Browser = editor::PresetLibraryPanel;
    typeWall_.reset();
    browser_ = std::make_unique<Browser>(Browser::Mode::Factory);
    if (chain::rig) {
        const auto& kind = chain::circuitSlots[static_cast<size_t>(shownKind >= 0 ? shownKind : circuit().kind())];
        browser_->favouritesKey = kind.id;
        browser_->renamed = &LiveWDFPluginProcessor::mergedCircuitName;
        browser_->accepts = [this, &kind](const juce::File& file) {
            const auto name = file.getFileNameWithoutExtension().toStdString();
            return chain::offers(kind, name) && (!chain::experimental(name)
                || processor_.getAPVTS().getRawParameterValue("experimental_presets")->load() > 0.5f);
        };
        browser_->note = [](const juce::File& file) {
            return chain::experimental(file.getFileNameWithoutExtension().toStdString()) ? juce::String(" (experimental)") : juce::String();
        };
        browser_->featured = [&kind](const juce::File& file) {
            return chain::featured(kind, file.getFileNameWithoutExtension().toStdString());
        };
        browser_->overBudget = [this, slot = circuitSlot_](const juce::File& file) {
            return overloadedThread(slot, file.getFileNameWithoutExtension()).isNotEmpty();
        };
        // The cards and the CPU strip read one plan, so a card's Full is its part of its core's bar.
        const auto plan = [this, slot = circuitSlot_](const juce::String* name) {
            return processor_.chainThreads(name != nullptr ? slot : -1, name, !processor_.liteRequested("lite_power_amp"));
        };
        browser_->cost = [plan, slot = circuitSlot_](const juce::File& file) {
            const auto name = file.getFileNameWithoutExtension();
            const auto threads = plan(&name);
            const auto& thread = *std::ranges::find_if(threads, &LiveWDFPluginProcessor::Thread::candidate);
            const auto id = name.toStdString();
            return std::array{thread.load(chain::liteUs(slot, id)), thread.load(chain::worstUs(slot, id) + chain::powerUs(id))};
        };
        browser_->hasLite = [known = std::map<juce::String, bool>()](const juce::File& file) mutable {
            const auto [found, added] = known.try_emplace(file.getFullPathName());
            if (wdf::LiveWDFDocument doc; added) {
                std::string error;
                found->second = doc.loadFromFile(file.getFullPathName().toStdString(), error) && doc.hasLite();
            }
            return found->second;
        };
        browser_->liteMode = circuit().litePlaying();
        browser_->lightOnly = [this, slot = circuitSlot_](const juce::File& file) {
            const auto name = file.getFileNameWithoutExtension();
            return slot == chain::ampSlot && processor_.overloaded(processor_.chainThreads(slot, &name, true)).isNotEmpty();
        };
        browser_->chainLoad = [plan](const juce::File* chosen) {
            editor::PresetLibraryPanel::Load load;
            const auto name = chosen != nullptr ? chosen->getFileNameWithoutExtension() : juce::String();
            for (const auto& thread : plan(chosen != nullptr ? &name : nullptr))
                load.push_back({thread.title, thread.load(thread.us), thread.load(thread.candidateUs)});
            return load;
        };
    }
    browser_->onLoadFile = [this] {
        closeBrowser();
        openCircuitFileChooser();
    };
    browser_->setFactoryFolder(FactorySchematics::folder());
    browser_->setCurrentFile(circuit().getCurrentCircuitFile());
    auto view = factoryView_;
    view.scope = Browser::Scope::All;
    view.search = {};
    browser_->setView(view);
    browser_->onDismiss = [this] { closeBrowser(); };
    browser_->onPresetChosen = [this](const juce::File& file) {
        loadCircuitFile(file, [safe = juce::Component::SafePointer(this), view = browser_->view(), order = browser_->visibleFactoryOrder()](bool loaded) {
            if (safe != nullptr && loaded) {
                safe->factoryView_ = view;
                safe->presetStepper_.setBrowseOrder(order);
            }
        });
        closeBrowser();
    };
    addAndMakeVisible(*browser_);
    if (compactLayout)
        detailOpen_ = true;
    else
        browser_->focusSearch();
    resized();
    refreshChain();
}

// The device's name opens the picker and a click outside it closes it; the chain switches the picker to the clicked block itself.
void LiveWDFPluginEditor::mouseDown(const juce::MouseEvent& event) {
    const auto* target = event.eventComponent;
    if (target == &statusLabel_ && browser_ == nullptr)
        return showFactoryBrowser();
    if (juce::Component* page = browser_ != nullptr ? static_cast<juce::Component*>(browser_.get()) : typeWall_.get(); page != nullptr && target != page && !page->isParentOf(target)
        && target != &chain_ && !chain_.isParentOf(target) && target != &backBtn_)
        backBtn_.onClick();
}

void LiveWDFPluginEditor::closeBrowser() {
    // Deferred: the browser calls this from its own click handlers.
    juce::MessageManager::callAsync([safe = juce::Component::SafePointer<LiveWDFPluginEditor>(this)] {
        if (safe == nullptr)
            return;
        safe->browser_.reset();
        safe->typeWall_.reset();
        safe->rigPresetPage_.reset();
        if (chain::synth || safe->selectedSlot_ < ChainView::cab)
            safe->selectedSlot_ = safe->circuitSlot_;
        if (!safe->circuit().hasCircuit())
            safe->refreshCircuitView();
        safe->resized();
        safe->refreshChain();
    });
}

bool LiveWDFPluginEditor::outputEnabled(bool reverb) const {
    return processor_.getAPVTS().getRawParameterValue(outputParameter(reverb))->load() > 0.0f;
}

void LiveWDFPluginEditor::setOutputEnabled(bool reverb, bool enabled) {
    if (outputEnabled(reverb) != enabled) {
        auto& parameter = *processor_.getAPVTS().getParameter(outputParameter(reverb));
        parameter.beginChangeGesture();
        parameter.setValueNotifyingHost(parameter.convertTo0to1(enabled ? (reverb ? 20.0f : 1.0f) : 0.0f));
        parameter.endChangeGesture();
    }
    refreshOutputSelectors();
}

void LiveWDFPluginEditor::refreshOutputSelectors() {
    effectsPanel_->refresh();
}

void LiveWDFPluginEditor::showOutputImpulseMenu(bool reverb, juce::Component& target) {
    enum { off = 1, suggested, imported, importWav, credits, firstFactory };
    const auto entries = processor_.factoryOutputImpulses(reverb);
    const auto current = processor_.shown().outputImpulseId(reverb);
    const auto recommendation = reverb ? juce::String{} : processor_.shown().suggestedCabinetId();
    const bool following = !reverb && processor_.shown().cabinetFollowsSuggestion();
    const bool enabled = outputEnabled(reverb);

    juce::PopupMenu menu;
    menu.setLookAndFeel(&getLookAndFeel());
    if (!reverb) {
        const auto at = std::find_if(entries.begin(), entries.end(), [&](const auto& entry) { return recommendation == entry.id; });
        menu.addItem(suggested, "Suggested - " + (at == entries.end() ? juce::String("no match for this amp") : juce::String(at->name)),
                     at != entries.end(), enabled && following);
        menu.addSeparator();
    }
    menu.addItem(off, "Off", true, !enabled);
    if (current.isEmpty())
        menu.addItem(imported, processor_.shown().outputImpulseName(reverb), true, enabled);
    menu.addSeparator();
    for (size_t i = 0; i < entries.size(); ++i) {
        const auto& entry = entries[i];
        menu.addItem(firstFactory + static_cast<int>(i), entry.name, true, enabled && !following && current == entry.id);
    }
    menu.addSeparator();
    menu.addItem(importWav, "Load WAV...");
    menu.addItem(credits, "Factory IR credits...");

    menu.showMenuAsync(juce::PopupMenu::Options().withTargetComponent(&target)
                           .withParentComponent(this).withMinimumWidth(260).withMaximumNumColumns(1),
                       [safe = juce::Component::SafePointer<LiveWDFPluginEditor>(this), reverb, entries](int choice) {
        if (safe == nullptr)
            return;
        switch (choice) {
            case 0: return;
            case off: safe->setOutputEnabled(reverb, false); return;
            case imported: safe->setOutputEnabled(reverb, true); return;
            case importWav: safe->openOutputImpulseChooser(reverb); return;
            case credits: safe->showFactoryIrCredits(); return;
            default: break;
        }
        const bool loaded = choice == suggested
            ? safe->processor_.selectSuggestedCabinet()
            : safe->processor_.selectFactoryOutputImpulse(reverb, entries[static_cast<size_t>(choice - firstFactory)].id);
        if (loaded)
            safe->setOutputEnabled(reverb, true);
        else
            juce::AlertWindow::showMessageBoxAsync(juce::MessageBoxIconType::WarningIcon,
                                                  "Impulse unavailable", "Could not load the selected factory impulse.", "OK", safe.getComponent());
    });
}

void LiveWDFPluginEditor::showFactoryIrCredits() {
    if (factoryIrCredits_ != nullptr)
        return;
    auto document = std::make_unique<juce::TextEditor>();
    document->setTitle("Factory IR credits");
    document->setMultiLine(true, true);
    document->setReadOnly(true);
    document->setCaretVisible(false);
    document->setScrollbarsShown(true);
    document->setText(processor_.factoryOutputImpulseCredits(), false);
    document->setCaretPosition(0);
    document->setSize(juce::jlimit(1, 540, getWidth() - 32), juce::jlimit(1, 440, getHeight() - 50));
    const auto bounds = getLocalArea(effectsPanel_.get(), effectsPanel_->getLocalBounds().removeFromTop(sourceRowsHeight));
    auto& popup = juce::CallOutBox::launchAsynchronously(std::move(document), bounds, this);
    popup.setDismissalMouseClicksAreAlwaysConsumed(true);
    factoryIrCredits_ = &popup;
}

void LiveWDFPluginEditor::openOutputImpulseChooser(bool reverb) {
    const juce::String kind = reverb ? "Reverb IR" : "Cab IR";
    fileChooser_ = std::make_unique<juce::FileChooser>(
        "Select " + kind, juce::File::getSpecialLocation(juce::File::userDocumentsDirectory),
        "*.wav", true, false, this);
    const int flags = juce::FileBrowserComponent::openMode | juce::FileBrowserComponent::canSelectFiles;
    fileChooser_->launchAsync(flags, [safe = juce::Component::SafePointer<LiveWDFPluginEditor>(this),
                                     reverb, kind](const juce::FileChooser& chooser) {
        if (safe == nullptr)
            return;
        const auto url = chooser.getURLResult();
        if (url.isEmpty())
            return;
        if (loadImpulseFromUrl(safe->processor_, reverb, url))
            safe->setOutputEnabled(reverb, true);
        else if (safe->isShowing())
            juce::AlertWindow::showMessageBoxAsync(juce::MessageBoxIconType::WarningIcon,
                                                  "Invalid WAV", kind + " needs a readable mono or stereo WAV.", "OK", safe.getComponent());
    });
}

// -----------------------------------------------------------------------------
// File Drag and Drop
// -----------------------------------------------------------------------------
bool LiveWDFPluginEditor::isInterestedInFileDrag(const juce::StringArray& files) {
    for (const auto& file : files) {
        if (file.endsWithIgnoreCase(".livewdf") || file.endsWithIgnoreCase(".json"))
            return true;
    }
    return false;
}

void LiveWDFPluginEditor::fileDragEnter(const juce::StringArray& files, int x, int y) {
    juce::ignoreUnused(files, x, y);
    isDraggingFile_ = true;
    repaint();
}

void LiveWDFPluginEditor::fileDragExit(const juce::StringArray& files) {
    juce::ignoreUnused(files);
    isDraggingFile_ = false;
    repaint();
}

void LiveWDFPluginEditor::filesDropped(const juce::StringArray& files, int x, int y) {
    juce::ignoreUnused(x, y);
    isDraggingFile_ = false;
    for (const auto& file : files) {
        if (file.endsWithIgnoreCase(".livewdf") || file.endsWithIgnoreCase(".json")) {
            loadCircuitFile(juce::File(file));
            break;
        }
    }
    repaint();
}

// -----------------------------------------------------------------------------
// Timer Callback (Periodic UI Refresh)
// -----------------------------------------------------------------------------
void LiveWDFPluginEditor::timerCallback() {
    if (chain::rig && !wasShown_ && (wasShown_ = isShowing()))
        processor_.startCalibration(true);
    if (!keyboard_.enabled())
        keyboard_.releaseAll();
    if (processor_.loading())
        return;
    refreshOutputSelectors();
    for (int i = 0; i < LiveWDFPluginProcessor::kQuickRigs; ++i) {
        const auto name = processor_.quickRigFile(i).getFileNameWithoutExtension();
        quickRigBtns_[static_cast<size_t>(i)].setButtonText(name.isEmpty() ? "+ Rig " + juce::String(i + 1) : name);
        quickRigBtns_[static_cast<size_t>(i)].setToggleState(processor_.activeQuickRig() == i, juce::dontSendNotification);
    }
    refreshChain();
    if (circuit().unitLites() != unitLites_)
        showUnits();
    temperature_.setEnabled(circuit().temperatureHeard());
    showPreset();
    const auto revision = processor_.getRestoredDocumentRevision();
    // A quick switch shows the stand-in's rig from the click on, and this chain's again once it has loaded it.
    if (const auto* shown = &processor_.shown(); revision != restoredDocumentRevision_ || shown != std::exchange(shown_, shown)) {
        restoredDocumentRevision_ = revision;
        refreshCircuitView();
    }
    // Follow the host's rate. The editor can open before prepareToPlay and a
    // host can change the device rate while it stays open, so reading this once
    // in the constructor is not enough: the scope's timebase is in samples.
    oscilloscope_.setSampleRate(processor_.getHostSampleRate());
    tuner_.setSampleRate(processor_.getHostSampleRate());
    if (const bool refused = processor_.slot(circuitSlot_).fullRefused(); std::exchange(fullRefused_, refused) != refused) {
        refreshCircuitView();
        if (refused)
            presetStepper_.setName(LiveWDFPluginProcessor::kFullRefused);
    }
    for (size_t i = 0; i < blockLite_.size(); ++i) {
        auto& circuit = processor_.slot(circuitSlot_);
        const bool amp = circuit.liteFitted() & 2, fitted = circuit.liteFitted() & (i == 1 ? 4 : 1) && !circuit.liteOnlySheet();
        for (size_t choice = 0; choice < 3; ++choice)
            blockLite_[i].changeItemText(static_cast<int>(choice) + 1, (amp ? i == 1 ? "Preamp " : "Power amp " : "") + juce::String(std::array{"Full", "Auto", "Lite"}[choice]));
        blockLite_[i].setEnabled(fitted);
        blockLite_[i].setTooltip(circuit.liteOnlySheet() ? LiveWDFPluginProcessor::kFullRefused : kBlockLiteTip);
        blockLite_[i].setSelectedId(fitted ? static_cast<int>(circuit.blockLite(i == 1)) + 1 : circuit.liteOnlySheet() ? 3 : 1, juce::dontSendNotification);
        if (const bool shown = circuit.hasCircuit() && !circuit.playsNamCapture() && (i == 0 || amp); shown != blockLite_[i].isVisible()) {
            blockLite_[i].setVisible(shown);
            blockLiteCaption_.setVisible(blockLite_[0].isVisible());
            resized();
        }
    }
    // Late blocks in over 15 % of the last two seconds outside Preview; the warning holds ten seconds so it does not blink.
    const auto now = juce::Time::getMillisecondCounter();
    int late = 0;
    for (const auto& thread : processor_.cpuMeter().thread)
        late += thread.misses.load(std::memory_order_relaxed);
    lateHistory_.emplace_back(now, late);
    while (now - lateHistory_.front().first > 2000)
        lateHistory_.pop_front();
    const bool preview = processor_.compiledPreviewRequested();
    const double blocks = (now - lateHistory_.front().first) * 1e-3 * processor_.getHostSampleRate() / juce::jmax(1, processor_.getBlockSize());
    if (!preview && !processor_.isNonRealtime() && blocks > 0 && late - lateHistory_.front().second > .15 * blocks)
        heavyUntil_ = now + 10000;
    tooHeavy_.setVisible(!compactLayout && !preview && now < heavyUntil_);
    if (slotMakeupAttach_) {
        // The last device is already level matched: shown on, nothing to switch.
        const bool matched = circuit().endsLevelMatched();
        slotMakeupBtn_.setVisible(circuit().makeupOffered());
        slotMakeupBtn_.setEnabled(!matched);
        const auto id = juce::String(chain::circuitSlots[static_cast<size_t>(circuitSlot_)].id) + "_makeup";
        slotMakeupBtn_.setToggleState(matched || *processor_.getAPVTS().getRawParameterValue(id) > 0.5f, juce::dontSendNotification);
    }
    if (!chain::rig) {
        // Show the processor's effective output mode without writing the stored choice.
        const bool speakerLevel = processor_.outputAtSpeakerLevel();
        outputRoute_.setEnabled(!speakerLevel);
        outputRoute_.setSelectedItemIndex(speakerLevel || processor_.getAPVTS().getParameter("match_output")->getValue() > 0.5f,
                                          juce::dontSendNotification);
        outputRoute_.setTooltip(speakerLevel
            ? "The power amp drives a speaker, so the output is always level matched. Choose Preamp to send to the next LiveWDF."
            : "Raw volume sends the circuit's output voltage, for chaining into the next LiveWDF. Level matched applies the preset's fixed listening gain.");
    }
    updateScopeScales();
    previewPadBtn_.setEnabled(processor_.compiledPreviewRequested());

    if (circuitView_.isShowing()) {
        // 1. Pass live probe voltages to the shared editor canvas
        schematicCanvas_.setNodeVoltages(circuit().getLiveProbeVoltages());

        // 2. Pass live audio signal activity for glowing signal flow pulses
        schematicCanvas_.setSignalActivity(circuit().getLiveSignalActivity());

        // 3. The knobs and switches are APVTS parameters, not edits to the loaded
        //    document. Overlay them on the canvas so the drawing follows the sound.
        syncSchematicLiveState();
    }
    if (deviceView_.isShowing())
        deviceView_.refresh();
    if (!compactLayout && !grMeterBounds_.isEmpty())
        repaint(grMeterBounds_);

    // 4. The Reload button follows whether there is a file to reload. A circuit
    //    restored from host state has none, so the button is dead -- and says
    //    why in its tooltip, rather than being a grey rectangle with no
    //    explanation.
    const bool locate = circuit().namStatus() >= LiveWDFPluginProcessor::NamStatus::missing, canReload = locate || circuit().canReload();
    presetStepper_.setCurrentFile(circuit().getCurrentCircuitFile());
    if (reloadBtn_.isEnabled() != canReload)
        reloadBtn_.setEnabled(canReload);
    reloadBtn_.setButtonText(locate ? "Locate" : "Reload");

    reloadBtn_.setTooltip(canReload
                              ? "Re-read " + circuit().getCurrentCircuitFile().getFileName() +
                                    " from disk -- use this after saving in the editor"
                              : "No file loaded: load a .livewdf circuit to begin");
}

// -----------------------------------------------------------------------------
// Layout & Painting
// -----------------------------------------------------------------------------
void LiveWDFPluginEditor::paint(juce::Graphics& g) {
    // Technical dark chassis background for outer frame and knob panels
    g.setColour(juce::Colour(0xFF0F1216));
    g.fillAll();
    if (compactLayout)
        return;

    // Toolbar background
    auto bounds = getLocalBounds();
    g.setColour(juce::Colour(0xFF12151A));
    g.fillRect(bounds.removeFromTop(chainBottom_ + sourceRowsHeight));

    // Divider line below top bar
    g.setColour(juce::Colour(0xFF262E3B));
    g.drawHorizontalLine(chainBottom_ + sourceRowsHeight, 0.0f, static_cast<float>(getWidth()));

    // Divider lines around control strip
    const int knobStripY = controlStripBounds_.getY();
    g.setColour(juce::Colour(0xFF14171C));
    g.fillRect(controlStripBounds_);
    g.setColour(juce::Colour(0xFF262E3B));
    g.drawHorizontalLine(knobStripY, 0.0f, static_cast<float>(getWidth()));
    g.drawHorizontalLine(controlStripBounds_.getBottom(), 0.0f, static_cast<float>(getWidth()));

    // Switch strip sits above the knobs, and only exists when the circuit has
    // an SPDT to throw.
    if (switchStripViewport_.isVisible()) {
        const int switchStripHeight = 36 * switchStripRows_;
        const int switchStripY = knobStripY - switchStripHeight;
        g.setColour(juce::Colour(0xFF101318));
        g.fillRect(0, switchStripY, getWidth(), switchStripHeight);
        g.setColour(juce::Colour(0xFF262E3B));
        g.drawHorizontalLine(switchStripY, 0.0f, static_cast<float>(getWidth()));
    }

    if (!grMeterBounds_.isEmpty()) {
        constexpr float rangeDb = 20.f;
        auto area = grMeterBounds_;
        g.setFont(editor::Fonts::monoSemiBold(12.5f));
        g.setColour(juce::Colour(0xFFF8FAFC));
        g.drawText("GR", area.removeFromTop(16), juce::Justification::centred);
        const float reduction = juce::jlimit(0.f, rangeDb, -circuit().getGainReductionDb());
        g.drawText(juce::String(reduction, 1), area.removeFromBottom(16), juce::Justification::centred);
        auto bar = area.removeFromLeft(14).reduced(0, 4).toFloat();
        g.setColour(juce::Colour(0xFF0C0E13));
        g.fillRoundedRectangle(bar, 2.f);
        g.setColour(juce::Colour(0xFFFFB800));
        g.fillRect(bar.withHeight(bar.getHeight() * reduction / rangeDb).reduced(2.f, 0.f));
        const float now = juce::jlimit(0.f, rangeDb, -circuit().getInstantGainReductionDb());
        g.setColour(juce::Colour(0xFFFFFFFF));
        g.fillRect(bar.getX() + 2.f, bar.getY() + bar.getHeight() * now / rangeDb - 1.f, bar.getWidth() - 4.f, 2.f);
        g.setColour(juce::Colour(0xFF262E3B));
        g.drawRoundedRectangle(bar, 2.f, 1.f);
        g.setFont(editor::Fonts::monoSemiBold(10.f));
        g.setColour(juce::Colour(0xFF94A3B8));
        const auto scale = area.toFloat().withTrimmedLeft(3.f);
        for (int db = 0; db <= static_cast<int>(rangeDb); db += 5)
            g.drawText(juce::String(db), scale.withY(bar.getY() + bar.getHeight() * db / rangeDb - 6.f).withHeight(12.f),
                       juce::Justification::centredLeft);
    }

    if (devicePicture_.isNotEmpty()) {
        const auto area = circuitView_.getBounds().toFloat().reduced(8.0f);
        editor::DevicePicture::draw(g, area.withSizeKeepingCentre(juce::jmin(area.getWidth(), area.getHeight() * 1.8f), area.getHeight()), devicePicture_,
                                  processor_.shown().slot(circuitSlot_).kind() == chain::ampSlot);
    }

    // File Drag & Drop visual indicator
    if (isDraggingFile_) {
        g.setColour(juce::Colour(0xD00F1216));
        g.fillAll();
        g.setColour(juce::Colour(0xFFFFB800));
        g.drawRect(getLocalBounds(), 3);

        g.setFont(editor::Fonts::bold(20.0f));
        g.drawText("DROP .LIVEWDF CIRCUIT FILE TO LOAD", getLocalBounds(), juce::Justification::centred);
    }
}

void LiveWDFPluginEditor::layoutSourceSelectors(juce::Rectangle<int> bounds) {
    bounds.reduce(0, 4);
    const auto row = [&](juce::Label& label) {
        auto area = bounds.removeFromTop(sourceRowHeight).reduced(0, 2);
        label.setBounds(area.removeFromLeft(72));
        return area;
    };
    auto circuit = row(circuitLabel_);
    if (powerAmpSelector_.isVisible())
        powerAmpSelector_.setBounds(circuit.removeFromRight(112).reduced(4, 2));
    if (presetBox_.isVisible())
        layoutPresets(circuit.removeFromRight(230).reduced(4, 2));
    presetStepper_.setBounds(circuit.reduced(5, 0));
}

void LiveWDFPluginEditor::resized() {
    if (compactLayout) {
        resizedMobile();
        tuner_.toFront(false);
        return;
    }
    auto bounds = getLocalBounds();

    // 1. Top Bar (height 52px)
    auto topBar = bounds.removeFromTop(52);
    settingsBtn_.setBounds(topBar.removeFromRight(50).reduced(6, 10));
    cpuMeter_.setBounds(topBar.removeFromRight(CpuMeterView::width).reduced(0, 10));
    oversamplingCombo_.setBounds(topBar.removeFromRight(132).reduced(6, 10));
    solveQualityCombo_.setBounds(topBar.removeFromRight(120).reduced(6, 10));
    tooHeavy_.setBounds(solveQualityCombo_.getBounds().expanded(4, 0).withY(solveQualityCombo_.getBottom()).withHeight(10));
    stereoBtn_.setBounds(topBar.removeFromRight(136).reduced(6, 10));
    titleLabel_.setBounds(16, 16, juce::jmin(240, juce::jmax(0, topBar.getWidth() - 22)), 20);
    chain_.knobsRightInset = chain::rig ? (experimentalBtn_.isVisible() ? 210 : 16) : 0;
    chain_.setBounds(bounds.removeFromTop(ChainView::heightFor(bounds.getWidth())));
    chainBottom_ = chain_.getBottom();
    auto chainEnds = chain_.getBounds().removeFromTop(ChainView::stripHeight).reduced(16, 12);
    auto chainIn = chainEnds.removeFromLeft(chain::synth ? 0 : 170), chainOut = chainEnds.removeFromRight(190);
    auto quickRigs = chainEnds.withRight(chain_.getX() + chain_.knobsLeft() - 8);
    quickRigs = quickRigs.withSizeKeepingCentre(juce::jmin(quickRigs.getWidth(), 4 * 120), 36);
    for (auto& block : quickRigBtns_)
        block.setBounds(quickRigs.removeFromLeft(quickRigs.getWidth() / static_cast<int>(&quickRigBtns_.back() - &block + 1)).reduced(4, 0));
    experimentalBtn_.setBounds(chainOut.removeFromTop(26));
    if (!chain::rig) {
        inputRouteLabel_.setBounds(chainIn.removeFromTop(24));
        outputRouteLabel_.setBounds(chainOut.removeFromTop(24));
        outputRoute_.setBounds(chainOut.removeFromTop(28));
    }
    if (chain::rig)
        chainIn = chainIn.withSizeKeepingCentre(chainIn.getWidth(), 64);
    inputRoute_.setBounds(chainIn.removeFromTop(26));
    tunerBtn_.setBounds(chainIn.removeFromTop(38).withTrimmedTop(6));
    tuner_.setBounds(getLocalBounds().withTop(chain_.getY() + ChainView::stripHeight));
    for (auto* end : std::initializer_list<juce::Component*>{&inputRouteLabel_, &inputRoute_, &outputRouteLabel_, &outputRoute_,
                                                             &tunerBtn_, &experimentalBtn_})
        end->toFront(false);
    for (auto& block : quickRigBtns_)
        block.toFront(false);
    if (chain::synth) {
        rigPresetsBtn_.setBounds(quickRigBtns_.front().getBounds().getUnion(quickRigBtns_[1].getBounds()));
        rigPresetsBtn_.toFront(false);
    }
    auto sources = bounds.removeFromTop(sourceRowsHeight).reduced(12, 0);
    auto files = sources.removeFromRight(206).reduced(0, 6);
    reloadBtn_.setBounds(files.removeFromLeft(78).reduced(4, 0));
    loadFileBtn_.setBounds(files.reduced(4, 0));
    layoutSourceSelectors(sources);

    // Keep the schematic visible when the host gives the selectors a short window.
    const bool panel = deviceView_.isVisible();
    auto bottomScope = bounds.removeFromBottom(chain::rig || panel ? 0 : juce::jlimit(76, 150, (getHeight() - 600) / 2));
    oscilloscope_.setBounds(bottomScope.reduced(4));

    constexpr int fixedKnobWidth = 92;
    const int meterWidth = circuit().showsGainReduction() ? 56 : 0;
    const int count = static_cast<int>(dynamicPotKnobs_.size());
    const int centreWidth = bounds.getWidth() - 24 - ((chain::rig ? 2 : 1) + ampMakeUpKnob_.isVisible()) * fixedKnobWidth - meterWidth;
    const int maxPerRow = std::max(1, centreWidth / kMinDynamicKnobWidth);
    const int rows = panel ? 1 : std::max(1, (count + maxPerRow - 1) / maxPerRow);
    controlStripBounds_ = bounds.removeFromBottom(140 + (rows - 1) * 76);
    auto knobStrip = controlStripBounds_.reduced(12, 4);
    auto routes = knobStrip.removeFromBottom(28).reduced(0, 2);
    previewPadBtn_.setBounds(routes.removeFromLeft(previewPadBtn_.isVisible() ? 112 : 0).reduced(5, 0));
    slotMakeupBtn_.setBounds(routes.removeFromLeft(slotMakeupAttach_ ? 112 : 0).reduced(5, 0));
    routingBtn_.setBounds(routes.removeFromLeft(routingBtn_.isVisible() ? 140 : 0).reduced(5, 0));
    if (cardOversampling_.isVisible())
        cardOversampling_.setBounds(routes.removeFromRight(110).reduced(5, 0));
    for (auto& choice : blockLite_)
        choice.setBounds(routes.removeFromRight(choice.isVisible() ? 140 : 0).reduced(5, 0));
    blockLiteCaption_.setBounds(routes.removeFromRight(80));
    temperature_.setBounds(routes.removeFromRight(210).reduced(5, 0));
    unitBox_.setBounds(routes.removeFromRight(170).reduced(5, 0));
    circuitBtn_.setBounds(routes.removeFromRight(90).reduced(5, 0));

    if (chain::rig)
        slotTrimKnob_.setBounds(knobStrip.removeFromLeft(fixedKnobWidth));
    if (panel) {
        modsLabel_.setBounds(knobStrip.removeFromLeft(56));
        modViewport_.setBounds(knobStrip);
        const int height = knobStrip.getHeight() - modViewport_.getScrollBarThickness();
        int x = 0;
        for (auto* card : modStrip_.getChildren())
            if (card->isVisible()) {
                const auto* selector = dynamic_cast<const SwitchSelector*>(card);
                const auto* button = dynamic_cast<const juce::Button*>(card);
                const int width = selector != nullptr ? selector->preferredWidth() + 4
                    : button != nullptr ? switchTextWidth(button->getButtonText()) + 2 * Ui::gutter : fixedKnobWidth;
                card->setBounds(juce::Rectangle<int>(x, 0, width, height).reduced(2, selector != nullptr || button != nullptr ? (height - 32) / 2 : 0));
                x += width;
            }
        modStrip_.setSize(x, height);
    } else {
        mixKnob_.setBounds(knobStrip.removeFromRight(fixedKnobWidth));
    }
    if (ampMakeUpKnob_.isVisible())
        ampMakeUpKnob_.setBounds(knobStrip.removeFromRight(fixedKnobWidth));
    grMeterBounds_ = knobStrip.removeFromRight(meterWidth).reduced(meterWidth > 0 ? 6 : 0, 4);

    if (!panel && !dynamicPotKnobs_.empty()) {
        const int available = knobStrip.getWidth();
        const int perRow = (count + rows - 1) / rows;
        const int rowHeight = knobStrip.getHeight() / rows;
        int next = 0;
        for (int row = 0; row < rows && next < count; ++row) {
            const int inRow = std::min(perRow, count - next);
            const int potWidth = juce::jmin(92, available / inRow);
            auto slot = knobStrip.removeFromTop(rowHeight);
            if (rows > 1)
                slot.reduce(0, 1);
            for (int k = 0; k < inRow; ++k)
                dynamicPotKnobs_[static_cast<size_t>(next + k)]->setBounds(
                    slot.removeFromLeft(potWidth).reduced(2, 0));
            next += inRow;
        }
    }

    // 4. Dynamic Switch Strip, directly above the knobs.
    if (!panel && !dynamicSwitchButtons_.empty()) {
        // Every position stays on show: the strip wraps into rows, scrolls past three of them, and only a selector
        // wider than a whole row becomes a dropdown.
        const int available = bounds.getWidth() - 24 - switchStripViewport_.getScrollBarThickness();
        const int share = juce::jmin(160, available / static_cast<int>(dynamicSwitchButtons_.size()));
        std::vector<int> widths, rowOf, rowWidths{0};
        for (const auto& control : dynamicSwitchButtons_) {
            const auto* selector = dynamic_cast<const SwitchSelector*>(control.get());
            const int width = selector == nullptr
                ? juce::jmin(available, juce::jmax(share, switchTextWidth(static_cast<const juce::Button&>(*control).getButtonText()) + 2 * Ui::gutter))
                : selector->preferredWidth() <= available ? selector->preferredWidth()
                : juce::jmin(selector->dropdownWidth(), available);
            if (rowWidths.back() > 0 && rowWidths.back() + width > available)
                rowWidths.push_back(0);
            rowWidths.back() += width;
            widths.push_back(width);
            rowOf.push_back(static_cast<int>(rowWidths.size()) - 1);
        }
        switchStripRows_ = juce::jmin(3, static_cast<int>(rowWidths.size()));
        switchStripViewport_.setBounds(bounds.removeFromBottom(36 * switchStripRows_).reduced(12, 0));
        switchStrip_.setSize(available, 36 * static_cast<int>(rowWidths.size()));
        std::vector<int> x;
        for (const int rowWidth : rowWidths)
            x.push_back((available - rowWidth) / 2);
        for (size_t i = 0; i < widths.size(); ++i) {
            const auto row = static_cast<size_t>(rowOf[i]);
            dynamicSwitchButtons_[i]->setBounds(juce::Rectangle<int>(x[row], 36 * rowOf[i], widths[i], 36).reduced(0, 2));
            x[row] += widths[i];
        }
    }
    switchStripViewport_.setVisible(!compactLayout && !panel && !dynamicSwitchButtons_.empty());

    // 5. Central schematic (shared editor canvas, remaining space)
    circuitView_.setBounds(bounds.reduced(4));
    deviceView_.setBounds(bounds.reduced(4));
    layoutChainPanel(getLocalBounds().withTop(chainBottom_));
    tuner_.toFront(false);
}

// A tuning fork before the name, so the toggle reads as the tuner at a glance.
void LiveWDFPluginEditor::TunerButton::paintButton(juce::Graphics& g, bool over, bool down) {
    const bool on = getToggleState();
    getLookAndFeel().drawButtonBackground(g, *this, findColour(on ? buttonOnColourId : buttonColourId), over, down);
    const auto font = getLookAndFeel().getTextButtonFont(*this, getHeight());
    const float height = static_cast<float>(getHeight()), forkHeight = height * .55f, forkWidth = forkHeight * .6f;
    auto area = getLocalBounds().toFloat().withSizeKeepingCentre(
        forkWidth + 7.f + juce::GlyphArrangement::getStringWidth(font, getButtonText()), height);
    const auto fork = area.removeFromLeft(forkWidth).withSizeKeepingCentre(forkWidth, forkHeight);
    const float base = fork.getCentreY(), radius = forkWidth * .5f, pi = juce::MathConstants<float>::pi;
    juce::Path path;
    path.startNewSubPath(fork.getX(), fork.getY());
    path.addCentredArc(fork.getCentreX(), base, radius, radius, 0.f, 1.5f * pi, .5f * pi);
    path.lineTo(fork.getRight(), fork.getY());
    path.startNewSubPath(fork.getCentreX(), base + radius);
    path.lineTo(fork.getCentreX(), fork.getBottom());
    g.setColour(on ? findColour(textColourOnId) : over ? juce::Colours::white : findColour(textColourOffId));
    g.strokePath(path, juce::PathStrokeType(1.8f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
    g.setFont(font);
    g.drawText(getButtonText(), area.withTrimmedLeft(7.f), juce::Justification::centredLeft);
}

void LiveWDFPluginEditor::layoutChainPanel(juce::Rectangle<int> bounds) {
    const bool page = browser_ != nullptr || typeWall_ != nullptr || rigPresetPage_ != nullptr;
    effectsPanel_->setVisible(selectedSlot_ >= ChainView::cab || page);
    // The cab and reverb pages leave the scope showing, as a circuit's does.
    effectsPanel_->setBounds(page || compactLayout ? bounds : bounds.withBottom(oscilloscope_.getY() - 4));
    effectsPanel_->toFront(false);
    effectsPanel_->show(page ? -1 : selectedSlot_);
    if (!compactLayout) {
        const bool output = chain::synth && !page && effectsPanel_->isVisible();
        backBtn_.setVisible(page || output);
        if (page || output) {
            backBtn_.setBounds(output ? bounds.withHeight(sourceRowsHeight).withTrimmedRight(64).removeFromRight(80).reduced(0, 6)
                                      : bounds.withHeight(52).removeFromRight(100).reduced(10, 10));
            backBtn_.toFront(false);
        }
    }
    for (auto* shown : std::initializer_list<juce::Component*>{browser_.get(), typeWall_.get(), rigPresetPage_.get()})
        if (shown != nullptr) {
            shown->setBounds(compactLayout ? bounds : bounds.withTrimmedTop(52).reduced(8, 0));
            shown->toFront(false);
        }
}

void LiveWDFPluginEditor::resizedMobile() {
    auto bounds = getLocalBounds().reduced(Ui::gutter);
    // In landscape the header shares the chain's strip row, the global knobs at its right, so the chain keeps the
    // height for its two rows.
    const bool wide = bounds.getWidth() > bounds.getHeight();
    chain_.setSlimStrip(wide);
    auto header = wide ? bounds.withHeight(chain_.topStrip()).withTrimmedRight(chain_.slimKnobsWidth() + Ui::gap)
                       : bounds.removeFromTop(Ui::globalButton);
    header = header.withSizeKeepingCentre(header.getWidth(), Ui::globalButton);
    if (!wide)
        bounds.removeFromTop(Ui::gap);
    const auto below = wide ? bounds.withTrimmedTop(chain_.topStrip() + Ui::gap) : bounds;
    backBtn_.setVisible(detailOpen_);
    rigPresetsBtn_.setVisible((chain::rig || chain::synth) && !detailOpen_);
    // Header buttons: one height, one width for the words, ••• square, gap apart; the CPU meter takes the rest.
    constexpr int wordButton = 88;
    (detailOpen_ ? backBtn_ : static_cast<juce::Component&>(rigPresetsBtn_)).setBounds(header.removeFromLeft(wordButton));
    settingsBtn_.setBounds(header.removeFromRight(Ui::globalButton));
    header.removeFromRight(Ui::gap);
    tunerBtn_.setBounds(header.removeFromRight(wordButton));
    cpuMeter_.setBounds(header.reduced(Ui::gap, 0));
    tuner_.setBounds(below);
    const auto raiseHeader = [this] {
        for (auto* control : std::initializer_list<juce::Component*>{&backBtn_, &rigPresetsBtn_, &cpuMeter_, &tunerBtn_, &settingsBtn_})
            control->toFront(false);
    };
    if (rigPresetPage_ != nullptr) {
        rigPresetPage_->setBounds(below);
        rigPresetPage_->toFront(false);
        return;
    }
    if (!detailOpen_) {
        // The overview covers the detail controls rather than hiding each one.
        chain_.setBounds(bounds);
        chain_.toFront(false);
        return raiseHeader();
    }
    chain_.setBounds(bounds.removeFromTop(chain_.topStrip()));
    raiseHeader();
    bounds.removeFromTop(Ui::gap);
    layoutChainPanel(bounds);
    auto title = bounds.removeFromTop(Ui::deviceButton);
    // As wide as its words, right on the gutter.
    const auto fitted = [](const juce::String& words) {
        return Ui::deviceButton + juce::roundToInt(juce::GlyphArrangement::getStringWidth(editor::Fonts::semiBold(Ui::bodyFont), words));
    };
    if (powerAmpSelector_.isVisible())
        powerAmpSelector_.setBounds(title.removeFromRight(fitted("Power amp")));
    else
        slotMakeupBtn_.setBounds(title.removeFromRight(fitted(slotMakeupBtn_.getButtonText())));
    if (routingBtn_.isVisible())
        routingBtn_.setBounds(title.removeFromRight(fitted(routingBtn_.getButtonText())).withTrimmedRight(Ui::gap));
    circuitLabel_.setBounds(title);
    bounds.removeFromTop(Ui::gap);
    if (blockLiteCaption_.isVisible()) {
        auto row = bounds.removeFromTop(Ui::deviceButton);
        blockLiteCaption_.setBounds(row.removeFromLeft(fitted(blockLiteCaption_.getText()) - Ui::deviceButton / 2));
        if (cardOversampling_.isVisible())
            cardOversampling_.setBounds(row.removeFromRight(fitted("4x card")).withTrimmedLeft(Ui::gap));
        const int each = row.getWidth() / (blockLite_[1].isVisible() ? 2 : 1);
        for (auto& choice : blockLite_)
            if (choice.isVisible())
                choice.setBounds(row.removeFromRight(each).withTrimmedLeft(Ui::gap));
        bounds.removeFromTop(Ui::gap);
    }
    if (unitBox_.isVisible() || circuitBtn_.isVisible() || temperature_.isVisible()) {
        auto row = bounds.removeFromTop(Ui::deviceButton);
        if (circuitBtn_.isVisible())
            circuitBtn_.setBounds(row.removeFromRight(fitted("Circuit")).withTrimmedLeft(Ui::gap));
        if (temperature_.isVisible())
            temperature_.setBounds(row.removeFromRight(140).withTrimmedLeft(unitBox_.isVisible() ? Ui::gap : 0));
        unitBox_.setBounds(row);
        bounds.removeFromTop(Ui::gap);
    }
    auto selector = bounds.removeFromTop(Ui::deviceButton);
    moreBtn_.setBounds(selector.removeFromRight(Ui::deviceButton));
    selector.removeFromRight(Ui::gap);
    presetStepper_.setBounds(selector);
    bounds.removeFromTop(Ui::gap);
    if (presetBox_.isVisible()) {
        layoutPresets(bounds.removeFromTop(Ui::deviceButton));
        bounds.removeFromTop(Ui::gap);
    }

    mobileControlsViewport_.setBounds(bounds);
    mobileControlsViewport_.setVisible(!circuitView_.isVisible());
    circuitView_.setBounds(circuitView_.isVisible() ? bounds : juce::Rectangle<int>());
    const int width = juce::jmax(0, bounds.getWidth() - mobileControlsViewport_.getScrollBarThickness());
    const int knobColumns = phoneKnobColumns(width);
    const int switchColumns = juce::jmax(1, width / 120);
    const int knobCount = static_cast<int>(dynamicPotKnobs_.size()) + (chain::rig ? 2 : 1) + ampMakeUpKnob_.isVisible();
    // A selector takes a row of its own, toggles share rows.
    std::vector<int> switchCells;
    int nextCell = 0;
    for (const auto& control : dynamicSwitchButtons_) {
        const bool ownRow = dynamic_cast<const SwitchSelector*>(control.get()) != nullptr;
        if (ownRow && nextCell % switchColumns != 0)
            nextCell += switchColumns - nextCell % switchColumns;
        switchCells.push_back(nextCell);
        nextCell += ownRow ? switchColumns : 1;
    }
    const int switchesHeight = (nextCell + switchColumns - 1) / switchColumns * (Ui::deviceButton + Ui::gap);
    const int knobsHeight = ((knobCount + knobColumns - 1) / knobColumns) * Ui::deviceKnob;
    mobileControls_.setSize(width, switchesHeight + knobsHeight);

    const auto cell = [width](int index, int columns, int height) {
        const int column = index % columns;
        const int left = width * column / columns;
        const int right = width * (column + 1) / columns;
        return juce::Rectangle<int>{left, (index / columns) * height, right - left, height};
    };
    // Switches gap apart, their outer edges on the page's.
    for (size_t index = 0; index < switchCells.size(); ++index) {
        const int at = switchCells[index];
        const bool ownRow = dynamic_cast<const SwitchSelector*>(dynamicSwitchButtons_[index].get()) != nullptr;
        dynamicSwitchButtons_[index]->setBounds(ownRow
            ? juce::Rectangle<int>{0, at / switchColumns * (Ui::deviceButton + Ui::gap), width, Ui::deviceButton}
            : cell(at, switchColumns, Ui::deviceButton + Ui::gap).withTrimmedBottom(Ui::gap)
                .withTrimmedLeft(at % switchColumns == 0 ? 0 : Ui::gap / 2)
                .withTrimmedRight(at % switchColumns == switchColumns - 1 ? 0 : Ui::gap / 2));
    }

    int knobIndex = 0;
    const auto placeKnob = [&](VintageKnob& knob) {
        knob.setBounds(cell(knobIndex++, knobColumns, Ui::deviceKnob).translated(0, switchesHeight));
    };
    if (chain::rig)
        placeKnob(slotTrimKnob_);
    for (auto& knob : dynamicPotKnobs_)
        placeKnob(*knob);
    if (ampMakeUpKnob_.isVisible())
        placeKnob(ampMakeUpKnob_);
    placeKnob(mixKnob_);
}

} // namespace livewdf
