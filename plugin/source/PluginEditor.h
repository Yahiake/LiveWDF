#pragma once

#include <juce_gui_basics/juce_gui_basics.h>
#include <juce_audio_processors/juce_audio_processors.h>

#include "PluginProcessor.h"
#include "ChainView.h"
#include "CircuitView.h"
#include "CpuMeterView.h"
#include "DeviceView.h"
#include "gui/VintageKnob.h"
#include "gui/DualOscilloscope.h"
#include "gui/Tuner.h"
#include "gui/ComputerKeyboard.h"
#include "PresetLibraryPanel.h"
#include "SchematicEditor.h"
#include "UiLookAndFeel.h"

#include <cstdint>
#include <deque>
#include <functional>
#include <vector>
#include <memory>
#include <optional>

namespace livewdf {

class RigPresetPanel;
#if LIVEWDF_GP50
class LinkDevice;
#endif

class LiveWDFPluginEditor : public juce::AudioProcessorEditor,
                            public juce::Timer,
                            public juce::FileDragAndDropTarget {
public:
    explicit LiveWDFPluginEditor(LiveWDFPluginProcessor& p);
    /// The phone layout: the chain as an overview, a device's controls behind Back. The bench sets it to draw a phone.
#if JUCE_ANDROID
    static inline bool compactLayout = true;
#else
    static inline bool compactLayout = false;
#endif
    /// The Android app's USB audio settings, shown in the phone's settings sheet; owned by the app.
    static inline juce::Component* hostSettings = nullptr;
    ~LiveWDFPluginEditor() override;

    void paint(juce::Graphics& g) override;
    void resized() override;
    void parentHierarchyChanged() override;
    void mouseDown(const juce::MouseEvent& event) override;
    void timerCallback() override;

    // File Drag and Drop
    bool isInterestedInFileDrag(const juce::StringArray& files) override;
    void fileDragEnter(const juce::StringArray& files, int x, int y) override;
    void fileDragExit(const juce::StringArray& files) override;
    void filesDropped(const juce::StringArray& files, int x, int y) override;

private:
    LiveWDFPluginProcessor& processor_;
    std::uint64_t restoredDocumentRevision_;
    bool wasShown_ = false;
    const LiveWDFPluginProcessor* shown_ = nullptr;

    // Top Toolbar
    juce::Label titleLabel_;
    juce::ComboBox powerAmpSelector_;
    juce::TextButton loadFileBtn_ { "Load .livewdf..." };
    juce::TextButton rigPresetsBtn_ { "Presets" };
    struct QuickRigButton : juce::TextButton {
        std::function<void(bool menu)> onPress;
        void clicked() override { onPress(false); }
        // A right-click never reaches clicked(), so the menu opens on the press.
        void mouseDown(const juce::MouseEvent& e) override { e.mods.isPopupMenu() ? onPress(true) : juce::TextButton::mouseDown(e); }
    };
    std::array<QuickRigButton, LiveWDFPluginProcessor::kQuickRigs> quickRigBtns_;
    juce::Label circuitLabel_{{}, "Circuit"};

    /// Re-read the file the circuit came from.
    ///
    /// **The "designing while listening" button.** The editor is where circuits
    /// are drawn and tested; the plugin is where one is played. When both are
    /// open on the same file the plugin is holding a *copy* from the moment it
    /// loaded, so an edit in the editor is invisible until the plugin is told
    /// to look again. This is that.
    ///
    /// Disabled when there is no file to reload -- a circuit restored from host
    /// state has none -- and it says so in its tooltip rather than being
    /// silently dead.
    juce::TextButton reloadBtn_ { "Reload" };
    CpuMeterView cpuMeter_{processor_.cpuMeter()};

    juce::ComboBox oversamplingCombo_, cardOversampling_;
    juce::ComboBox solveQualityCombo_;

    /// Mono is the default. One engine instead of two is the single largest
    /// saving on the plugin path, and a mono amp chain does not need a second
    /// copy. The button is an APVTS parameter so the choice survives a session
    /// and can be automated by the host.
    juce::ToggleButton stereoBtn_ { "Stereo circuits" };

    /// What the plugin is playing, and what happened last: the file's name, or
    /// "Reloaded", or "Reload failed".
    ///
    /// It is the difference between "the plugin is playing something" and "the
    /// plugin is playing *the thing I just saved*", which is the whole question
    /// when the editor and the plugin are both open.
    struct DeviceNameLabel : juce::Label {
        void textWasChanged() override;
        void paint(juce::Graphics& g) override;
    } statusLabel_;
    editor::FactoryPresetStepper presetStepper_{*this, statusLabel_};

    // Central schematic. This is the editor's own canvas, embedded read-only:
    // the plugin plays a circuit, the editor draws it, and both use the same
    // renderer so a file looks identical in either window.
    editor::SchematicEditor schematicCanvas_;
    CircuitView circuitView_{schematicCanvas_};
    juce::TextButton circuitBtn_{chain::synth ? "Knobs" : "Circuit"}; // the rig's device picture or its circuit, the synth's panel or its knob cards
    inline static bool showCircuit_ = false;
    DeviceView deviceView_;  // the synth's front panel, in place of its knob cards
    juce::Component modStrip_; // under it, the cards of what the front does not have
    juce::Viewport modViewport_;
    juce::Label modsLabel_{{}, "Mods"};
    juce::String devicePicture_; // drawn in the canvas's place for a DSP device

    // Bottom Dual-Trace Oscilloscope
    DualOscilloscope oscilloscope_;

    // Knobs
    juce::TooltipWindow tooltipWindow_{this};
    juce::Rectangle<int> controlStripBounds_;
    juce::Rectangle<int> grMeterBounds_;
    juce::ToggleButton previewPadBtn_{"Pad hack"};
    juce::ToggleButton slotMakeupBtn_{"Level match"};
    bool fullRefused_ = false;
    std::array<juce::ComboBox, 2> blockLite_; // the shown block's Full / Auto / Lite, then an amp's preamp's
    juce::Label blockLiteCaption_{{}, "In Preview"};
    juce::ComboBox unitBox_; // Ideal, or a serial per lane: this build of the shown device
    juce::Slider temperature_{juce::Slider::IncDecButtons, juce::Slider::TextBoxLeft}; // of the shown device, both lanes
    void showUnits();
    std::pair<bool, bool> unitLites_; // as the unit box shows them
    void showService();
    juce::ComboBox presetBox_; // the shown device's presets: its sheet's, then the player's
    juce::TextButton previousPreset_{juce::String::charToString(0x2039)}, nextPreset_{juce::String::charToString(0x203a)};
    struct DevicePreset { juce::String key; wdf::json::Value preset; }; // the key tells devices and owners apart
    std::vector<DevicePreset> presets_;
    juce::String shownPreset_;
    void readPresets();
    void showPreset();
    void playPreset(int index);
    void stepPreset(int by);
    void layoutPresets(juce::Rectangle<int> bounds);
    juce::File deviceFolder(const char* kind) const; // this device's "Units" or "Device presets", next to the user rigs, under the device file's name
    void readSavedUnits();
    void saveUnit();
    std::vector<std::pair<juce::File, std::optional<std::array<wdf::Unit, 2>>>> savedUnits_; // none: not a unit file
    void calibrate(int slot);
    struct TooHeavy final : juce::Component {
        void paint(juce::Graphics& g) override {
            g.setColour(juce::Colour(0xFFE77870));
            g.fillRect(10.0f, 0.0f, static_cast<float>(getWidth() - 20), 1.5f);
            g.setFont(editor::Fonts::monoSemiBold(8.0f));
            g.drawText("Switch to Preview", getLocalBounds().withTrimmedTop(1), juce::Justification::centred);
        }
    } tooHeavy_;
    std::deque<std::pair<juce::uint32, int>> lateHistory_; // the editor's ticks: when, late and cut blocks so far
    juce::uint32 heavyUntil_ = 0;
    juce::TextButton routingBtn_; // shows the selected device's jacks, named for what they route
    VintageKnob mixKnob_ { "MIX", " %" };
    VintageKnob slotTrimKnob_ { "TRIM", " dB" };
    VintageKnob ampMakeUpKnob_ { "MAKE UP", " dB" };
    struct TunerButton : juce::TextButton {
        using juce::TextButton::TextButton;
        void paintButton(juce::Graphics& g, bool over, bool down) override;
    };
    TunerButton tunerBtn_ { "Tuner" };
    Tuner tuner_{processor_.getTunerInput()};
    juce::ComboBox inputRoute_ { "Input" }, outputRoute_ { "Output to" };
    juce::Label inputRouteLabel_{{}, "Input from"}, outputRouteLabel_{{}, "Output to"};
    juce::ToggleButton experimentalBtn_ { "Experimental devices" };
    std::unique_ptr<juce::AudioProcessorValueTreeState::ButtonAttachment> experimentalAttach_;

    ChainView chain_{processor_.getAPVTS(), chain::rig ? &processor_.slot(chain::delaySlot).getAPVTS() : nullptr};
    LiveWDFPluginProcessor& circuit() const { return processor_.shown().slot(circuitSlot_); }
    int circuitSlot_ = ChainView::amp;
    int selectedSlot_ = ChainView::amp;
    unsigned adding_ = 0; // a bit per slot whose first device is still loading, so a quick second add goes elsewhere
    int chainBottom_ = 52;
    juce::TextButton backBtn_{"Back"};
    juce::TextButton moreBtn_; // the phone's rare actions: load a file, reload
    juce::TextButton settingsBtn_{juce::String::fromUTF8("\u2022\u2022\u2022")};
    void showSettings();
#if LIVEWDF_GP50
    void showLinkDevice();
    std::unique_ptr<LinkDevice> link_; // the GP-50 link outlives its sheet, so knobs keep following while it is closed
#endif
    ComputerKeyboard keyboard_;
    juce::Component::SafePointer<juce::Component> keyboardWindow_;
    std::unique_ptr<editor::PresetLibraryPanel> browser_;
    std::unique_ptr<ChainTypeWall> typeWall_; // the first step of adding a device
    std::unique_ptr<RigPresetPanel> rigPresetPage_; // the phone's rig presets, a page of their own
    void closeBrowser();
    void refreshChain();
    juce::String blockName(int slot);
    juce::String blockTitle(int slot);
    void selectSlot(int slot);

    bool detailOpen_ = false;
    juce::Component mobileControls_;
    juce::Viewport mobileControlsViewport_;
    juce::Component switchStrip_;
    juce::Viewport switchStripViewport_;
    void resizedMobile();

    // Dynamic circuit controls: one knob per pot/rheostat group and one button
    // per switch group. Both are grouped by label, so a ganged pair takes one
    // place in the strip rather than two. The pot ceiling is the processor's,
    // since it owns the `pot_*` parameters; asking for more than it has is a
    // document the strip cannot drive, not a second buffer to grow.
    static constexpr int kMaxDynamicPots = LiveWDFPluginProcessor::kMaxPotKnobs;
    // Below this width a knob's label stops being readable, so once a row
    // cannot hold every pot the strip wraps onto another row rather than
    // squeezing them (an amp with a graphical equalizer has twelve groups).
    static constexpr int kMinDynamicKnobWidth = 78;
    std::vector<std::unique_ptr<VintageKnob>> dynamicPotKnobs_;
    std::vector<std::unique_ptr<juce::Component>> dynamicSwitchButtons_;
    int switchStripRows_ = 1;
    std::vector<juce::String> dynamicSwitchNames_;

    // APVTS Attachments
    using SliderAttachment = juce::AudioProcessorValueTreeState::SliderAttachment;
    using ComboBoxAttachment = juce::AudioProcessorValueTreeState::ComboBoxAttachment;
    using ButtonAttachment = juce::AudioProcessorValueTreeState::ButtonAttachment;

    std::unique_ptr<ButtonAttachment> previewPadAttach_;
    std::unique_ptr<ComboBoxAttachment> powerAmpAttach_, inputRouteAttach_, outputRouteAttach_;
    std::unique_ptr<SliderAttachment> mixAttach_, slotTrimAttach_, ampMakeUpAttach_;
    std::unique_ptr<ButtonAttachment> slotMakeupAttach_;
    std::unique_ptr<ComboBoxAttachment> oversamplingAttach_, cardOversamplingAttach_, solveQualityAttach_;
    std::unique_ptr<ButtonAttachment> stereoAttach_;
    std::vector<std::unique_ptr<SliderAttachment>> dynamicPotAttachments_;
    std::vector<std::unique_ptr<ButtonAttachment>> dynamicToggleAttachments_; // a DSP device's two-state pots

    std::unique_ptr<juce::FileChooser> fileChooser_;
    juce::Component::SafePointer<juce::CallOutBox> factoryIrCredits_;
    class OutputEffectsPanel;
    std::unique_ptr<OutputEffectsPanel> effectsPanel_;
    void layoutChainPanel(juce::Rectangle<int> bounds);
    editor::PresetLibraryPanel::View factoryView_;
    bool isDraggingFile_ = false;

    void rebuildDynamicControls(const wdf::LiveWDFDocument& doc);
    void addImpedanceKnob(const wdf::LiveWDFDocument& doc, bool input);
    void refreshCircuitView(const juce::String& suffix = {});
    void updateScopeScales();
    void updateSwitchButton(int index, juce::TextButton& button);
    void openCircuitFileChooser();
    /// Load the chosen rig preset, or put it on quick rig `block`.
    void showRigPresets(int block = -1);
    /// Save the rig as a preset, and put it on quick rig `block`.
    void saveRigPreset(int block = -1);
    /// The device list for the kind `kind`, the shown slot's own for -1.
    void showFactoryBrowser(int kind = -1);
    /// The type wall for a device going in before unit `before` (-1: at the end).
    void showTypeWall(int before);
    /// `order`: the chain the device would play in, the current one by default.
    juce::String overloadedThread(int slot, const juce::String& name, std::optional<chain::Order> order = {}) const;
    void layoutSourceSelectors(juce::Rectangle<int> bounds);
    void refreshOutputSelectors();
    bool outputEnabled(bool reverb) const;
    void setOutputEnabled(bool reverb, bool enabled);
    void showOutputImpulseMenu(bool reverb, juce::Component& target);
    void showFactoryIrCredits();
    void openOutputImpulseChooser(bool reverb);

    /// Load a file on the processor's worker and update every part of the editor
    /// that depends on it; a rejected document puts the reason in the status line.
    void loadCircuitFile(const juce::File& file, std::function<void(bool)> then = {});
    void chooseNamCapture(std::function<void(const juce::File&)> chosen);

    /// Hand the shared canvas the live knob positions and switch throws.
    void syncSchematicLiveState();

    /// What the plugin is playing: the file's name, the restored document's
    /// name, or "No circuit loaded".
    juce::String currentCircuitDescription(const wdf::LiveWDFDocument& doc) const;

    editor::UiLookAndFeel lookAndFeel_;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(LiveWDFPluginEditor)
};

} // namespace livewdf
