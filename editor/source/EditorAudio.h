#pragma once

// The editor's audio bar: the circuit on the sheet played through the plugin's own processor, fed from the audio
// input or a looped file, with the circuit's knobs beside the transport.

#include <juce_audio_utils/juce_audio_utils.h>

#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace livewdf { class LiveWDFPluginProcessor; }
namespace wdf { struct LiveWDFDocument; }

namespace livewdf::editor {

class EditorAudio : public juce::Component, private juce::AudioIODeviceCallback {
public:
    static constexpr int kHeight = 40;

    EditorAudio();
    ~EditorAudio() override;

    /// Compiles on a worker through the Rig's load path; the previous circuit plays until this one is in.
    void load(const wdf::LiveWDFDocument& doc);

    /// The NAM v3 training signal, mono at 48 kHz.
    static juce::AudioBuffer<float> trainingSignal();

    /// A knob was let go: the parts it moves and where it stopped, so the sheet can follow.
    std::function<void(const std::vector<std::string>& ids, double position)> onKnobReleased;

    void paint(juce::Graphics& g) override;
    void resized() override;

private:
    using SliderAttachment = juce::AudioProcessorValueTreeState::SliderAttachment;
    struct Knob {
        juce::Slider slider{juce::Slider::RotaryHorizontalVerticalDrag, juce::Slider::NoTextBox};
        juce::String name;
        std::unique_ptr<SliderAttachment> attachment;
    };

    void audioDeviceIOCallbackWithContext(const float* const* in, int numIn, float* const* out, int numOut,
                                          int numSamples, const juce::AudioIODeviceCallbackContext& context) override;
    void audioDeviceAboutToStart(juce::AudioIODevice* device) override;
    void audioDeviceStopped() override;

    void chooseSource();
    void playFile(juce::AudioFormatReader* reader);
    void attachKnob(Knob& knob, const juce::String& parameterId, const juce::String& name);
    void refreshKnobs();
    void showDeviceSettings();
    void refreshCab();

    std::unique_ptr<LiveWDFPluginProcessor> processor_;
    juce::AudioDeviceManager devices_;
    juce::AudioProcessorPlayer player_;
    juce::AudioFormatManager formats_;
    juce::AudioTransportSource transport_;
    std::unique_ptr<juce::AudioFormatReaderSource> file_;
    juce::AudioBuffer<float> fileBlock_;
    std::atomic<bool> playing_{false}, live_{true};
    juce::File wav_;
    int sourceId_ = 1;

    juce::ComboBox source_, mode_, power_, cab_;
    juce::TextButton loop_{"Loop"}, play_{"Play"}, settings_{"Audio..."};
    std::unique_ptr<juce::ParameterAttachment> qualityAttachment_, previewAttachment_, cabAttachment_;
    std::unique_ptr<juce::AudioProcessorValueTreeState::ComboBoxAttachment> powerAttachment_;
    Knob input_, output_;
    std::vector<std::unique_ptr<Knob>> knobs_;
    std::unique_ptr<juce::FileChooser> chooser_;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(EditorAudio)
};

}  // namespace livewdf::editor
