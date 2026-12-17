#include "StandaloneInput.h"

#include <juce_audio_utils/juce_audio_utils.h>
#include <juce_audio_plugin_client/Standalone/juce_StandaloneFilterWindow.h>

namespace livewdf::StandaloneInput {
namespace {

constexpr int stereoPair = -1;

int chosen(juce::StandalonePluginHolder& holder) {
    return holder.settings != nullptr ? holder.settings->getIntValue("inputChannel", 0) : 0;
}

void open(juce::AudioDeviceManager& devices, int choice) {
    auto* device = devices.getCurrentAudioDevice();
    const int inputs = device != nullptr ? device->getInputChannelNames().size() : 0;
    auto setup = devices.getAudioDeviceSetup();
    juce::BigInteger channels;
    channels.setRange(choice > 0 && choice < inputs ? choice : 0, choice == stereoPair && inputs > 1 ? 2 : 1, true);
    if (inputs > 0 && setup.inputChannels != channels) {
        setup.inputChannels = channels;
        setup.useDefaultInputChannels = false;
        devices.setAudioDeviceSetup(setup, true);
    }
}

// Only a new device gets the choice, so JACK links made by hand keep playing until the device changes.
struct DeviceFollower final : juce::ChangeListener {
    juce::String device;
    void changeListenerCallback(juce::ChangeBroadcaster*) override {
        auto* holder = juce::StandalonePluginHolder::getInstance();
        auto& devices = holder->deviceManager;
        const auto current = devices.getCurrentAudioDevice() == nullptr ? juce::String()
                           : devices.getCurrentAudioDeviceType() + "/" + devices.getAudioDeviceSetup().inputDeviceName;
        if (std::exchange(device, current) != current && current.isNotEmpty())
            open(devices, chosen(*holder));
    }
} follower;

class Settings final : public juce::Component, juce::ChangeListener {
public:
    explicit Settings(juce::StandalonePluginHolder& holder) : holder_(holder) {
        addAndMakeVisible(selector_);
        addChildComponent(input_);
        inputLabel_.setJustificationType(juce::Justification::centredRight);
        inputLabel_.attachToComponent(&input_, true);
        input_.onChange = [this] {
            if (holder_.settings != nullptr)
                holder_.settings->setValue("inputChannel", input_.getSelectedId() - 2);
            open(holder_.deviceManager, input_.getSelectedId() - 2);
        };
        mute_.setClickingTogglesState(true);
        mute_.getToggleStateValue().referTo(holder.getMuteInputValue());
        muteLabel_.attachToComponent(&mute_, true);
        mute_.setVisible(holder.getProcessorHasPotentialFeedbackLoop());
        addChildComponent(mute_);
        holder.deviceManager.addChangeListener(this);
        setSize(500, 550);
        changeListenerCallback(nullptr);
    }
    ~Settings() override { holder_.deviceManager.removeChangeListener(this); }

    void resized() override {
        const juce::ScopedValueSetter<bool> scope(resizing_, true);
        auto r = getLocalBounds();
        const int h = selector_.getItemHeight();
        for (auto* row : std::initializer_list<juce::Component*>{&input_, &mute_})
            if (row->isVisible())
                row->setBounds(proportionOfWidth(0.35f), r.removeFromTop(h + h / 2).getY() + h / 2, proportionOfWidth(0.6f), h);
        selector_.setBounds(r);
    }
    void childBoundsChanged(juce::Component* child) override {
        if (!resizing_ && child == &selector_)
            setSize(getWidth(), selector_.getHeight() + (input_.isVisible() + mute_.isVisible()) * (selector_.getItemHeight() * 3 / 2));
    }

private:
    void changeListenerCallback(juce::ChangeBroadcaster*) override {
        auto* device = holder_.deviceManager.getCurrentAudioDevice();
        const auto names = device != nullptr ? device->getInputChannelNames() : juce::StringArray();
        input_.clear(juce::dontSendNotification);
        for (int i = 0; i < names.size(); ++i)
            input_.addItem("Input " + juce::String(i + 1)
                               + (names[i].isEmpty() || names[i].endsWith(juce::String(i + 1)) ? "" : " (" + names[i] + ")"), i + 2);
        input_.addItem("Inputs 1+2 (stereo)", stereoPair + 2);
        const int id = chosen(holder_) + 2;
        input_.setSelectedId(input_.indexOfItemId(id) >= 0 ? id : 2, juce::dontSendNotification);
        input_.setVisible(names.size() > 1 && holder_.getNumInputChannels() > 0);
        childBoundsChanged(&selector_);
    }

    juce::StandalonePluginHolder& holder_;
    // A minimum above any device's input count hides JUCE's channel toggles; the input choice replaces them.
    juce::AudioDeviceSelectorComponent selector_{holder_.deviceManager, 256, 256, 0, 2, true, false, true, false};
    juce::ComboBox input_;
    juce::Label inputLabel_{{}, "Input channel:"};
    juce::ToggleButton mute_{"Mute audio input"};
    juce::Label muteLabel_{{}, "Feedback Loop:"};
    bool resizing_ = false;
};

}

void follow(juce::StandalonePluginHolder& holder) {
    // Before the device opens: the saved setup asks for the chosen channels, as a reopen right after a start can leave
    // PipeWire's JACK playing nothing.
    if (auto setup = holder.settings != nullptr ? holder.settings->getXmlValue("audioSetup") : nullptr) {
        const int choice = chosen(holder);
        setup->setAttribute("audioDeviceInChans", choice == stereoPair ? "11" : "1" + juce::String::repeatedString("0", choice));
        holder.settings->setValue("audioSetup", setup.get());
    }
    holder.deviceManager.addChangeListener(&follower);
}

void showSettings(juce::StandalonePluginHolder& holder) {
    juce::DialogWindow::LaunchOptions o;
    o.content.setOwned(new Settings(holder));
    o.dialogTitle = "Audio/MIDI Settings";
    o.dialogBackgroundColour = o.content->getLookAndFeel().findColour(juce::ResizableWindow::backgroundColourId);
    o.escapeKeyTriggersCloseButton = true;
    o.useNativeTitleBar = true;
    o.resizable = false;
    o.launchAsync();
}

}
