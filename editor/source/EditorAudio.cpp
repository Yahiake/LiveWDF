#include "EditorAudio.h"

#include "EditorDi.h"
#include "PluginProcessor.h"
#include "gui/Fonts.h"
#include "gui/glow/Glow.h"

#include <algorithm>

namespace livewdf::editor {
namespace {
enum SourceId { liveInput = 1, diLoop, openWav, chosenWav };
enum CabId { cabOff = 1, cabSuggested, firstCab };

juce::File deviceSettingsFile() {
    return juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory)
        .getChildFile("LiveWDF").getChildFile("editor-audio.xml");
}
}  // namespace

EditorAudio::EditorAudio() : processor_(std::make_unique<LiveWDFPluginProcessor>(false)) {
    formats_.registerBasicFormats();
    player_.setProcessor(processor_.get());
    const auto saved = juce::parseXML(deviceSettingsFile());
    devices_.initialise(2, 2, saved.get(), true);
    devices_.addAudioCallback(this);

    source_.addItem("Live input", liveInput);
    source_.addItem("DI loop", diLoop);
    source_.addItem("Open WAV...", openWav);
    source_.onChange = [this] { chooseSource(); };
    source_.setSelectedId(diLoop);

    loop_.setClickingTogglesState(true);
    loop_.setToggleState(true, juce::dontSendNotification);
    loop_.onClick = [this] {
        if (file_)
            file_->setLooping(loop_.getToggleState());
    };

    play_.setClickingTogglesState(true);
    play_.onClick = [this] {
        playing_ = play_.getToggleState();
        play_.setButtonText(playing_ ? "Stop" : "Play");
        if (!playing_)
            return transport_.stop();
        if (transport_.hasStreamFinished())
            transport_.setPosition(0);
        transport_.start();
    };

    // The Rig's mode box: Preview is Fast with the compiled preview on.
    auto& parameters = processor_->getAPVTS();
    mode_.addItemList({"Accurate", "Fast", "Preview"}, 1);
    const auto showMode = [this](float) {
        auto& apvts = processor_->getAPVTS();
        const bool fast = apvts.getParameter("solve_quality")->getValue() > 0.5f;
        const bool preview = apvts.getParameter("compiled_preview")->getValue() > 0.5f;
        mode_.setSelectedId(fast ? (preview ? 3 : 2) : 1, juce::dontSendNotification);
    };
    qualityAttachment_ = std::make_unique<juce::ParameterAttachment>(*parameters.getParameter("solve_quality"), showMode);
    previewAttachment_ = std::make_unique<juce::ParameterAttachment>(*parameters.getParameter("compiled_preview"), showMode);
    mode_.onChange = [this] {
        const int choice = mode_.getSelectedId();
        previewAttachment_->setValueAsCompleteGesture(choice == 3 ? 1.0f : 0.0f);
        qualityAttachment_->setValueAsCompleteGesture(choice == 1 ? 0.0f : 1.0f);
    };
    showMode(0.0f);

    power_.addItemList({"Full", "Auto", "Lite"}, 1);
    power_.setTooltip("Power amp: Lite uses a fitted copy, far less CPU; Auto is Lite in Preview");
    powerAttachment_ = std::make_unique<juce::AudioProcessorValueTreeState::ComboBoxAttachment>(
        parameters, "lite_power_amp", power_);
    cabAttachment_ = std::make_unique<juce::ParameterAttachment>(*parameters.getParameter("cab_enabled"), [this](float) { refreshCab(); });
    cab_.onChange = [this] {
        const int id = cab_.getSelectedId();
        const bool on = id == cabSuggested ? processor_->selectSuggestedCabinet()
            : id >= firstCab && processor_->selectFactoryOutputImpulse(false, processor_->factoryOutputImpulses(false)[static_cast<size_t>(id - firstCab)].id);
        cabAttachment_->setValueAsCompleteGesture(on ? 1.0f : 0.0f);
        refreshCab();
    };
    refreshCab();
    settings_.onClick = [this] { showDeviceSettings(); };

    attachKnob(input_, "input_trim", "IN");
    attachKnob(output_, "output_master", "OUT");
    for (juce::Component* c : std::initializer_list<juce::Component*>{&source_, &loop_, &play_, &mode_, &power_, &cab_, &settings_})
        addAndMakeVisible(c);
}

EditorAudio::~EditorAudio() {
    if (const auto state = devices_.createStateXml(); state && deviceSettingsFile().getParentDirectory().createDirectory().wasOk())
        state->writeTo(deviceSettingsFile());
    devices_.removeAudioCallback(this);
    player_.setProcessor(nullptr);
    transport_.setSource(nullptr);
}

void EditorAudio::load(const wdf::LiveWDFDocument& doc) {
    processor_->loadAsync([this, doc] { return processor_->loadCircuitDocument(doc); }, [this](bool loaded) {
        if (!loaded)
            return;
        if (cab_.getSelectedId() < firstCab)
            processor_->selectSuggestedCabinet();
        refreshCab();
        refreshKnobs();
    });
}

void EditorAudio::chooseSource() {
    const int id = source_.getSelectedId();
    if (id == openWav) {
        chooser_ = std::make_unique<juce::FileChooser>("Open a DI recording", wav_, formats_.getWildcardForAllFormats());
        chooser_->launchAsync(juce::FileBrowserComponent::openMode | juce::FileBrowserComponent::canSelectFiles,
                              [this](const juce::FileChooser& chooser) {
            if (!chooser.getResult().existsAsFile())
                return source_.setSelectedId(sourceId_);
            wav_ = chooser.getResult();
            source_.indexOfItemId(chosenWav) < 0 ? source_.addItem(wav_.getFileName(), chosenWav)
                                                 : source_.changeItemText(chosenWav, wav_.getFileName());
            source_.setSelectedId(chosenWav);
        });
        return;
    }
    sourceId_ = id;
    live_ = id == liveInput;
    if (id == diLoop)
        playFile(formats_.createReaderFor(std::make_unique<juce::MemoryInputStream>(
            EditorDi::stratneckmiddledi_wav, static_cast<size_t>(EditorDi::stratneckmiddledi_wavSize), false)));
    else if (id == chosenWav)
        playFile(formats_.createReaderFor(wav_));
}

juce::AudioBuffer<float> EditorAudio::trainingSignal() {
    const std::unique_ptr<juce::AudioFormatReader> reader(juce::FlacAudioFormat().createReaderFor(
        new juce::MemoryInputStream(EditorDi::namv3trainingsignal_flac,
                                    static_cast<size_t>(EditorDi::namv3trainingsignal_flacSize), false), true));
    juce::AudioBuffer<float> samples(1, static_cast<int>(reader->lengthInSamples));
    reader->read(&samples, 0, samples.getNumSamples(), 0, true, false);
    return samples;
}

void EditorAudio::playFile(juce::AudioFormatReader* reader) {
    if (reader == nullptr)
        return;
    auto next = std::make_unique<juce::AudioFormatReaderSource>(reader, true);
    next->setLooping(loop_.getToggleState());
    transport_.setSource(next.get(), 0, nullptr, reader->sampleRate);
    file_ = std::move(next);
    if (playing_)
        transport_.start();
}

void EditorAudio::audioDeviceIOCallbackWithContext(const float* const* in, int numIn, float* const* out, int numOut,
                                                   int numSamples, const juce::AudioIODeviceCallbackContext& context) {
    if (!playing_.load(std::memory_order_relaxed)) {
        for (int channel = 0; channel < numOut; ++channel)
            juce::FloatVectorOperations::clear(out[channel], numSamples);
        return;
    }
    if (!live_.load(std::memory_order_relaxed)) {
        fileBlock_.setSize(2, numSamples, false, false, true);
        transport_.getNextAudioBlock({&fileBlock_, 0, numSamples});
        in = fileBlock_.getArrayOfReadPointers();
        numIn = 1;
    }
    player_.audioDeviceIOCallbackWithContext(in, numIn, out, numOut, numSamples, context);
}

void EditorAudio::audioDeviceAboutToStart(juce::AudioIODevice* device) {
    fileBlock_.setSize(2, device->getCurrentBufferSizeSamples());
    transport_.prepareToPlay(device->getCurrentBufferSizeSamples(), device->getCurrentSampleRate());
    player_.audioDeviceAboutToStart(device);
}

void EditorAudio::audioDeviceStopped() {
    player_.audioDeviceStopped();
    transport_.releaseResources();
}

void EditorAudio::attachKnob(Knob& knob, const juce::String& parameterId, const juce::String& name) {
    knob.name = name;
    knob.slider.setScrollWheelEnabled(false);
    knob.slider.setPopupDisplayEnabled(true, true, this);
    knob.attachment = std::make_unique<SliderAttachment>(processor_->getAPVTS(), parameterId, knob.slider);
    addAndMakeVisible(knob.slider);
}

void EditorAudio::refreshKnobs() {
    knobs_.clear();
    const auto groups = processor_->getPotGroups();
    for (size_t i = 0; i < groups.size() && i < static_cast<size_t>(LiveWDFPluginProcessor::kMaxPotKnobs); ++i) {
        auto& knob = *knobs_.emplace_back(std::make_unique<Knob>());
        attachKnob(knob, processor_->potParameterId(static_cast<int>(i)), juce::String(groups[i].name).toUpperCase());
        std::vector<std::string> ids;
        for (const auto& member : groups[i].members)
            ids.push_back(member.id);
        knob.slider.onDragEnd = [this, ids, &slider = knob.slider] {
            if (onKnobReleased)
                onKnobReleased(ids, slider.getValue());
        };
    }
    resized();
    repaint();
}

void EditorAudio::refreshCab() {
    const auto entries = processor_->factoryOutputImpulses(false);
    const auto suggested = processor_->suggestedCabinetId();
    const auto current = processor_->outputImpulseId(false);
    const bool following = processor_->cabinetFollowsSuggestion();
    int selected = processor_->getAPVTS().getRawParameterValue("cab_enabled")->load() > 0.5f ? 0 : cabOff;
    cab_.clear(juce::dontSendNotification);
    cab_.addItem("Cab off", cabOff);
    cab_.addItem("Suggested - No match for this circuit", cabSuggested);
    cab_.setItemEnabled(cabSuggested, false);
    cab_.addSeparator();
    for (size_t i = 0; i < entries.size(); ++i) {
        const int id = firstCab + static_cast<int>(i);
        cab_.addItem(entries[i].name, id);
        if (suggested == entries[i].id) {
            cab_.changeItemText(cabSuggested, "Suggested - " + juce::String(entries[i].name));
            cab_.setItemEnabled(cabSuggested, true);
        }
        if (selected == 0 && current == entries[i].id)
            selected = following ? cabSuggested : id;
    }
    cab_.setSelectedId(selected, juce::dontSendNotification);
}

void EditorAudio::showDeviceSettings() {
    auto selector = std::make_unique<juce::AudioDeviceSelectorComponent>(devices_, 0, 2, 1, 2, false, false, true, false);
    selector->setSize(500, 380);
    juce::DialogWindow::LaunchOptions options;
    options.content.setOwned(selector.release());
    options.dialogTitle = "Audio device";
    options.dialogBackgroundColour = glow::getColourPanel();
    options.useNativeTitleBar = true;
    options.launchAsync();
}

void EditorAudio::paint(juce::Graphics& g) {
    g.fillAll(glow::getColourPanel());
    g.setColour(glow::getColourBorder());
    g.drawHorizontalLine(0, 0.0f, static_cast<float>(getWidth()));
    g.setColour(glow::getColourTextSecondary());
    g.setFont(Fonts::regular(9.5f));
    const auto label = [&g](const Knob& knob) {
        g.drawFittedText(knob.name, knob.slider.getBounds().withY(knob.slider.getBottom()).withHeight(10),
                         juce::Justification::centred, 1);
    };
    label(input_);
    label(output_);
    for (const auto& knob : knobs_)
        label(*knob);
}

void EditorAudio::resized() {
    auto row = getLocalBounds().reduced(6, 0);
    const auto place = [&row](juce::Component& c, int width) {
        c.setBounds(row.removeFromLeft(width).withSizeKeepingCentre(width, 24));
        row.removeFromLeft(4);
    };
    const auto placeKnob = [&row](Knob& knob, int width) {
        knob.slider.setBounds(row.removeFromLeft(width).withTrimmedTop(3).withHeight(26));
    };
    place(source_, 118);
    place(loop_, 44);
    place(play_, 50);
    placeKnob(input_, 34);
    placeKnob(output_, 34);
    row.removeFromLeft(4);
    place(mode_, 86);
    place(power_, 62);
    place(cab_, 120);
    place(settings_, 64);
    row.removeFromLeft(8);
    const int width = knobs_.empty() ? 0 : std::min(40, row.getWidth() / static_cast<int>(knobs_.size()));
    for (const auto& knob : knobs_)
        placeKnob(*knob, width);
}

}  // namespace livewdf::editor
