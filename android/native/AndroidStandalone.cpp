#include <juce_audio_utils/juce_audio_utils.h>
#include <juce_gui_extra/juce_gui_extra.h>

#include "Calibration.h"
#include "PluginEditor.h"
#include "PluginProcessor.h"

#if LIVEWDF_ANDROID_USB
#include <UsbAudioDevice.h>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <sched.h>
#include <vector>

namespace {

namespace Ui = livewdf::editor::Ui;
constexpr int statusLine = 16; // one line of small text

bool callActivity(const char* method) {
    auto activity = juce::getMainActivity();
    if (activity == nullptr)
        return false;
    auto* env = juce::getEnv();
    juce::LocalRef<jclass> activityClass(env->GetObjectClass(activity.get()));
    const auto id = env->GetMethodID(activityClass.get(), method, "()V");
    if (id != nullptr)
        env->CallVoidMethod(activity.get(), id);
    if (env->ExceptionCheck()) {
        env->ExceptionClear();
        return false;
    }
    return id != nullptr;
}

class StandalonePlayer final : public juce::Component, private juce::Timer {
public:
    StandalonePlayer() {
        setLookAndFeel(&lookAndFeel);
#if LIVEWDF_ANDROID_USB
        livewdf::LiveWDFPluginEditor::hostSettings = &usbSettings;
#endif
        juce::MemoryBlock saved;
        if (sessionFile().loadFileAsData(saved))
            processor.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));

        editor.reset(processor.createEditorIfNeeded());
        if (editor != nullptr) {
            editorViewport.setViewedComponent(editor.get(), false);
            editorViewport.setScrollBarsShown(true, false);
            addAndMakeVisible(editorViewport);
        }

        status.setText("Audio stopped. Connect headphones first.", juce::dontSendNotification);
        status.setColour(juce::Label::textColourId, juce::Colour(0xffb8c6d6));
        status.setFont(juce::FontOptions(Ui::smallFont));
        addAndMakeVisible(status);

        androidAudio.onClick = [this] { requestAndroidAudio(); };
        addAndMakeVisible(androidAudio);
        stop.onClick = [this] { stopAudio(); };
        addAndMakeVisible(stop);

#if LIVEWDF_ANDROID_USB
        usbAudio.onClick = [this] { requestAudio(true); };
        addAndMakeVisible(usbAudio);
        for (const int frames : {64, 96, 128, 192, 256, 384, 512})
            usbBlockSize.addItem("USB " + juce::String(frames) + " samples", frames);
        usbBlockSize.setSelectedId(128, juce::dontSendNotification);
        usbBlockSize.setTitle("USB audio buffer");
        for (auto* label : {&usbPriority, &helperDiagnostics, &usbDiagnostics, &captureDiagnostics, &dspDiagnostics}) {
            label->setColour(juce::Label::textColourId, juce::Colour(0xffb8c6d6));
            label->setFont(juce::FontOptions(Ui::smallFont));
        }
        usbSettings.rows = {&usbBlockSize, &openUsbLog};
        usbLog.rows = {&closeUsbLog, &usbOneThread, &usbAdvance, &usbAudioCores, &usbPriority, &helperDiagnostics, &usbDiagnostics, &captureDiagnostics, &dspDiagnostics, &incidents};
        for (auto* rows : {&usbSettings, &usbLog})
            for (auto* row : rows->rows)
                rows->addAndMakeVisible(row);
        usbSettings.setSize(300, Ui::deviceButton + Ui::gap + Ui::globalButton);
        openUsbLog.onClick = [this] {
            if (auto* box = usbSettings.findParentComponentOfClass<juce::CallOutBox>())
                box->dismiss();
            showUsbLog(true);
        };
        closeUsbLog.onClick = [this] { showUsbLog(false); };
        usbOneThread.setToggleState(true, juce::dontSendNotification);
        usbAdvance.addItem("Advance 1 ms", 1);
        usbAdvance.addItem("Advance 2 ms", 2);
        usbAdvance.setSelectedId(1, juce::dontSendNotification);
        usbAudioCores.addItem("Audio core: one", 1);
        usbAudioCores.addItem("Audio core: fast group", 2);
        usbAudioCores.addItem("Audio core: free", 3);
        usbAudioCores.setSelectedId(static_cast<int>(livewdf::Calibration::audioCores.load()) + 1, juce::dontSendNotification);
        usbOneThread.onClick = usbAdvance.onChange = usbAudioCores.onChange = [this] {
            livewdf::Calibration::audioCores.store(static_cast<livewdf::Calibration::AudioCores>(usbAudioCores.getSelectedId() - 1));
            if (directUsb.isRunning())
                requestAudio(true);
        };
        addChildComponent(usbLog);
        testUsbOutput.onClick = [this] { testToneRequested.store(true, std::memory_order_relaxed); };
        addChildComponent(testUsbOutput);
        startTimerHz(4);
#endif
    }

    ~StandalonePlayer() override {
        stopAudio(false);
        saveSession();
        livewdf::LiveWDFPluginEditor::hostSettings = nullptr;
        setLookAndFeel(nullptr);
    }

    void resized() override {
        auto area = getLocalBounds();
        const auto& displays = juce::Desktop::getInstance().getDisplays();
        if (const auto* display = displays.getDisplayForRect(getScreenBounds()))
            area = display->safeAreaInsets.subtractedFrom(area);
        // A row of audio buttons on the editor's gutter and a line of status under it; in landscape the status
        // shares the row.
        const bool wide = area.getWidth() > area.getHeight();
        area.removeFromTop(Ui::gutter);
        auto controls = area.removeFromTop(Ui::globalButton).reduced(Ui::gutter, 0);
        const int buttonWidth = wide ? 120 : (controls.getWidth() - (buttonCount - 1) * Ui::gap) / buttonCount;
        for (auto* button : {&androidAudio, &usbAudio, &stop})
            if (button->isVisible()) {
                button->setBounds(controls.removeFromLeft(button == &stop && !wide ? controls.getWidth() : buttonWidth));
                controls.removeFromLeft(Ui::gap);
            }
        if (!wide)
            area.removeFromTop(Ui::gap / 2);
        auto statusRow = wide ? controls : area.removeFromTop(statusLine).reduced(Ui::gutter, 0);
#if LIVEWDF_ANDROID_USB
        if (testUsbOutput.isVisible())
            testUsbOutput.setBounds(statusRow.removeFromRight(97));
        usbLog.setBounds(area.reduced(Ui::gutter, Ui::gap));
#endif
        status.setBounds(statusRow);
        // Phones and portrait tablets get the compact layout, a window as wide as a desktop one the desktop layout;
        // the editor is rebuilt when a rotation crosses that.
        if (const bool compact = area.getWidth() < 1000; editor != nullptr && compact != livewdf::LiveWDFPluginEditor::compactLayout) {
            livewdf::LiveWDFPluginEditor::compactLayout = compact;
            editorViewport.setViewedComponent(nullptr, false);
            editor.reset();
            editor.reset(processor.createEditorIfNeeded());
            editorViewport.setViewedComponent(editor.get(), false);
        }
        if (editor != nullptr) {
            const int minimumEditorHeight = wide ? 0 : 440;
            editorViewport.setBounds(area);
            const int scrollbarWidth = area.getHeight() < minimumEditorHeight
                ? editorViewport.getScrollBarThickness() : 0;
            editor->setSize(juce::jmax(0, area.getWidth() - scrollbarWidth),
                            juce::jmax(minimumEditorHeight, area.getHeight()));
        }
    }

    void paint(juce::Graphics& graphics) override { graphics.fillAll(juce::Colour(0xff161d27)); }

    void stopAudio(bool releaseJavaConnection = true) {
        ++permissionRequest;
#if LIVEWDF_ANDROID_USB
        closeDirectUsb();
#endif
        deviceManager.removeAudioCallback(&player);
        deviceManager.closeAudioDevice();
        player.setProcessor(nullptr);
        callActivity("allowScreenTimeout");
        if (releaseJavaConnection)
            callActivity("releaseUsbConnection");
        showStatus("Audio stopped");
        // The playing mode shows as the selected button.
        for (auto* button : {&androidAudio, &usbAudio})
            button->setToggleState(false, juce::dontSendNotification);
    }

    void saveSession() {
        juce::MemoryBlock saved;
        processor.getStateInformation(saved);
        if (!saved.isEmpty())
            sessionFile().replaceWithData(saved.getData(), saved.getSize());
    }

    void showStatus(const juce::String& message) {
        status.setText(message, juce::dontSendNotification);
    }

#if LIVEWDF_ANDROID_USB
    juce::String startDirectUsb(int fd, const std::vector<std::uint8_t>& descriptors) {
        stopAudio(false);
        const wdf::android::usb::StreamOptions options{usbOneThread.getToggleState(),
                                                       static_cast<unsigned>(usbAdvance.getSelectedId())};
        if (!directUsb.open(fd, descriptors, 48000, options)) {
            const auto firstError = usbFailure();
            if (!directUsb.open(fd, descriptors, 44100, options))
                return firstError + " (48 and 44.1 kHz tried)";
        }

        const auto format = directUsb.format();
        const auto blockFrames = usbBlockSize.getSelectedId();
        inputChannels = format.inputChannels;
        outputChannels = format.outputChannels;
        usbSampleRate = format.sampleRate;
        testTonePosition = format.sampleRate / 4;
        const int channels = std::min(2u, outputChannels);
        if (channels == 0) {
            directUsb.close();
            return "The USB interface has no playback channels";
        }

        const auto layout = juce::AudioChannelSet::canonicalChannelSet(channels);
        auto buses = processor.getBusesLayout();
        buses.inputBuses.fill(juce::AudioChannelSet::disabled());
        buses.getChannelSet(true, 0) = layout;
        buses.getChannelSet(false, 0) = layout;
        if (!processor.setBusesLayout(buses)) {
            directUsb.close();
            return "The processor could not use this USB channel layout (" + juce::String(inputChannels) + " in / "
                   + juce::String(outputChannels) + " out, " + juce::String(format.sampleRate) + " Hz)";
        }

        usbBuffer.setSize(channels, blockFrames);
        usbMidi.ensureSize(256);
        processor.setRateAndBufferSizeDetails(format.sampleRate, blockFrames);
        processor.prepareToPlay(format.sampleRate, blockFrames);
        lateDspBlocks.store(0, std::memory_order_relaxed);
        heardIncidents = 0;
        usbPriority.setText({}, juce::dontSendNotification);
        usbDiagnostics.setText({}, juce::dontSendNotification);
        captureDiagnostics.setText({}, juce::dontSendNotification);
        dspDiagnostics.setText({}, juce::dontSendNotification);
        usbPrepared = true;
        if (!directUsb.start(blockFrames, directUsbCallback, this)) {
            const auto message = usbFailure();
            closeDirectUsb();
            return message;
        }

        callActivity("keepScreenOn");
        usbAudio.setToggleState(true, juce::dontSendNotification);
        showStatus(juce::String::fromUTF8("USB direct · ") + juce::String(format.sampleRate) + " Hz · "
                   + juce::String(inputChannels) + " in / " + juce::String(outputChannels) + " out · "
                   + juce::String(blockFrames) + " samples");
        usbBlockSize.setEnabled(false);
        testUsbOutput.setVisible(inputChannels == 0);
        resized();
        return {};
    }
#endif

private:
    static juce::File sessionFile() {
        return juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory)
            .getChildFile("LiveWDF-Standalone.state");
    }

    void requestAndroidAudio() { requestAudio(false); }

    void requestAudio(bool direct) {
        stopAudio();
        showStatus(juce::String::fromUTF8(direct ? "Opening USB audio…" : "Opening Android audio…"));
        const auto request = ++permissionRequest;
        juce::RuntimePermissions::request(juce::RuntimePermissions::recordAudio,
            [safe = juce::Component::SafePointer<StandalonePlayer>(this), request, direct](bool granted) {
                if (safe == nullptr || request != safe->permissionRequest)
                    return;
                if (!granted) {
                    safe->showStatus("Microphone permission is needed to monitor audio");
                    return;
                }
                if (!direct) {
                    safe->startAndroidAudio();
                    return;
                }
                safe->showStatus("Select a USB audio interface");
                if (!callActivity("selectUsbAudio"))
                    safe->showStatus("Could not open the USB device picker");
            });
    }

    void startAndroidAudio() {
        const auto error = deviceManager.initialise(1, 2, nullptr, true);
        auto* device = deviceManager.getCurrentAudioDevice();
        if (error.isNotEmpty() || device == nullptr) {
            showStatus(error.isNotEmpty() ? error : "No Android audio device available");
            return;
        }
        player.setProcessor(&processor);
        deviceManager.addAudioCallback(&player);
        callActivity("keepScreenOn");
        androidAudio.setToggleState(true, juce::dontSendNotification);
        showStatus(device->getTypeName() + " · " + juce::String(device->getCurrentSampleRate(), 0)
                   + " Hz · " + juce::String(device->getCurrentBufferSizeSamples()) + " samples");
    }

    void timerCallback() override {
#if LIVEWDF_ANDROID_USB
        if (incidents.isShowing())
            incidents.list.repaint();
        if (!usbPrepared)
            return;
        if (!directUsb.isRunning()) {
            const auto error = usbFailure();
            stopAudio();
            showStatus(error);
        } else {
            refreshUsbDiagnostics();
        }
#endif
    }

#if LIVEWDF_ANDROID_USB
    void showUsbLog(bool open) {
        usbLog.setVisible(open);
        editorViewport.setVisible(!open);
    }

    juce::String usbFailure() const {
        const auto message = directUsb.lastError();
        return message.empty() ? juce::String{"USB audio stopped"} : juce::String{message};
    }

    // The cores by capacity (read once), the audio thread's allowed cores and where it ran in the last second.
    static juce::String coreLine(const wdf::android::usb::Statistics& counters) {
        static const juce::String capacities = [] {
            juce::StringArray cores;
            for (int cpu = 0; cpu < 32; ++cpu)
                if (const auto file = juce::File("/sys/devices/system/cpu/cpu" + juce::String(cpu) + "/cpu_capacity"); file.existsAsFile())
                    cores.add(juce::String(cpu) + ":" + file.loadFileAsString().trim());
            return cores.joinIntoString(" ");
        }();
        const auto list = [](auto has) {
            juce::StringArray cores;
            for (int cpu = 0; cpu < 32; ++cpu)
                if (has(cpu))
                    cores.add(juce::String(cpu));
            return cores.isEmpty() ? juce::String("-") : cores.joinIntoString(",");
        };
        cpu_set_t allowed;
        CPU_ZERO(&allowed);
        const bool known = counters.audioThread != 0 && sched_getaffinity(counters.audioThread, sizeof(allowed), &allowed) == 0;
        return "Capacity " + capacities + juce::String::fromUTF8(" · audio allowed ")
               + (known ? list([&](int cpu) { return CPU_ISSET(cpu, &allowed) != 0; }) : juce::String("?"))
               + juce::String::fromUTF8(" · ran on ") + list([&](int cpu) { return (counters.audioCores >> cpu & 1u) != 0; });
    }

    // Packets the bus returned with an error (EXDEV / EOVERFLOW / EPROTO or EILSEQ / other) or short, per direction.
    static juce::String busLine(const wdf::android::usb::Statistics& counters) {
        const auto errors = [](const auto& counts) {
            return juce::String(counts[0]) + "/" + juce::String(counts[1]) + "/" + juce::String(counts[2]) + "/" + juce::String(counts[3]);
        };
        return "Bus errors in " + errors(counters.inputErrors) + " out " + errors(counters.outputErrors)
               + juce::String::fromUTF8(" · short in ") + juce::String(counters.shortInput) + " out " + juce::String(counters.shortOutput);
    }

    void refreshUsbDiagnostics() {
        auto events = directUsb.events();
        // Every incident but a packet error is heard as a gap or a splice, so it marks the meter like a late block;
        // incidents within 100 ms of each other are one gap and its cut.
        for (const auto& event : events) {
            if (event.nanos > lastHeardNanos && event.kind != wdf::android::usb::EventKind::packetError) {
                if (event.nanos > lastHeardNanos + 100'000'000) {
                    processor.cpuMeter().miss(0);
                    ++heardIncidents;
                }
                lastHeardNanos = event.nanos;
            }
        }
        if (!usbLog.isVisible() && directUsb.isRunning())
            return;
        const auto counters = directUsb.statistics();
        const auto yes = [](bool realtime, int error) { return realtime ? juce::String("yes") : "no (error " + juce::String(error) + ")"; };
        usbPriority.setText("Realtime USB " + yes(counters.usbRealtime, counters.usbRealtimeError)
                            + " · DSP " + yes(counters.dspRealtime, counters.dspRealtimeError)
                            + " · Nice " + juce::String(counters.usbNice) + " / " + juce::String(counters.dspNice),
                            juce::dontSendNotification);
        const auto helpers = livewdf::RealtimeHint::helpers();
        static const bool capacity = juce::File("/sys/devices/system/cpu/cpu0/cpu_capacity").loadFileAsString().isNotEmpty();
        helperDiagnostics.setText("Cores " + juce::String(livewdf::Calibration::threads()) + " · helpers " + juce::String(helpers.raised)
                                  + " of " + juce::String(helpers.asked) + " raised" + (helpers.error != 0 ? " (errno " + juce::String(helpers.error) + ")" : juce::String())
                                  + " · hint " + (helpers.session ? "yes" : "no") + " · rig threads "
                                  + juce::String(processor.cpuMeter().active.load(std::memory_order_relaxed)) + " · capacity " + (capacity ? "yes" : "no"),
                                  juce::dontSendNotification);
        incidents.header = juce::String("One thread ") + (usbOneThread.getToggleState() ? "on" : "off") + juce::String::fromUTF8(" · ")
                           + usbAdvance.getText() + juce::String::fromUTF8(" · ") + usbAudioCores.getText() + "\n"
                           + usbPriority.getText() + "\n" + helperDiagnostics.getText() + "\n" + coreLine(counters) + "\n" + busLine(counters);
        const auto timing = "Play gaps " + juce::String(counters.playbackRecoveries)
            + " · Slips " + juce::String(counters.slips)
            + " · USB late " + juce::String(counters.usbLate)
            + " · USB errors " + juce::String(counters.packetErrors);
        usbDiagnostics.setText(timing, juce::dontSendNotification);
        dspDiagnostics.setText("Longest DSP " + juce::String(counters.longestDspMicros / 1000.0, 2) + " ms · Late "
                               + juce::String(lateDspBlocks.load(std::memory_order_relaxed) + heardIncidents), juce::dontSendNotification);
        incidents.show(std::move(events));
        const auto capture = "Capture gaps " + juce::String(counters.captureRecoveries)
            + " · Input missing " + juce::String(counters.inputUnderruns)
            + " · Input dropped " + juce::String(counters.inputOverruns);
        captureDiagnostics.setText(capture, juce::dontSendNotification);
    }

    void closeDirectUsb() {
        directUsb.close();
        usbBlockSize.setEnabled(true);
        testToneRequested.store(false, std::memory_order_relaxed);
        if (testUsbOutput.isVisible()) {
            testUsbOutput.setVisible(false);
            resized();
        }
        if (usbPrepared) {
            refreshUsbDiagnostics();
            processor.releaseResources();
            usbPrepared = false;
            resized();
        }
    }

    static void directUsbCallback(void* context, const float* input, float* output, unsigned frames) noexcept {
        auto& app = *static_cast<StandalonePlayer*>(context);
        auto& buffer = app.usbBuffer;
        const auto channels = static_cast<unsigned>(buffer.getNumChannels());
        std::fill_n(output, frames * app.outputChannels, 0.0f);
        if (frames != static_cast<unsigned>(buffer.getNumSamples()))
            return;

        for (unsigned channel = 0; channel < channels; ++channel) {
            auto* target = buffer.getWritePointer(static_cast<int>(channel));
            if (input == nullptr || app.inputChannels == 0) {
                std::fill_n(target, frames, 0.0f);
                continue;
            }
            const unsigned source = std::min(channel, app.inputChannels - 1);
            for (unsigned frame = 0; frame < frames; ++frame)
                target[frame] = input[frame * app.inputChannels + source];
        }

        app.usbMidi.clear();
        const auto began = std::chrono::steady_clock::now();
        app.processor.processBlock(buffer, app.usbMidi);
        const auto elapsed = static_cast<unsigned>(std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - began).count());
        if (std::uint64_t{elapsed} * app.usbSampleRate > std::uint64_t{frames} * 1000000)
            app.lateDspBlocks.fetch_add(1, std::memory_order_relaxed);
        for (unsigned channel = 0; channel < channels; ++channel) {
            const auto* source = buffer.getReadPointer(static_cast<int>(channel));
            for (unsigned frame = 0; frame < frames; ++frame)
                output[frame * app.outputChannels + channel] = source[frame];
        }
        if (app.inputChannels == 0)
            app.renderUsbTestTone(output, frames, channels);
    }

    void renderUsbTestTone(float* output, unsigned frames, unsigned channels) noexcept {
        if (testToneRequested.exchange(false, std::memory_order_relaxed))
            testTonePosition = 0;

        const auto length = usbSampleRate / 4;
        if (testTonePosition >= length)
            return;
        const auto fadeLength = usbSampleRate / 200;
        constexpr auto amplitude = 0.03162278f;
        const auto radiansPerSample = juce::MathConstants<double>::twoPi * 440.0 / usbSampleRate;
        for (unsigned frame = 0; frame < frames && testTonePosition < length; ++frame, ++testTonePosition) {
            const auto edge = std::min(testTonePosition, length - 1 - testTonePosition);
            const auto envelope = static_cast<float>(std::min(edge, fadeLength)) / static_cast<float>(fadeLength);
            const auto value = amplitude * envelope
                             * static_cast<float>(std::sin(testTonePosition * radiansPerSample));
            for (unsigned channel = 0; channel < channels; ++channel)
                output[frame * outputChannels + channel] = value;
        }
    }

    static constexpr int buttonCount = 3;
    wdf::android::usb::Device directUsb;
    juce::AudioBuffer<float> usbBuffer;
    juce::MidiBuffer usbMidi;
    unsigned inputChannels = 0;
    unsigned outputChannels = 0;
    unsigned usbSampleRate = 48000;
    unsigned testTonePosition = 48000 / 4;
    std::atomic<bool> testToneRequested{false};
    std::atomic<unsigned> lateDspBlocks{0};
    unsigned heardIncidents = 0;
    std::uint64_t lastHeardNanos = 0;
    juce::ComboBox usbBlockSize;
    juce::Label usbPriority;
    juce::Label helperDiagnostics;
    juce::Label usbDiagnostics;
    juce::Label captureDiagnostics;
    juce::Label dspDiagnostics;
    // The driver's latest incidents, newest first; kept after the stream stops so a failure can still be read and copied.
    struct Incidents final : juce::Component, juce::ListBoxModel {
        std::vector<wdf::android::usb::Event> events;
        juce::String header;
        juce::ListBox list{"Recent incidents", this};
        juce::TextButton copy{"Copy"};
        Incidents() {
            list.setRowHeight(statusLine);
            list.setColour(juce::ListBox::backgroundColourId, juce::Colours::transparentBlack);
            copy.onClick = [this] {
                juce::StringArray lines(header);
                for (const auto& event : events)
                    lines.add(line(event));
                juce::SystemClipboard::copyTextToClipboard(lines.joinIntoString("\n"));
            };
            addAndMakeVisible(list);
            addAndMakeVisible(copy);
        }
        void show(std::vector<wdf::android::usb::Event> latest) {
            std::reverse(latest.begin(), latest.end());
            events = std::move(latest);
            list.updateContent();
            repaint();
        }
        static juce::String line(const wdf::android::usb::Event& event) {
            static constexpr const char* kinds[] = {"input dropped", "input missing", "DSP late", "USB late", "packet error", "latency shed"};
            const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
            return juce::String(static_cast<double>(now - static_cast<std::int64_t>(event.nanos)) / 1e9, 1) + " s ago · "
                   + kinds[static_cast<size_t>(event.kind)] + " · frames " + juce::String(event.frames) + " · fill "
                   + juce::String(event.fill) + " · DSP " + juce::String(event.dspMicros / 1000.0, 2) + " ms · wake "
                   + juce::String(event.wakeMicros / 1000.0, 2) + " ms · cpu " + juce::String(event.cpuMicros / 1000.0, 2)
                   + " ms · vol " + juce::String(event.voluntary) + " · invol " + juce::String(event.involuntary) + " · core "
                   + juce::String(event.coreBegin) + juce::String::fromUTF8("→") + juce::String(event.coreEnd);
        }
        int getNumRows() override { return static_cast<int>(events.size()); }
        void paintListBoxItem(int row, juce::Graphics& g, int width, int height, bool) override {
            g.setColour(juce::Colour(0xffb8c6d6));
            g.setFont(juce::FontOptions(Ui::smallFont));
            g.drawText(line(events[static_cast<size_t>(row)]), 0, 0, width, height, juce::Justification::centredLeft, true);
        }
        void paint(juce::Graphics& g) override {
            g.setColour(juce::Colour(0xffb8c6d6));
            g.setFont(juce::FontOptions(Ui::bodyFont));
            g.drawText(events.empty() ? "Recent incidents: none" : "Recent incidents", getLocalBounds().removeFromTop(Ui::deviceButton),
                       juce::Justification::centredLeft);
        }
        void resized() override {
            auto area = getLocalBounds();
            copy.setBounds(area.removeFromTop(Ui::deviceButton).removeFromRight(72));
            list.setBounds(area);
        }
    } incidents;
    juce::TextButton testUsbOutput{"Test output"};
    // The buffer and the log button in the editor's settings sheet; the counters and incidents in the log view.
    struct Rows final : juce::Component {
        std::vector<juce::Component*> rows;
        void resized() override {
            auto area = getLocalBounds();
            for (auto* row : rows)
                row->setBounds(row == rows.back() ? area : row == rows.front() ? area.removeFromTop(Ui::deviceButton + Ui::gap).withTrimmedBottom(Ui::gap)
                                                                              : area.removeFromTop(statusLine));
        }
    } usbSettings, usbLog;
    juce::TextButton openUsbLog{"USB log"}, closeUsbLog{"Back"};
    // Test controls: changing either reopens the stream.
    juce::ToggleButton usbOneThread{"One thread"};
    juce::ComboBox usbAdvance;
    juce::ComboBox usbAudioCores;
    bool usbPrepared = false;
#else
    static constexpr int buttonCount = 2;
#endif

    livewdf::editor::UiLookAndFeel lookAndFeel; // the editor's, so the audio row reads like its header
    livewdf::LiveWDFPluginProcessor processor;
    juce::AudioProcessorPlayer player;
    juce::AudioDeviceManager deviceManager;
    std::unique_ptr<juce::AudioProcessorEditor> editor;
    juce::Viewport editorViewport;
    juce::TextButton androidAudio{"Android audio"};
    juce::TextButton usbAudio{"USB direct"};
    juce::TextButton stop{"Stop audio"};
    juce::Label status;
    unsigned permissionRequest = 0;
};

class StandaloneWindow final : public juce::DocumentWindow {
public:
    using juce::DocumentWindow::DocumentWindow;

    void parentSizeChanged() override {
        juce::DocumentWindow::parentSizeChanged();
        if (auto* content = getContentComponent())
            content->resized();
    }
};

class LiveWdfApplication final : public juce::JUCEApplication {
public:
    const juce::String getApplicationName() override { return "LiveWDF"; }
    const juce::String getApplicationVersion() override { return LIVEWDF_VERSION_STRING; }

    void initialise(const juce::String&) override {
        window = std::make_unique<StandaloneWindow>(getApplicationName(), juce::Colours::black, 0);
        player = new StandalonePlayer();
        window->setUsingNativeTitleBar(true);
        window->setFullScreen(true);
        window->setContentOwned(player, false);
        window->setVisible(true);
    }

    void shutdown() override {
        player = nullptr;
        window.reset();
    }

    static StandalonePlayer* activePlayer() {
        auto* app = static_cast<LiveWdfApplication*>(getInstance());
        return app != nullptr ? app->player : nullptr;
    }

private:
    std::unique_ptr<StandaloneWindow> window;
    StandalonePlayer* player = nullptr;
};

}  // namespace

START_JUCE_APPLICATION(LiveWdfApplication)

extern "C" JNIEXPORT void JNICALL
Java_com_yahia_livewdf_LiveWdfActivity_nativeStop(JNIEnv*, jobject) {
    if (auto* player = LiveWdfApplication::activePlayer()) {
        player->stopAudio(false);
        player->saveSession();
    }
}

extern "C" JNIEXPORT void JNICALL
Java_com_yahia_livewdf_LiveWdfActivity_nativeUsbStatus(JNIEnv* env, jobject, jstring message) {
    if (auto* player = LiveWdfApplication::activePlayer())
        player->showStatus(juce::juceString(env, message));
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_yahia_livewdf_LiveWdfActivity_nativeStartUsb(JNIEnv* env, jobject, jint fd, jbyteArray descriptors) {
    juce::String error = "The direct USB backend is unavailable";
#if LIVEWDF_ANDROID_USB
    if (auto* player = LiveWdfApplication::activePlayer(); player != nullptr && descriptors != nullptr) {
        const auto size = env->GetArrayLength(descriptors);
        std::vector<std::uint8_t> bytes(static_cast<std::size_t>(size));
        if (size > 0)
            env->GetByteArrayRegion(descriptors, 0, size, reinterpret_cast<jbyte*>(bytes.data()));
        error = player->startDirectUsb(fd, bytes);
    }
#else
    juce::ignoreUnused(fd, descriptors);
#endif
    return error.isEmpty() ? nullptr : env->NewStringUTF(error.toRawUTF8());
}
