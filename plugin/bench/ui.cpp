#include "Bench.h"

#include "DevicePicture.h"
#include "Fonts.h"
#include "source/ChainView.h"

// AndroidStandalone.cpp's frame as the shipped USB build lays it out with USB audio stopped: the segmented audio
// buttons and the status over the editor, which scrolls below 440 in portrait.
struct AndroidFrame final : juce::Component {
    AndroidFrame(juce::Component& editor, juce::BorderSize<int> insets) : editor_(editor), insets_(insets) {
        setLookAndFeel(&lookAndFeel_);
        status_.setColour(juce::Label::textColourId, juce::Colour(0xffb8c6d6));
        status_.setFont(juce::FontOptions(livewdf::editor::Ui::smallFont));
        viewport_.setViewedComponent(&editor_, false);
        viewport_.setScrollBarsShown(true, false);
        for (auto* child : std::initializer_list<juce::Component*>{&audio_, &usb_, &stop_, &status_, &viewport_})
            addAndMakeVisible(child);
    }
    ~AndroidFrame() override { setLookAndFeel(nullptr); }
    void paint(juce::Graphics& g) override { g.fillAll(juce::Colour(0xff161d27)); }
    void resized() override {
        namespace Ui = livewdf::editor::Ui;
        auto area = insets_.subtractedFrom(getLocalBounds());
        const bool wide = area.getWidth() > area.getHeight();
        area.removeFromTop(Ui::gutter);
        auto controls = area.removeFromTop(Ui::globalButton).reduced(Ui::gutter, 0);
        const int buttonWidth = wide ? 120 : (controls.getWidth() - 2 * Ui::gap) / 3;
        for (auto* button : {&audio_, &usb_, &stop_}) {
            button->setBounds(controls.removeFromLeft(button == &stop_ && !wide ? controls.getWidth() : buttonWidth));
            controls.removeFromLeft(Ui::gap);
        }
        if (!wide)
            area.removeFromTop(Ui::gap / 2);
        status_.setBounds(wide ? controls : area.removeFromTop(16).reduced(Ui::gutter, 0));
        viewport_.setBounds(area);
        const int minimum = wide ? 0 : 440;
        const int scrollbar = area.getHeight() < minimum ? viewport_.getScrollBarThickness() : 0;
        editor_.setSize(juce::jmax(0, area.getWidth() - scrollbar), juce::jmax(minimum, area.getHeight()));
    }
    livewdf::editor::UiLookAndFeel lookAndFeel_;
    juce::Component& editor_;
    juce::BorderSize<int> insets_;
    juce::TextButton audio_{"Android audio"}, usb_{"USB direct"}, stop_{"Stop audio"};
    juce::Label status_{{}, "Audio stopped. Connect headphones first."};
    juce::Viewport viewport_;
};

static int uiSnapshot(int argc, char** argv) {
    const auto out = juce::File::getCurrentWorkingDirectory().getChildFile(argv[2]);
    const int width = std::atoi(argv[3]), height = std::atoi(argv[4]);
    float scale = 1.f;
    juce::String preset = "Gilmour Lead", hover;
    int slot = -1, unitPick = 0;
    bool android = false, tuner = false, browse = false, presets = false, routing = false, settings = false;
    double prepareFor = -1;  // --prepare-lite: seconds the fit runs before the snapshot, 0 until it ends
    bool cancelFit = false;
    juce::File thenAmp;  // --then-amp: loaded into the amp block once the fit is over, as picking it does
    juce::BorderSize<int> insets;
    const auto slotNamed = [](const char* name) {
        const auto* titles = livewdf::ChainView::titles;
        return static_cast<int>(std::find_if(titles, titles + livewdf::ChainView::slotCount,
                                             [&](const char* title) { return juce::String(name).toUpperCase() == title; }) - titles);
    };
    for (int i = 5; i < argc; ++i) {
        const std::string flag(argv[i]);
        if (flag == "--android")
            android = true;
        else if (flag == "--tuner")
            tuner = true;
        else if (flag == "--routing")
            routing = true;
        else if (flag == "--settings")
            settings = true;
        else if (flag == "--scale" && i + 1 < argc)
            scale = std::stof(argv[++i]);
        else if (flag == "--rig-preset" && i + 1 < argc)
            preset = argv[++i];
        else if (flag == "--hover" && i + 1 < argc)
            hover = argv[++i];
        else if (flag == "--slot" && i + 1 < argc)
            slot = slotNamed(argv[++i]);
        else if (flag == "--unit-pick" && i + 1 < argc)
            unitPick = std::atoi(argv[++i]);
        else if (flag == "--browse") {
            browse = true;
            if (i + 1 < argc && argv[i + 1][0] != '-')
                slot = slotNamed(argv[++i]);
        } else if (flag == "--presets")
            presets = true;
        else if (flag == "--prepare-lite" && i + 1 < argc)
            prepareFor = std::atof(argv[++i]);
        else if (flag == "--cancel")
            cancelFit = true;
        else if (flag == "--then-amp" && i + 1 < argc)
            thenAmp = juce::File::getCurrentWorkingDirectory().getChildFile(argv[++i]);
        else if (const auto sides = juce::StringArray::fromTokens(i + 1 < argc ? argv[i + 1] : "", ",", "");
                 flag == "--insets" && sides.size() == 4) {
            insets = {sides[0].getIntValue(), sides[1].getIntValue(), sides[2].getIntValue(), sides[3].getIntValue()};
            ++i;
        } else
            slot = livewdf::ChainView::slotCount;
    }
    if (width <= 0 || height <= 0 || slot == livewdf::ChainView::slotCount) {
        std::printf("usage: LiveWDF_PluginBench --ui-snapshot <out.png> <width> <height> [--scale <f>] [--unit-pick <id>] [--rig-preset <name|file.rig>] "
                    "[--slot comp|drive|dist|gate|amp|mod|eq|wah|delay|cab|echo|reverb] [--browse [slot] [--hover <device>]] [--presets] [--tuner] [--routing] [--settings] [--android [--insets top,left,bottom,right]]\n");
        return 1;
    }

    livewdf::LiveWDFPluginProcessor processor;
    processor.prepareToPlay(48000.0, 256);
    const auto rig = juce::File::getCurrentWorkingDirectory().getChildFile(
        preset.endsWith(".rig") ? preset : "schematics/rigs/" + preset + ".rig");
    if (!processor.rigPresetLoad(rig)()) {
        std::printf("cannot load rig preset %s\n", rig.getFullPathName().toRawUTF8());
        return 1;
    }
    livewdf::LiveWDFPluginEditor::compactLayout = android && width < 1000;
    std::unique_ptr<juce::AudioProcessorEditor> editor(processor.createEditorAndMakeActive());
    std::unique_ptr<AndroidFrame> frame = android ? std::make_unique<AndroidFrame>(*editor, insets) : nullptr;
    juce::Component& shown = frame ? static_cast<juce::Component&>(*frame) : *editor;
    shown.setSize(width, height);
    for (auto* child : editor->getChildren())
        if (auto* chain = dynamic_cast<livewdf::ChainView*>(child); chain != nullptr && slot >= 0)
            chain->onSelect(slot);
    // Pages open the way a player opens them: by clicking their button.
    const auto click = [&](auto&& matches) {
        for (auto* child : editor->getChildren())
            if (auto* button = dynamic_cast<juce::Button*>(child); button != nullptr && matches(*button))
                return button->triggerClick();
    };
    if (tuner)
        click([](juce::Button& button) { return button.getButtonText() == "Tuner"; });
    if (presets)
        click([](juce::Button& button) {
            return button.isVisible() && (button.getButtonText() == "Presets" || button.getTooltip().startsWith("Click to play this rig"));
        });
    // A steady A2 seven cents flat, so the open tuner shows a real reading.
    juce::AudioBuffer<float> tone(juce::jmax(processor.getTotalNumInputChannels(), processor.getTotalNumOutputChannels()), 256);
    juce::MidiBuffer midi;
    const double step = 110.0 * std::pow(2.0, -7.0 / 1200.0) / 48000.0;
    double phase = 0.0;

    // The editor's and processor's timers start their own loads on their first ticks, so `loading()` is only
    // trusted after those have had time to run.
    const auto start = juce::Time::getMillisecondCounter();
    bool settled = false;
    // The block's Prepare Lite button, pressed as a player presses it once the rig has loaded, and with --cancel again once the
    // fit has run its seconds; a fit running ends the button's text with "Cancel".
    juce::TextButton* prepare = nullptr;
    double pressedAt = 0, stoppedAfter = -1;
    int stage = prepareFor < 0 ? 3 : 0;  // 1: the fit runs, 2: cancelled, 3: ready for the snapshot
    const auto pressPrepare = [&] {
        for (auto* child : editor->getChildren())
            if (auto* button = dynamic_cast<juce::TextButton*>(child); button != nullptr && button->isVisible() && button->isEnabled()
                && (button->getButtonText() == "Prepare Lite" || button->getButtonText().startsWith("Cancel")))
                (prepare = button)->onClick();
        pressedAt = juce::Time::getMillisecondCounterHiRes();
    };
    juce::TimedCallback poll([&] {
        const auto elapsed = juce::Time::getMillisecondCounter() - start;
        // The unit box's item is picked once the device has loaded, and the reload it starts is waited for too.
        if (unitPick > 0 && elapsed > 2000 && !processor.loading())
            for (auto* child : editor->getChildren())
                if (auto* box = dynamic_cast<juce::ComboBox*>(child); box != nullptr && box->getItemText(4) == "Service...")
                    box->setSelectedId(std::exchange(unitPick, 0), juce::sendNotificationSync);
        for (int block = 0; tuner && block < 19; ++block) {
            for (int i = 0; i < tone.getNumSamples(); ++i, phase += step)
                for (int channel = 0; channel < tone.getNumChannels(); ++channel)
                    tone.setSample(channel, i, .3f * static_cast<float>(std::sin(juce::MathConstants<double>::twoPi * phase)));
            processor.processBlock(tone, midi);
        }
        settled = elapsed > 2000 && unitPick == 0 && !processor.loading();
        const double since = (juce::Time::getMillisecondCounterHiRes() - pressedAt) / 1000;
        const bool running = prepare != nullptr && prepare->getButtonText().contains("Cancel");
        if (settled && stage == 0)
            pressPrepare(), stage = 1;
        else if (stage == 1 && (prepareFor > 0 ? since > prepareFor : since > 1 && !running))
            stage = cancelFit && running ? (pressPrepare(), 2) : (pressedAt = juce::Time::getMillisecondCounterHiRes(), 3);
        else if (stage == 2 && !running)
            stage = 3, stoppedAfter = since;
        else if (stage == 3 && settled && since > 5 && thenAmp != juce::File())
            processor.loadAsync([&processor, file = std::exchange(thenAmp, {})] { return processor.slot(livewdf::chain::ampSlot).loadCircuitFromFile(file); },
                                [&](bool loaded) {
                                    std::printf("second amp %s %s\n", loaded ? "loaded" : "not loaded", processor.lastError().c_str());
                                    pressedAt = juce::Time::getMillisecondCounterHiRes();
                                }),
                pressedAt = 1e300;
        if ((settled && stage == 3 && juce::Time::getMillisecondCounterHiRes() - pressedAt > 3000 && thenAmp == juce::File()) || (stage == 0 && elapsed > 30000))
            juce::MessageManager::getInstance()->stopDispatchLoop();
    });
    poll.startTimer(100);
    juce::MessageManager::getInstance()->runDispatchLoop();
    poll.stopTimer();
    if (prepareFor >= 0)
        std::printf("Prepare Lite: %s, stopped %.1f s after Cancel\n", prepare ? prepare->getButtonText().toRawUTF8() : "no button", stoppedAfter);
    // The routing button shows once the editor has read the chain's jacks.
    for (auto* child : editor->getChildren())
        if (auto* button = dynamic_cast<juce::Button*>(child); routing && button != nullptr && button->isVisible()
            && button->getButtonText().endsWith(" routing")) {
            button->setToggleState(true, juce::dontSendNotification);
            button->onClick();
        }

    // The sheet closes itself when the app is in the background, so it opens only for the snapshot.
    for (auto* child : editor->getChildren())
        if (auto* button = dynamic_cast<juce::Button*>(child); settings && button != nullptr && button->getTooltip() == "Settings")
            button->onClick();
    // The choices open by clicking the device's name: a circuit's the editor handles, the cab's and reverb's their panel.
    const auto now = juce::Time::getCurrentTime();
    const auto press = [&](juce::Component& on, juce::Point<float> at) {
        return juce::MouseEvent(juce::Desktop::getInstance().getMainMouseSource(), at, {}, 0, 0, 0, 0, 0, &on, &on, now, at, now, 1, false);
    };
    const auto named = [](juce::Component* child) {
        auto* name = dynamic_cast<juce::Label*>(child);
        return name != nullptr && name->isVisible() && name->getText().endsWithChar(0x25BE) ? name : nullptr;
    };
    for (auto* child : editor->getChildren()) {
        if (auto* name = named(child); browse && slot < livewdf::ChainView::cab && name != nullptr)
            editor->mouseDown(press(*name, name->getLocalBounds().getCentre().toFloat()));
        for (auto* inner : child->getChildren())
            if (auto* name = named(inner); browse && slot >= livewdf::ChainView::cab && name != nullptr)
                child->mouseUp(press(*child, name->getBounds().getCentre().toFloat()));
    }
    for (auto* child : editor->getChildren())
        if (auto* panel = dynamic_cast<livewdf::editor::PresetLibraryPanel*>(child); panel != nullptr && hover.isNotEmpty())
            for (int row = 0; row < panel->getRowCount(); ++row)
                if (const auto file = panel->getRowFile(row); panel->isRowFile(row) && file.getFileNameWithoutExtension() == hover) {
                    panel->setHovered(row);
                    const auto card = panel->cost(file);
                    std::printf("%s card Lite %.3f Full %.3f, planner", hover.toRawUTF8(), card[0], card[1]);
                    for (const auto& [title, load, own] : panel->chainLoad(&file))
                        std::printf(" %s %.3f (own %.3f)", title.toRawUTF8(), load, own);
                    std::printf("\n");
                }
    const auto image = shown.createComponentSnapshot(shown.getLocalBounds(), true, scale);
    out.deleteFile();
    juce::FileOutputStream stream(out);
    if (!stream.openedOk() || !juce::PNGImageFormat().writeImageToStream(image, stream)) {
        std::printf("cannot write %s\n", out.getFullPathName().toRawUTF8());
        return 1;
    }
    std::printf("%s %dx%d%s\n", out.getFullPathName().toRawUTF8(), image.getWidth(), image.getHeight(),
                settled ? "" : " (loads still running after 30 s)");
    return settled ? 0 : 1;
}

static int deviceSheet(int argc, char** argv) {
    const auto out = juce::File::getCurrentWorkingDirectory().getChildFile(argv[2]);
    juce::StringArray names;
    for (int i = 3; i < argc; ++i)
        names.add(argv[i]);
    if (names.isEmpty())
        names = {"Dan Armstrong Orange Squeezer", "MXR Phase 90 Script", "Boss DS-1A Distortion", "EHX Big Muff Pi Ram's Head Violet",
                 "Dunlop Cry Baby GCB-95", "Boss GE-7 Equalizer", "Fender Deluxe Reverb AB763", "Marshall JCM800 2203",
                 "UREI-1176LN-Rev-D", "Ibanez TS_808", "Pro Co RAT LM308", "Fuzz Face"};
    if (names[0] == "all") {
        names.clear();
        for (const auto& file : juce::File::getCurrentWorkingDirectory().getChildFile("schematics").findChildFiles(juce::File::findFiles, true, "*.livewdf"))
            names.addIfNotAlreadyThere(file.getFileNameWithoutExtension());
        names.sort(true);
    }
    // A few devices get a row each with a phone-size picture; the whole catalogue gets a grid of card-size pairs.
    const bool grid = names.size() > 12;
    const int gap = 20, title = 26, photoW = grid ? 220 : 450, tall = grid ? 160 : 330, columns = grid ? 3 : 1;
    const int cellW = gap + photoW + gap + 150 + (grid ? 0 : gap + 450), rowH = title + tall + gap, rows = (names.size() + columns - 1) / columns;
    juce::Image sheet(juce::Image::RGB, cellW * columns + gap, gap + rowH * rows, true);
    juce::Graphics g(sheet);
    g.fillAll(juce::Colour(0xFF121A20));
    const auto refs = juce::File::getSpecialLocation(juce::File::userHomeDirectory).getChildFile("Documents/livewdf-device-refs");
    for (int i = 0; i < names.size(); ++i) {
        const float x = static_cast<float>(cellW * (i % columns) + gap), y = static_cast<float>(gap + rowH * (i / columns));
        g.setColour(juce::Colour(0xFFEDF3F6));
        g.setFont(livewdf::editor::Fonts::bold(grid ? 13.0f : 16.0f));
        g.drawText(names[i], juce::Rectangle<float>(x, y, static_cast<float>(cellW - gap), 20.0f), juce::Justification::centredLeft);
        const juce::Rectangle<float> photo(x, y + title, photoW, tall);
        juce::Array<juce::File> found;
        refs.findChildFiles(found, juce::File::findFiles, true, names[i] + ".*");
        if (const auto image = found.isEmpty() ? juce::Image() : juce::ImageFileFormat::loadFrom(found[0]); image.isValid())
            g.drawImage(image, photo, juce::RectanglePlacement::centred);
        else
            g.drawText("no reference photo", photo, juce::Justification::centred);
        const juce::Rectangle<float> small(photo.getRight() + gap, y + title, 150.0f, 110.0f), large(small.getRight() + gap, y + title, 450.0f, tall);
        for (const auto& card : grid ? std::vector{small} : std::vector{small, large}) {
            g.setColour(juce::Colour(0xFF1D2A34));
            g.fillRoundedRectangle(card, 9.0f);
            livewdf::editor::DevicePicture::draw(g, card, names[i]);
        }
    }
    out.deleteFile();
    juce::FileOutputStream stream(out);
    if (!stream.openedOk() || !juce::PNGImageFormat().writeImageToStream(sheet, stream)) {
        std::printf("cannot write %s\n", out.getFullPathName().toRawUTF8());
        return 1;
    }
    std::printf("%s %dx%d\n", out.getFullPathName().toRawUTF8(), sheet.getWidth(), sheet.getHeight());
    return 0;
}

namespace {

const BenchCommand commands[] = {
    {"--ui-snapshot", false, 5, std::numeric_limits<int>::max(), [](const juce::File&, int n, char** a) { return uiSnapshot(n, a); }},
    {"--device-sheet", false, 3, std::numeric_limits<int>::max(), [](const juce::File&, int n, char** a) { return deviceSheet(n, a); }},
};

}  // namespace

std::span<const BenchCommand> uiCommands() { return commands; }
