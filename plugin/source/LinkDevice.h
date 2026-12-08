#pragma once

#include "gp50_client.h"

#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_gui_basics/juce_gui_basics.h>

#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <thread>

namespace livewdf {

class LiveWDFPluginProcessor;

/// The Rig's link to a GP-50 (~/Documents/livewdf-design/gp50-link-device.md): one thread owns the connection and
/// makes every call; the panel reads a copy of what the pedal holds. Knob moves from the pedal reach the parameters
/// through a lock-free FIFO drained on the message thread; nothing here runs on the audio thread.
class LinkDevice : private juce::Timer {
public:
    using Key = std::array<uint8_t, GP50_KEY_BYTES>;
    struct Model { Key key{}; juce::String name; int knobs = 0; bool user = false; uint32_t cycles = 0, ram = 0; };
    struct Slot { Key key{}; bool on = true; std::vector<int16_t> knobs; uint32_t last = 0, worst = 0; };
    enum class State { idle, connecting, linked, lost };
    struct View {
        State state = State::idle;
        juce::String target, device, message, refusal;
        std::vector<Model> models;
        juce::StringArray patches;
        std::vector<Slot> slots;
        int revision = 0, rate = 44100, version = 0; // version: bumped when models, patches or slots change
        uint32_t block = 0, reserve = 0, limit = 0, total = 0, last = 0, ram = 0, ramLimit = 0; // from hello and budget
        double upload = -1; // share sent while a rig goes up
    };

    LinkDevice(LiveWDFPluginProcessor& rig, std::function<juce::String(int unit)> blockName);
    ~LinkDevice() override;
    View view() const;
    void connect(const juce::String& target);
    void disconnect();
    void pick(int slot, int model); // model -1 empties the slot
    void setOn(int slot, bool on);
    void loadPatch(int index);
    /// Exports every fitted Lite of the rig, uploads what the pedal lacks, checks it arrived, then plays it there.
    void sendRig();
    static juce::StringArray targets();
    static constexpr const char* simulator = "127.0.0.1:7650";

private:
    struct Blob { Key key{}; juce::String name; std::vector<unsigned char> bytes; std::vector<juce::RangedAudioParameter*> knobs; };
    using Job = std::function<bool(gp50::Client&)>; // false: the link dropped, run it again after reconnecting
    std::vector<Blob> exportRig() const;
    void run();
    bool snapshot(gp50::Client& client);
    bool readEdit(gp50::Client& client);
    bool readCatalog(gp50::Client& client, View& into);
    void onEvent(uint8_t cmd, std::span<const uint8_t> body);
    void queue(Job job);
    void timerCallback() override;
    template <class Change> void update(Change&& change) {
        const std::lock_guard lock(mutex_);
        change(view_);
    }

    LiveWDFPluginProcessor& rig_;
    std::function<juce::String(int)> blockName_;
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    View view_;
    juce::String target_;
    std::deque<Job> jobs_;
    std::map<int, int> knobsOut_; // slot << 5 | knob -> position, coalesced until the link thread sends them
    bool quit_ = false, editChanged_ = false;
    struct KnobMove { int slot, knob, value; };
    std::array<KnobMove, 256> knobsIn_{};
    juce::AbstractFifo knobsInFifo_{256};
    std::map<Key, std::vector<juce::RangedAudioParameter*>> knobMap_; // message thread
    std::vector<std::vector<float>> sent_;                            // message thread
    int mappedVersion_ = -1;
    std::thread thread_;
};

/// The ••• menu's "Link device" sheet: the transport, the pedal's rig with a DSP budget bar per slot and in total,
/// its patches, and sending this rig to it.
class LinkDevicePanel final : public juce::Component, private juce::Timer {
public:
    explicit LinkDevicePanel(LinkDevice& link);
    void resized() override;

private:
    struct Bar final : juce::Component, juce::SettableTooltipClient {
        float share = 0, peak = 0;
        juce::String text;
        bool chip = false;
        void paint(juce::Graphics& g) override;
    };
    struct Row {
        juce::Label tag;
        juce::ComboBox device;
        juce::ToggleButton on;
        Bar bar;
    };
    void timerCallback() override;
    void rebuild(const LinkDevice::View& view);

    LinkDevice& link_;
    juce::ComboBox target_;
    juce::TextButton connect_;
    juce::Label status_, refusal_;
    Bar total_, ram_;
    std::deque<Row> rows_;
    juce::ComboBox patches_;
    juce::TextButton load_{"Load"}, send_{"Send this rig to the pedal"};
    double progress_ = 0;
    juce::ProgressBar progressBar_{progress_};
    int shownVersion_ = -1;
};

} // namespace livewdf
