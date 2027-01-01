#pragma once

#include "wdf/StateWalk.h"

#include <juce_data_structures/juce_data_structures.h>
#include <juce_dsp/juce_dsp.h>

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <span>
#include <string_view>

namespace livewdf {

struct FactoryImpulse {
    const char* id;
    const char* name;
    const char* file;
    float makeupDb = 0.0f;
};

class OutputEffects {
public:
    OutputEffects();
    ~OutputEffects();

    void prepare(const juce::dsp::ProcessSpec&, float reverbSize);
    /// Builds the cab and echo at their first use, and the reverb at its own, so a device that never plays them holds no
    /// impulses and no loader threads. Off the audio thread; the audio thread takes them at its next block.
    void use(bool reverb = false);
    bool reverbThread = true; // off, the reverb's tail renders on the calling thread
    void release();
    void reclaim();
    void applyReverbSize(float ratio, bool immediate);
    void applyCabinetShape(float tightness, float transparency);

    bool loadImpulse(bool reverb, const juce::File&);
    bool selectFactoryImpulse(bool reverb, juce::StringRef id);
    void resetImpulse(bool reverb);
    juce::String impulseName(bool reverb) const;
    juce::String impulseId(bool reverb) const;
    static std::span<const FactoryImpulse> factoryImpulses(bool reverb) noexcept;
    static juce::String suggestedCabinet(std::string_view circuit);
    static juce::String factoryCredits();
    void save(juce::ValueTree&) const;
    void restore(juce::ValueTree&);

    struct Settings {
        bool cabinet = false;
        float echoLevel = 0.0f, reverbLevel = 0.0f;
        float echoDelayMs = 250.0f, echoFeedback = 0.42f, preDelayMs = 0.0f;
        bool chorus = false;
        float chorusRate = 0.8f, chorusDepth = 0.5f;
        bool tapeEcho = false;
        float echoTone = 1.0f;
        bool pingPong = false, monoChorus = false;
    };
    static constexpr float maxEchoDelayMs = 1500.0f;
    static constexpr float maxPreDelayMs = 250.0f;

    /// The rig plays each part at its own place in the chain, possibly on several threads at once; the cab and reverb
    /// parts are 1 << (unit - cabUnit), and the Delay slot's echo devices play the echo part.
    enum Part { cabinetPart = 1, reverbPart = 2, echoPart = 4, allParts = 7 };
    void process(juce::dsp::AudioBlock<float>, const Settings&, bool offline, int parts = allParts) noexcept;
    void clear(int parts) noexcept;
    /// Before the parts play on their own: takes a new prepared set, once per block.
    void takePending() noexcept;
    double tailSeconds(const Settings&) const noexcept;
    /// Between blocks, on the thread that plays them; `echo` where this plays one. The late reverb is not in the state, so
    /// nothing is kept while it sounds, nor behind a cab too long to play again from its last inputs.
    void walkState(wdf::StateWalk& walk, bool echo);
    bool canSnapshot(const Settings&) const noexcept;

private:
    struct Impulse {
        juce::MemoryBlock wave;
        juce::String name;
        juce::AudioBuffer<float> samples;
        double sampleRate = 0.0;
        juce::String factoryId{};
        float makeupDb = 0.0f;
    };
    struct Prepared;
    struct Cabinet;
    struct PreparedRoom;

    struct CabinetShape {
        float tightness = 0.0f, transparency = 0.0f;
        bool operator==(const CabinetShape&) const = default;
    };
    static juce::AudioBuffer<float> cabinetResponse(const Impulse&, CabinetShape, double rate);
    static Impulse decode(juce::MemoryBlock, const juce::String&, bool flac = false);
    static Impulse factoryImpulse(bool reverb, juce::StringRef id);
    static juce::AudioBuffer<float> atRate(const Impulse&, double rate);
    void publish(std::unique_ptr<Prepared>);
    void setImpulse(bool reverb, Impulse);
    void publishRoom(float ratio);
    void updateTailLengths(int roomFrames = 0);
    void releasePrepared();

    mutable std::mutex setupMutex_;
    Impulse cabinet_, reverb_;
    juce::dsp::ProcessSpec spec_{}, prepared_{};
    bool used_ = false, roomUsed_ = false;
    std::unique_ptr<Prepared> active_;
    std::atomic<Prepared*> pending_{nullptr}, retired_{nullptr};
    std::atomic<PreparedRoom*> pendingRoom_{nullptr}, retiredRoom_{nullptr};
    std::atomic<juce::AudioBuffer<float>*> pendingCabinet_{nullptr}, retiredCabinet_{nullptr};
    CabinetShape cabinetShape_;
    std::uint64_t impulseRevision_ = 0;
    float reverbSize_ = 1.0f, requestedReverbSize_ = 1.0f;
    juce::uint32 reverbSizeChangedAt_ = 0;
    bool reverbSizeFailed_ = false;
    std::atomic<unsigned> cabinetMillis_{2}, reverbMillis_{2500};
};

} // namespace livewdf
