#pragma once

// What an instrument's own CPU does with its keys before the voices hear them: it holds let-go keys by the sheet's hold
// switch or the sustain pedal (CC 64), and plays the keys that count one at a time as an arpeggio. MIDI goes in with its
// sample offsets and comes out through `send(offset, bytes, size)`, at the same samples whatever the block size.

#include "Document.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>

namespace wdf {

class Keyboard {
public:
    Keyboard() = default;
    Keyboard(const LiveWDFDocument& doc, double sampleRate) : fs_(sampleRate) {
        if (doc.instrument)
            keys_ = doc.instrument->keys;
        setKnob(keys_.rate, .5);
    }

    void setKnob(const std::string& label, double position) noexcept {
        if (label.empty())
            return;
        if (label == keys_.hold)
            button_ = position >= 1.;
        if (label == keys_.arpeggio)
            wanted_ = position >= 1.;
        if (label == keys_.mode)
            mode_ = static_cast<Mode>(std::lround(position));
        if (label == keys_.range)
            octaves_ = static_cast<int>(std::lround(position)) + 1;
        if (label == keys_.rate) {
            // A log slider as the rheostat of an RC clock: the period runs with its ohms.
            const double ohms = (std::pow(10., 1. - position) - 1.) / 9.;
            const double period = (keys_.fastMs + (keys_.slowMs - keys_.fastMs) * ohms) * 1e-3 * fs_;
            if (period != period_)
                next_ = now_ + (next_ - now_) * period / period_;
            period_ = period;
        }
    }

    /// An arpeggio runs, its keys counting as held between its steps too.
    bool running() const noexcept { return running_; }

    /// At a block's start: the switches as they now stand. `heard` is the note a mono synth sounds, or -1.
    template <class Send> void start(int heard, Send&& send) noexcept {
        if (!holding())
            letGo(0, heard, send);
        if (on_ == wanted_)
            return;
        if (on_)
            stop(0, send);
        on_ = wanted_;
        for (int note = 0; note < 128; ++note)
            if (velocity_[index(note)] > 0)
                key(0, note, on_ ? 0 : velocity_[index(note)], send);
        if (on_ && held())
            begin(0);
    }

    /// One raw message at `offset`; messages come in time order.
    template <class Send> void play(int offset, const std::uint8_t* bytes, int size, int heard, Send&& send) noexcept {
        run(offset, send);
        const int status = bytes[0] & 0xf0, data = size > 1 ? bytes[1] & 0x7f : 0, value = size > 2 ? bytes[2] : 0;
        const bool on = status == 0x90 && value > 0, off = status == 0x80 || (status == 0x90 && value == 0);
        if (on) {
            down_[index(data)] = true;
            velocity_[index(data)] = static_cast<std::uint8_t>(value);
        } else if (off) {
            down_[index(data)] = false;
            if (holding())
                return;
            velocity_[index(data)] = 0;
        } else if (status == 0xb0 && (data == 64 || data == 121)) {
            pedal_ = data == 64 && value >= 64; // 121 resets every controller
            if (!holding())
                letGo(offset, heard, send);
        } else if (status == 0xb0 && (data == 120 || data == 123)) {
            velocity_.fill(0), down_.fill(false);
            sounding_ = -1, running_ = false, next_ = INFINITY;
        }
        if (!on_ || !(on || off))
            send(offset, bytes, size);
        else if (!held())
            stop(offset, send);
        else if (next_ == INFINITY)
            begin(offset);
    }

    /// The rest of the block.
    template <class Send> void finish(int samples, Send&& send) noexcept {
        run(samples, send);
        now_ += samples;
    }

private:
    enum class Mode { up, upDown, down };
    static constexpr int kAbove = 1 << 20;
    static size_t index(int note) noexcept { return static_cast<size_t>(note); }
    bool holding() const noexcept { return button_ || pedal_; }
    bool held() const noexcept { return std::ranges::any_of(velocity_, [](auto v) { return v > 0; }); }

    template <class Send> static void key(int offset, int note, int velocity, Send& send) noexcept {
        const std::uint8_t bytes[] = {static_cast<std::uint8_t>(velocity > 0 ? 0x90 : 0x80), static_cast<std::uint8_t>(note), static_cast<std::uint8_t>(velocity)};
        send(offset, bytes, 3);
    }

    /// The first key starts the clock. Its first step waits for the keys struck at the same sample.
    void begin(int offset) noexcept { next_ = now_ + offset, step_ = mode_ == Mode::down ? kAbove : -1, rising_ = true; }

    /// The heard note goes last, so that a mono synth never moves to another note on its way out.
    template <class Send> void letGo(int offset, int heard, Send& send) noexcept {
        const auto release = [&](int note) {
            if (velocity_[index(note)] == 0 || down_[index(note)])
                return;
            velocity_[index(note)] = 0;
            if (!on_)
                key(offset, note, 0, send);
        };
        for (int note = 0; note < 128; ++note)
            if (note != heard)
                release(note);
        if (heard >= 0)
            release(heard);
        if (on_ && !held())
            stop(offset, send);
    }

    template <class Send> void stop(int offset, Send& send) noexcept {
        if (sounding_ >= 0)
            key(offset, sounding_, 0, send);
        sounding_ = -1, running_ = false, next_ = INFINITY;
    }

    /// The steps due before sample `to` of the block.
    template <class Send> void run(int to, Send& send) noexcept {
        for (; std::floor(next_) < now_ + to; next_ += period_) {
            const int offset = static_cast<int>(std::max(std::floor(next_) - now_, 0.));
            step_ = follow();
            if (sounding_ >= 0)
                key(offset, sounding_, 0, send);
            const int played = step_ % 128;
            // Above the keyboard's top the highest octave repeats.
            for (sounding_ = step_ / 128 * 12 + played; sounding_ > keys_.topNote && sounding_ > played;)
                sounding_ -= 12;
            key(offset, sounding_, velocity_[index(played)], send);
            running_ = true;
        }
    }

    /// The step after `step_`, as octave * 128 + key: by pitch within an octave, the octaves after each other, the ends once.
    int follow() noexcept {
        int above = kAbove, below = -1, lowest = kAbove, highest = -1;
        for (int step = 0; step < octaves_ * 128; ++step)
            if (velocity_[index(step % 128)] > 0) {
                lowest = std::min(lowest, step), highest = step;
                if (step > step_)
                    above = std::min(above, step);
                else if (step < step_)
                    below = step;
            }
        if (mode_ == Mode::upDown) {
            if (rising_ ? above == kAbove : below < 0)
                rising_ = !rising_;
            return rising_ ? (above == kAbove ? lowest : above) : (below < 0 ? highest : below);
        }
        return mode_ == Mode::up ? (above == kAbove ? lowest : above) : (below < 0 ? highest : below);
    }

    LiveWDFDocument::Instrument::Keys keys_;
    double fs_ = 48000., period_ = 1., next_ = INFINITY, now_ = 0.; // in samples
    std::array<std::uint8_t, 128> velocity_{}; // of each key that counts: down, or held since it was
    std::array<bool, 128> down_{};
    bool button_ = false, pedal_ = false, on_ = false, wanted_ = false, running_ = false, rising_ = true;
    Mode mode_ = Mode::up;
    int octaves_ = 1, step_ = -1, sounding_ = -1;
};

}  // namespace wdf
