#include "VoicePool.h"

#include <algorithm>
#include <cmath>
#include <thread>

namespace livewdf {

VoicePool::Voice::Voice(const Set& s, int index, int number, const std::vector<wdf::Src>& src, double fs)
    : cv(s.doc, src, fs), set(index), out(s.out) {
    if (!s.liteJson.empty()) {
        liteVoice = std::make_unique<voicelite::Voice>();
        liteVoice->load(s.liteJson, fs, number);
        liteOutput.resize(wdf::MidiCv::kMaxBlock);
    }
    if (s.engine) {
        engine = std::make_unique<wdf::Engine>(*s.engine);
        if (s.in >= 0 && s.out >= 0) {
            engine->prepareRoutes(static_cast<size_t>(s.in), s.out, wdf::route::forMode(wdf::route::Mode::previewLive),
                                  true, 0., false, true, nullptr, nullptr);
        }
    } else { // each costs a calculation per sample, played or not
        std::erase_if(cv.ports(), [&](const wdf::MidiCv::Port& port) {
            using Kind = wdf::MidiCv::Kind;
            return (port.kind == Kind::noise && !(liteVoice && liteVoice->reads("noise"))) || port.kind == Kind::dco || port.kind == Kind::sub || port.kind == Kind::white;
        });
    }
    sources.resize(src.size());
    for (size_t i = 0; i < src.size(); ++i)
        sources[i] = src[i].dc;
    for (size_t p = 0; p < cv.ports().size(); ++p)
        if (cv.ports()[p].kind != wdf::MidiCv::Kind::shared)
            feeds.emplace_back(cv.ports()[p].source, static_cast<int>(p));
    output.resize(wdf::MidiCv::kMaxBlock);
    held = s.rest;
}

voicelite::Voice::Part VoicePool::Voice::cover(int n) noexcept {
    for (const auto& [label, position] : liteMoves)
        liteVoice->setKnob(label, position);
    covered = true;
    return liteVoice->part(cv.ports(), liteOutput.data(), n, 0, cv.loudness(), velocityCutoff);
}

void VoicePool::Voice::turn() noexcept {
    if (revision == wanted)
        return;
    revision = wanted;
    if (switched != switchedWanted) {
        switched = switchedWanted;
        engine->setParametersByIndex(pots, varRes, resistors);
    } else {
        engine->setLiveControls(pots, varRes);
    }
}

void VoicePool::Voice::run() noexcept {
    if (capSteps == 0)
        return;
    turn();
    engine->useRoutes(mode);
    engine->capSolve(mode != wdf::route::Mode::accurate);
    engine->setDeadline(cutoff);
    engine->capBlockWork(std::max(0, capSteps));
    const auto n = static_cast<size_t>(samples);
    for (int s = 0; s < samples && !stop.load(std::memory_order_relaxed); ++s) {
        for (size_t j = 0; j < feeds.size(); ++j)
            sources[feeds[j].first] = block[j * n + static_cast<size_t>(s)];
        open(*engine, velocityCutoff * block[feeds.size() * n + static_cast<size_t>(s)]);
        const auto& nodes = engine->step(sources, maxIter, tol);
        if (engine->lastAborted()) {
            aborted.fetch_add(1, std::memory_order_relaxed);
            break;
        }
        output[static_cast<size_t>(s)] = static_cast<float>(nodes[static_cast<size_t>(out)]);
        done.store(s + 1, std::memory_order_release);
    }
}

VoicePool::VoicePool(std::vector<Set> sets, const std::vector<wdf::Src>& sharedSources, const wdf::Engine& sharedEngine, double fs, const std::string& sharedLite)
    : sets_(std::move(sets)), controls_(sets_.size()), lite_(std::ranges::none_of(sets_, [](const Set& set) { return set.engine != nullptr; })),
      easeDecay_(static_cast<float>(std::exp(-4. / (.005 * fs)))) {
    for (size_t k = 0; k < sets_.size(); ++k) {
        auto& set = sets_[k];
        first_.push_back(static_cast<int>(voices_.size()));
        next_.push_back(0);
        sumSources_.push_back(static_cast<size_t>(std::ranges::find(sharedSources, "VOICES_" + std::to_string(k), &wdf::Src::name) - sharedSources.begin()));
        const auto src = set.doc.toCircuit().src;
        for (int v = 0; v < set.spec.count; ++v) {
            auto& voice = *voices_.emplace_back(std::make_unique<Voice>(set, static_cast<int>(k), v, src, fs));
            for (const auto& net : set.spec.in) {
                const auto at = std::ranges::find(src, "SHARED_" + net, &wdf::Src::name);
                const int node = sharedEngine.nodeIndex(net);
                if (at == src.end() || node < 0)
                    continue;
                const auto known = std::ranges::find(sharedNodes_, static_cast<size_t>(node));
                if (known == sharedNodes_.end()) {
                    sharedNodes_.push_back(static_cast<size_t>(node));
                    sharedIn_.emplace_back(wdf::MidiCv::kMaxBlock, 0.f);
                }
                voice.feeds.emplace_back(static_cast<size_t>(at - src.begin()),
                                         -1 - static_cast<int>(std::ranges::find(sharedNodes_, static_cast<size_t>(node)) - sharedNodes_.begin()));
            }
            voice.block.resize((voice.feeds.size() + 1) * wdf::MidiCv::kMaxBlock); // the last column is its loudness
        }
    }
    if (auto shared = std::make_unique<voicelite::Voice>(); lite_ && shared->load(sharedLite, fs)) {
        shared_ = std::move(shared);
        shared_->reset(sets_[0].rest * sets_[0].spec.count);
        for (const auto& send : shared_->sends())
            sent_.push_back(static_cast<size_t>(std::ranges::find(sharedNodes_, static_cast<size_t>(sharedEngine.nodeIndex(send.net))) - sharedNodes_.begin()));
    }
    own_.pool = this;
}

VoicePool::~VoicePool() {
    for (auto& worker : workers_)
        worker->join();
}

void VoicePool::startHelpers(int helpers) {
    const int count = std::min(helpers, static_cast<int>(voices_.size()) - 1);
    for (int i = 0; i < count; ++i) {
        workers_.push_back(std::make_unique<BlockWorker>());
        workers_.back()->start();
        jobs_.push_back({this, {}});
        jobs_.back().share.reserve(voices_.size());
    }
    own_.share.reserve(voices_.size());
    lanes_.reserve(jobs_.size() + 1);
    busy_.assign(workers_.size(), false);
    posted_.assign(workers_.size(), false);
}

void VoicePool::takeControls(Voice& voice) noexcept {
    if (voice.wanted == revision_)
        return;
    const auto& controls = controls_[static_cast<size_t>(voice.set)];
    std::ranges::copy(controls.liteMoves, voice.liteMoves.begin());
    std::ranges::copy(controls.pots, voice.pots.begin());
    std::ranges::copy(controls.varRes, voice.varRes.begin());
    if (voice.switchedWanted != controls.switched)
        std::ranges::copy(controls.resistors, voice.resistors.begin()), voice.switchedWanted = controls.switched;
    voice.wanted = revision_;
}

void VoicePool::settle() {
    for (auto& voice : voices_) {
        takeControls(*voice);
        if (voice->engine)
            voice->turn(), voice->engine->prepareLiveControls();
        if (voice->liteVoice) { // rests where these knobs leave it, or its first note thumps
            for (const auto& [label, position] : voice->liteMoves)
                voice->liteVoice->setKnob(label, position);
            voice->liteVoice->reset();
        }
    }
}

void VoicePool::mapControl(int group, const std::string& label, const std::string& id, bool varRes) {
    for (size_t k = 0; k < sets_.size(); ++k)
        if (const int index = !sets_[k].engine ? -1 : varRes ? sets_[k].engine->varResIndexByName(id) : sets_[k].engine->potIndexByName(id); index >= 0) {
            controls_[k].knobs.emplace_back(group, index, varRes);
            (varRes ? controls_[k].varRes : controls_[k].pots).emplace_back(index, 0.);
            for (auto& voice : voices_)
                if (voice->set == static_cast<int>(k)) {
                    (varRes ? voice->varRes : voice->pots).emplace_back(index, 0.);
                    if (!varRes && voice->liteVoice && label == voice->liteVoice->cutoffLabel())
                        voice->open.pot = index;
                }
        }
}

void VoicePool::mapLiteControl(int group, const std::string& label) {
    for (size_t k = 0; k < sets_.size(); ++k) {
        controls_[k].liteKnobs.emplace_back(group, label);
        controls_[k].liteMoves.emplace_back(label, 0.);
        for (auto& voice : voices_)
            if (voice->set == static_cast<int>(k))
                voice->liteMoves.emplace_back(label, 0.);
    }
}

void VoicePool::mapLiteSwitch(int group, const std::string& label, int throws) {
    if (label == sets_[0].spec.unison)
        unisonGroup_ = group;
    for (auto& set : controls_) {
        set.liteSwitches.emplace_back(group, throws - 1);
        set.liteMoves.emplace_back(label, 0.);
    }
    for (auto& voice : voices_)
        voice->liteMoves.emplace_back(label, 0.);
}

void VoicePool::mapSwitch(int group, const std::vector<std::string>& resistors) {
    for (size_t k = 0; k < sets_.size(); ++k) {
        if (!sets_[k].engine)
            continue;
        std::vector<int> indices;
        for (const auto& name : resistors)
            indices.push_back(sets_[k].engine->resIndexByName(name));
        if (std::ranges::any_of(indices, [](int index) { return index >= 0; })) {
            controls_[k].switches.emplace_back(group, std::move(indices));
            for (const int index : controls_[k].switches.back().second)
                if (index >= 0) {
                    controls_[k].resistors.emplace_back(index, 0.);
                    for (auto& voice : voices_)
                        if (voice->set == static_cast<int>(k))
                            voice->resistors.emplace_back(index, 0.);
                }
        }
    }
}

VoicePool::Voice& VoicePool::pick(size_t set) noexcept {
    const int first = first_[set], count = sets_[set].spec.count;
    const bool rotate = sets_[set].spec.rotate;
    Voice* best = nullptr;
    for (int k = 0; k < count; ++k) {
        auto& voice = *voices_[static_cast<size_t>(first + (rotate ? (next_[set] + k) % count : k))];
        if (voice.note < 0 && (!best || (!rotate && voice.since < best->since)))
            best = &voice;
        if (best && rotate)
            break;
    }
    // Every voice held: the one struck longest ago is taken over, as the hardware assigners do.
    if (!best)
        for (int k = 0; k < count; ++k)
            if (auto& voice = *voices_[static_cast<size_t>(first + k)]; !best || voice.since < best->since)
                best = &voice;
    for (int k = 0; best && k < count; ++k)
        if (voices_[static_cast<size_t>(first + k)].get() == best)
            next_[set] = (k + 1) % count;
    return *best;
}

void VoicePool::turnUnison() noexcept {
    if (std::exchange(unison_, unisonWanted_) == unisonWanted_)
        return;
    static constexpr std::uint8_t off[] = {0xb0, 123, 0};
    for (auto& voice : voices_) // all awake, so that each hears the switch
        voice->cv.play(0, off, 3), voice->cv.setUnison(unison_), voice->note = -1, voice->idle = false, voice->quiet = 0;
    for (std::uint8_t note = 0; note < keys_.size(); ++note)
        if (const std::uint8_t on[] = {0x90, note, keys_[note]}; keys_[note] > 0)
            play(0, on, 3);
}

void VoicePool::play(int offset, const std::uint8_t* bytes, int size) noexcept {
    turnUnison();
    if (size < 2)
        return;
    const int status = bytes[0] & 0xf0, note = bytes[1], velocity = size > 2 ? bytes[2] : 0;
    if (status == 0x80 || status == 0x90)
        keys_[bytes[1] & 0x7f] = static_cast<std::uint8_t>(status == 0x90 ? velocity : 0);
    else if (status == 0xb0 && (note == 120 || note == 123))
        keys_.fill(0);
    // One voice for every note is a mono keyboard, and so is unison: each voice's own MidiCv holds the keys and picks one.
    if ((voices_.size() == 1 || unison_) && sets_[0].spec.notes.empty()) {
        for (auto& voice : voices_) {
            voice->cv.play(offset, bytes, size);
            voice->note = voice->cv.held();
            if (voice->note >= 0)
                voice->idle = false, voice->quiet = 0;
        }
        return;
    }
    if (status == 0x90 && velocity > 0) {
        if (std::ranges::all_of(voices_, [](const auto& v) { return v->note < 0; }))
            for (auto& voice : voices_)
                voice->cv.delayLfo(offset);
        const auto strike = [&](size_t set) {
            const auto same = std::ranges::find_if(voices_, [&](const auto& v) { return v->set == static_cast<int>(set) && v->note == note; });
            auto& voice = same != voices_.end() ? **same : pick(set);
            // A taken-over voice hears the new note before the old one's release, so its gate drops and rises again.
            const int old = voice.note;
            voice.cv.play(offset, bytes, size);
            if (old >= 0 && old != note) {
                const std::uint8_t off[] = {0x80, static_cast<std::uint8_t>(old), 0};
                voice.cv.play(offset, off, 3);
            }
            voice.note = note;
            voice.since = now_ + offset;
            voice.idle = false;
            voice.quiet = 0;
        };
        // A closed hat is also heard by the open one, which it chokes.
        bool claimed = false;
        for (size_t k = 0; k < sets_.size(); ++k)
            if (std::ranges::find(sets_[k].spec.notes, note) != sets_[k].spec.notes.end())
                strike(k), claimed = true;
        for (size_t k = 0; k < sets_.size() && !claimed; ++k)
            if (sets_[k].spec.notes.empty())
                strike(k), claimed = true;
    } else if (status == 0x80 || status == 0x90) {
        for (auto& voice : voices_)
            if (voice->note == note) {
                voice->cv.play(offset, bytes, size);
                voice->note = -1;
                voice->since = now_ + offset;
            }
    } else {
        for (auto& voice : voices_) {
            voice->cv.play(offset, bytes, size);
            if (status == 0xb0 && (note == 120 || note == 123))
                voice->note = -1;
        }
    }
}

void VoicePool::finish(int samples, wdf::MidiCv& sums, std::chrono::steady_clock::time_point cutoff, bool helpers, int capSteps, int maxIter, double tol, wdf::route::Mode mode) noexcept {
    turnUnison();
    const auto n = static_cast<size_t>(samples);
    // A job still running from an earlier block keeps its voices' engines; their Lites play until it returns.
    auto& busy = busy_;
    for (size_t w = 0; w < workers_.size(); ++w)
        if (!(busy[w] = workers_[w]->busy()) && workers_[w]->finished())
            workers_[w]->join();
    const auto frozen = [&](const Voice& voice) {
        for (size_t w = 0; w < workers_.size(); ++w)
            if (busy[w] && std::ranges::find(jobs_[w].share, &voice) != jobs_[w].share.end())
                return true;
        return false;
    };
    own_.share.clear();
    auto& lanes = lanes_;
    lanes.clear();
    for (size_t w = 0; w < jobs_.size(); ++w)
        if (!busy[w]) {
            jobs_[w].share.clear();
            if (helpers)
                lanes.push_back(&jobs_[w]);
        }
    lanes.push_back(&own_);
    sounding_ = 0;
    int engines = 0;
    for (auto& v : voices_) {
        auto& voice = *v;
        if (voice.cv.plug(ext_, samples)) // an open VCA passes it with no key
            voice.idle = false;
        if (voice.idle && voice.ease == 0.f && !voice.engine)
            voice.cv.rest(samples);
        else
            voice.cv.finish(samples);
        if (voice.idle && unison_ && voice.liteVoice)
            voice.liteVoice->rest(samples);
        voice.covered = false;
        if (voice.idle || frozen(voice))
            continue;
        for (size_t j = 0; j < voice.feeds.size(); ++j) {
            const int column = voice.feeds[j].second;
            const float* from = column >= 0 ? voice.cv.ports()[static_cast<size_t>(column)].buffer.data()
                                             : sharedIn_[static_cast<size_t>(-1 - column)].data();
            std::copy_n(from, n, voice.block.begin() + static_cast<std::ptrdiff_t>(j * n));
            if (column < 0) // its Lite reads the shared nets where it reads its other ports
                std::copy_n(from, n, std::ranges::find(voice.cv.ports(), voice.feeds[j].first, &wdf::MidiCv::Port::source)->buffer.begin());
        }
        std::copy_n(voice.cv.loudness(), n, voice.block.begin() + static_cast<std::ptrdiff_t>(voice.feeds.size() * n));
        voice.velocityCutoff = velocityCutoff_;
        takeControls(voice);
        voice.done.store(0, std::memory_order_relaxed);
        voice.stop.store(false, std::memory_order_relaxed);
        // The helpers first, so this thread, which plays the shared part after, takes the smallest share.
        if (voice.engine)
            lanes[static_cast<size_t>(engines++) % lanes.size()]->share.push_back(&voice);
        ++sounding_;
    }
    // The cap counts work per device, so each engine gets it whole; split, ten struck drums could not solve one sample each.
    for (auto* lane : lanes)
        for (auto* voice : lane->share) {
            voice->samples = samples, voice->maxIter = maxIter, voice->tol = tol, voice->cutoff = cutoff, voice->mode = mode;
            voice->capSteps = capSteps;
        }
    auto& posted = posted_;
    for (size_t w = 0; w < workers_.size(); ++w)
        posted[w] = !busy[w] && !jobs_[w].share.empty() && workers_[w]->post(jobs_[w]);
    for (size_t w = 0; w < workers_.size(); ++w)
        if (!busy[w] && !jobs_[w].share.empty() && !posted[w])
            own_.share.insert(own_.share.end(), jobs_[w].share.begin(), jobs_[w].share.end()), jobs_[w].share.clear();
    // Every Lite plays here while the helpers solve, so each voice has its whole block before any engine can be late.
    std::array<voicelite::Voice::Part, 2> parts;
    size_t count = 0;
    const auto play = [&] { voicelite::Voice::play(std::span(parts).first(std::exchange(count, 0)), samples); };
    for (int set = -1; auto& voice : voices_)
        if (voice->liteVoice && !voice->idle) {
            if (count == parts.size() || (count > 0 && voice->set != set))
                play();
            parts[count++] = voice->cover(samples), set = voice->set;
        }
    if (count > 0)
        play();
    own_();
    for (size_t w = 0; w < workers_.size(); ++w) {
        if (!posted[w])
            continue;
        if (workers_[w]->takeBack()) {
            jobs_[w]();
            workers_[w]->join();
            continue;
        }
        while (!workers_[w]->finished() && std::chrono::steady_clock::now() < cutoff)
            waitRelax();
        if (workers_[w]->finished())
            workers_[w]->join();
        else
            for (auto* voice : jobs_[w].share)
                voice->stop.store(true, std::memory_order_relaxed);
    }
    // Sum each set; a voice's samples past what it finished come from its Lite, or hold its last one.
    std::fill_n(liteSum_.begin(), n, 0.);
    for (size_t k = 0; k < sets_.size(); ++k) {
        auto port = std::ranges::find(sums.ports(), sumSources_[k], &wdf::MidiCv::Port::source);
        if (port == sums.ports().end())
            continue;
        float* sum = port->buffer.data();
        std::fill_n(sum, n, 0.f);
        for (auto& v : voices_) {
            auto& voice = *v;
            if (voice.set != static_cast<int>(k))
                continue;
            const bool live = !voice.idle && !frozen(voice), ran = live && voice.engine;
            const int done = ran ? voice.done.load(std::memory_order_acquire) : 0;
            if (voice.idle && voice.ease == 0.f) {
                voice.from = 0;
                for (size_t s = 0; s < n; ++s)
                    sum[s] += voice.held, liteSum_[s] += voice.held;
                continue;
            }
            float lo = voice.held, hi = voice.held;
            const auto levelled = [&, rest = sets_[k].rest](double volts) { return voice.level == 1. ? volts : rest + (volts - rest) * voice.level; };
            for (size_t s = 0; s < n; ++s) {
                voice.level += (1. - velocityLevel_ * (1. - voice.cv.loudness()[s]) - voice.level) * (1. - easeDecay_);
                float x = static_cast<int>(s) < done ? static_cast<float>(levelled(voice.output[s])) : voice.covered ? static_cast<float>(levelled(voice.liteOutput[s])) : voice.held;
                const int from = voice.idle ? 0 : static_cast<int>(s) < done ? 1 : 2;
                if (const int was = std::exchange(voice.from, from); was != from && was != 0 && from != 0)
                    voice.ease = voice.held - x;
                x += voice.ease;
                voice.ease = std::abs(voice.ease) > 1e-9f ? voice.ease * easeDecay_ : 0.f;
                voice.held = x;
                lo = std::min(lo, x), hi = std::max(hi, x);
                sum[s] += x;
                liteSum_[s] += voice.covered ? levelled(voice.liteOutput[s]) : x;
            }
            aborted_ += voice.aborted.exchange(0, std::memory_order_relaxed);
            if (live && voice.note < 0 && (voice.quiet = hi - lo < kQuietVolts ? voice.quiet + samples : 0) >= kQuietSamples)
                voice.idle = true;
        }
    }
    now_ += samples;
}

void VoicePool::playShared(const wdf::MidiCv& sums, double* out, int from, int samples) noexcept {
    if (std::exchange(sharedRevision_, revision_) != revision_)
        for (const auto& [label, position] : controls_[0].liteMoves)
            shared_->setKnob(label, position);
    shared_->process(sums.ports(), out, samples, from);
    for (size_t k = 0; k < sent_.size(); ++k)
        if (sent_[k] < sharedIn_.size())
            std::copy_n(shared_->sends()[k].volts.begin() + from, samples, sharedIn_[sent_[k]].begin() + from);
}

}  // namespace livewdf
