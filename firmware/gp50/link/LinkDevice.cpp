#include "LinkDevice.h"

#include "FactorySchematics.h"
#include "Fonts.h"
#include "PluginProcessor.h"
#include "UiLookAndFeel.h"
#include "gui/glow/LoadGlyphs.h"
#include "gui/glow/SchematicConstants.h"
#include "lite_export.h"
#include "rig_budget.h"

#include <juce_cryptography/juce_cryptography.h>

#include <cstring>

namespace livewdf {

namespace {

namespace Ui = editor::Ui;

juce::String statusText(int status) {
    static constexpr const char* texts[] = {"ok", "unknown command", "bad argument", "busy", "no space on the pedal",
                                            "checksum mismatch", "wrong engine version", "changed on the pedal meanwhile",
                                            "over the DSP budget", "not found", "flash error", "in use by a patch",
                                            "another protocol version"};
    return status == gp50::linkLost ? "link lost" : status == gp50::timedOut ? "no answer"
         : status >= 0 && status < static_cast<int>(std::size(texts)) ? texts[status] : "error " + juce::String(status);
}

juce::String fixedName(const uint8_t* bytes) {
    return juce::String::fromUTF8(reinterpret_cast<const char*>(bytes), static_cast<int>(strnlen(reinterpret_cast<const char*>(bytes), GP50_NAME_BYTES)));
}

juce::String kilo(uint32_t cycles) { return juce::String(juce::roundToInt(cycles / 1000.0)) + "k"; }

std::unique_ptr<gp50::Transport> transportFor(const juce::String& target) {
    return target.startsWith("/") ? gp50::serialTransport(target.toStdString())
                                  : gp50::socketTransport(target.upToLastOccurrenceOf(":", false, false).toStdString(),
                                                          target.fromLastOccurrenceOf(":", false, false).getIntValue());
}

void readBudget(LinkDevice::View& view, std::span<const uint8_t> r) {
    if (r.size() < 29)
        return;
    view.limit = gp50_get32(&r[1]);
    view.total = gp50_get32(&r[9]);
    view.last = gp50_get32(&r[13]);
    view.ram = gp50_get32(&r[21]);
    view.ramLimit = gp50_get32(&r[25]);
    for (size_t s = 0; s < r[0] && s < view.slots.size() && 37 + 8 * s <= r.size(); ++s) {
        view.slots[s].last = gp50_get32(&r[29 + 8 * s]);
        view.slots[s].worst = gp50_get32(&r[33 + 8 * s]);
    }
}

} // namespace

LinkDevice::LinkDevice(LiveWDFPluginProcessor& rig, std::function<juce::String(int)> blockName)
    : rig_(rig), blockName_(std::move(blockName)), thread_([this] { run(); }) {
    startTimerHz(20);
}

LinkDevice::~LinkDevice() {
    {
        const std::lock_guard lock(mutex_);
        quit_ = true;
    }
    wake_.notify_all();
    thread_.join();
}

LinkDevice::View LinkDevice::view() const {
    const std::lock_guard lock(mutex_);
    return view_;
}

juce::StringArray LinkDevice::targets() {
    juce::StringArray targets{simulator};
    for (const auto& port : gp50::serialPorts())
        targets.add(port);
    return targets;
}

void LinkDevice::connect(const juce::String& target) {
    {
        const std::lock_guard lock(mutex_);
        target_ = view_.target = target;
        view_.refusal.clear();
    }
    wake_.notify_all();
}

void LinkDevice::disconnect() {
    {
        const std::lock_guard lock(mutex_);
        target_.clear();
        jobs_.clear();
        view_ = {};
    }
    wake_.notify_all();
}

void LinkDevice::queue(Job job) {
    {
        const std::lock_guard lock(mutex_);
        jobs_.push_back(std::move(job));
    }
    wake_.notify_all();
}

void LinkDevice::pick(int slot, int model) {
    queue([this, slot, model](gp50::Client& client) {
        Model chosen;
        update([&](View& v) { chosen = model >= 0 && model < static_cast<int>(v.models.size()) ? v.models[static_cast<size_t>(model)] : Model{}; });
        std::array<uint8_t, 2 + GP50_KEY_BYTES> args{GP50_SLOT_DEVICE, static_cast<uint8_t>(slot)};
        std::ranges::copy(chosen.key, args.begin() + 2);
        std::vector<uint8_t> r;
        const int status = client.call(GP50_SLOT, args, &r);
        if (status < 0)
            return status != gp50::linkLost;
        update([&](View& v) {
            v.refusal.clear();
            if (status == GP50_OVER_BUDGET && r.size() >= 22)
                v.refusal = gp50_get32(&r[14]) > gp50_get32(&r[18])
                    ? chosen.name + " refused: its " + juce::String(gp50_get32(&r[2]) / 1024) + " KB would need "
                          + juce::String(gp50_get32(&r[14]) / 1024) + " KB of the " + juce::String(gp50_get32(&r[18]) / 1024) + " KB DSP RAM"
                    : chosen.name + " does not fit: it needs " + kilo(gp50_get32(&r[2])) + " cycles and "
                          + kilo(gp50_get32(&r[10]) - std::min(gp50_get32(&r[10]), gp50_get32(&r[6]) - gp50_get32(&r[2])))
                          + " are left after the rest of the rig and the pedal's effects";
            else if (status != GP50_OK)
                v.refusal = "Refused: " + statusText(status);
            ++v.version;
        });
        return true;
    });
}

void LinkDevice::setOn(int slot, bool on) {
    queue([slot, on](gp50::Client& client) {
        return client.call(GP50_SLOT, std::array<uint8_t, 3>{GP50_SLOT_ON, static_cast<uint8_t>(slot), on}) != gp50::linkLost;
    });
}

void LinkDevice::loadPatch(int index) {
    queue([this, index](gp50::Client& client) {
        const int status = client.call(GP50_LOAD_PATCH, std::array<uint8_t, 1>{static_cast<uint8_t>(index)});
        update([&](View& v) {
            v.refusal = status == GP50_OK || status < 0 ? juce::String()
                : v.patches[index] + " refused: " + statusText(status);
        });
        return status != gp50::linkLost;
    });
}

std::vector<LinkDevice::Blob> LinkDevice::exportRig() const {
    std::vector<Blob> blobs;
    const int rate = view().rate;
    for (const int unit : rig_.chainOrder()) {
        if (unit >= chain::cabUnit || !rig_.slot(unit).hasCircuit())
            continue;
        auto& slot = rig_.slot(unit);
        const auto& doc = slot.getCurrentDocument();
        auto sections = doc.sections();
        std::erase_if(sections, [&](const wdf::ProfileSection& s) {
            return s.detected || !(s.fingerprint.empty() || s.fingerprint == doc.sectionFingerprint(s));
        });
        std::ranges::stable_partition(sections, [](const auto& s) { return s.type == "preamp"; });
        const auto groups = wdf::potControlGroups(doc);
        for (const auto& section : sections) {
            const auto json = !section.modelInline.empty() ? section.modelInline
                : FactorySchematics::folder().getChildFile("power-profiles").getChildFile(section.modelFile).loadFileAsString().toStdString();
            auto bytes = exportLite(json, rate);
            if (bytes.empty())
                continue;
            Blob blob;
            const juce::SHA256 hash(bytes.data(), bytes.size());
            std::memcpy(blob.key.data(), hash.getRawData().getData(), GP50_KEY_BYTES);
            const auto suffix = section.type == "preamp" ? " pre" : section.type == "power-amp" ? " power" : "";
            const auto room = GP50_NAME_BYTES - static_cast<int>(std::strlen(suffix));
            const auto name = blockName_(unit);
            blob.name = (name.length() <= room ? name : name.substring(0, room + 1).upToLastOccurrenceOf(" ", false, false)).trimEnd() + suffix;
            wdf::json::Value root;
            std::string error;
            wdf::json::Value::parse(json, root, error);
            for (const auto& knob : root["knobs"].arrVal) {
                const auto group = std::ranges::find(groups, knob["name"].strVal, &wdf::LiveControlGroup::name);
                blob.knobs.push_back(group == groups.end() ? nullptr
                    : dynamic_cast<juce::RangedAudioParameter*>(slot.knobParameters().getParameter(
                          slot.potParameterId(static_cast<int>(group - groups.begin())))));
            }
            blob.bytes = std::move(bytes);
            blobs.push_back(std::move(blob));
        }
    }
    return blobs;
}

void LinkDevice::sendRig() {
    auto blobs = exportRig();
    if (blobs.empty() || blobs.size() > GP50_SLOTS_MAX) {
        update([&](View& v) {
            v.refusal = blobs.empty() ? "Nothing in this rig has a Lite the pedal can play" : "The pedal holds at most 8 Lites";
        });
        return;
    }
    gp50_patch patch{};
    std::memcpy(patch.name, "Rig", 3);
    for (const auto& blob : blobs) {
        auto& slot = patch.slot[patch.slots++];
        std::ranges::copy(blob.key, slot.key);
        slot.on = 1;
        slot.knobs = static_cast<uint8_t>(std::min<size_t>(blob.knobs.size(), GP50_KNOBS_MAX));
        for (int k = 0; k < slot.knobs; ++k)
            slot.knob[k] = static_cast<int16_t>(blob.knobs[static_cast<size_t>(k)] != nullptr
                ? juce::roundToInt(blob.knobs[static_cast<size_t>(k)]->getValue() * GP50_KNOB_FULL) : GP50_KNOB_FULL / 2);
        knobMap_[blob.key] = blob.knobs;
    }
    mappedVersion_ = -1;
    update([](View& v) { v.upload = 0; v.refusal.clear(); v.message = "Exporting the rig"; });
    queue([this, blobs = std::move(blobs), patch](gp50::Client& client) {
        const auto has = [this](const Key& key) {
            const std::lock_guard lock(mutex_);
            return std::ranges::any_of(view_.models, [&](const Model& m) { return m.key == key; });
        };
        size_t total = 0, done = 0;
        for (const auto& blob : blobs)
            total += has(blob.key) ? 0 : blob.bytes.size();
        for (const auto& blob : blobs) {
            if (has(blob.key))
                continue;
            update([&](View& v) { v.message = "Sending " + blob.name; });
            const int status = client.upload(GP50_KIND_LITE, blob.bytes, blob.key, static_cast<uint8_t>(blob.knobs.size()),
                blob.name.toStdString(), [&](uint32_t sent, uint32_t) { update([&](View& v) { v.upload = double(done + sent) / double(std::max<size_t>(total, 1)); }); });
            if (status == gp50::linkLost)
                return false;
            if (status != GP50_OK) {
                update([&](View& v) { v.upload = -1; v.message.clear(); v.refusal = blob.name + " not sent: " + statusText(status); });
                return true;
            }
            done += blob.bytes.size();
        }
        View check;
        if (!readCatalog(client, check))
            return false;
        update([&](View& v) { v.models = check.models; ++v.version; v.message = "Verified, switching"; });
        uint8_t bytes[GP50_PATCH_BYTES_MAX];
        const auto length = gp50_patch_encode(&patch, bytes);
        const std::array<uint8_t, GP50_KEY_BYTES> key{'R', 'i', 'g'};
        for (int attempt = 0; attempt < 2; ++attempt) {
            uint8_t sid = 0;
            if (const int status = client.upload(GP50_KIND_PATCH, std::span(bytes, length), key, 0, "Rig", {}, &sid); status != GP50_OK)
                return status != gp50::linkLost;
            std::array<uint8_t, 4> args{GP50_EDIT_BUFFER, 0, 0, sid};
            update([&](View& v) { gp50_put16(&args[1], static_cast<uint16_t>(v.revision)); });
            std::vector<uint8_t> r;
            const int status = client.call(GP50_WRITE_PATCH, args, &r, 1000);
            if (status == gp50::linkLost)
                return false;
            if (status == GP50_STALE && attempt == 0 && readEdit(client))
                continue;
            update([&](View& v) {
                v.upload = -1;
                v.message = status == GP50_OK ? "This rig plays on the pedal" : juce::String();
                v.refusal = status == GP50_OVER_BUDGET && r.size() >= 18
                    ? "Sent and verified, but not switched: this rig needs " + kilo(gp50_get32(&r[2])) + " cycles and the pedal has "
                          + kilo(gp50_get32(&r[6])) + " left after its effects"
                    : status == GP50_OK ? juce::String() : "Not switched: " + statusText(status);
            });
            return true;
        }
        return true;
    });
}

bool LinkDevice::readCatalog(gp50::Client& client, View& into) {
    into.models.clear();
    for (uint16_t first = 0;;) {
        std::vector<uint8_t> r;
        if (client.call(GP50_CATALOG, std::array<uint8_t, 2>{static_cast<uint8_t>(first), static_cast<uint8_t>(first >> 8)}, &r) != GP50_OK || r.size() < 5)
            return false;
        for (size_t i = 0, at = 5; i < r[4] && at + 35 <= r.size(); ++i, at += 35) {
            Model m;
            std::copy_n(&r[at], GP50_KEY_BYTES, m.key.begin());
            m.knobs = r[at + 9];
            m.user = r[at + 10] != 0;
            m.cycles = gp50_get32(&r[at + 11]);
            m.ram = gp50_get32(&r[at + 15]);
            m.name = fixedName(&r[at + 19]);
            into.models.push_back(m);
        }
        first = static_cast<uint16_t>(first + r[4]);
        if (r[4] == 0 || first >= gp50_get16(&r[0]))
            return true;
    }
}

bool LinkDevice::readEdit(gp50::Client& client) {
    std::vector<uint8_t> bytes;
    for (uint16_t offset = 0;;) {
        std::vector<uint8_t> r;
        if (client.call(GP50_READ_PATCH, std::array<uint8_t, 3>{GP50_EDIT_BUFFER, static_cast<uint8_t>(offset), static_cast<uint8_t>(offset >> 8)}, &r) != GP50_OK
            || r.size() < 5)
            return false;
        bytes.insert(bytes.end(), r.begin() + 5, r.end());
        offset = static_cast<uint16_t>(bytes.size());
        if (r.size() == 5 || offset >= gp50_get16(&r[1]))
            break;
    }
    gp50_patch patch;
    if (gp50_patch_decode(&patch, bytes.data(), bytes.size()) != GP50_OK)
        return false;
    std::vector<uint8_t> budget;
    const bool hasBudget = client.call(GP50_BUDGET, {}, &budget) == GP50_OK;
    update([&](View& v) {
        v.revision = patch.revision;
        v.slots.clear();
        for (int s = 0; s < patch.slots; ++s) {
            Slot slot;
            std::ranges::copy(patch.slot[s].key, slot.key.begin());
            slot.on = patch.slot[s].on != 0;
            slot.knobs.assign(patch.slot[s].knob, patch.slot[s].knob + patch.slot[s].knobs);
            v.slots.push_back(slot);
        }
        if (hasBudget)
            readBudget(v, budget);
        ++v.version;
    });
    return true;
}

bool LinkDevice::snapshot(gp50::Client& client) {
    std::vector<uint8_t> r;
    if (client.call(GP50_HELLO, std::array<uint8_t, 2>{GP50_PROTO_MAJOR, GP50_PROTO_MINOR}, &r) != GP50_OK || r.size() < 68)
        return false;
    View fresh;
    for (uint8_t first = 0;;) {
        std::vector<uint8_t> p;
        if (client.call(GP50_PATCHES, std::array<uint8_t, 1>{first}, &p) != GP50_OK || p.size() < 3)
            return false;
        for (size_t i = 0, at = 3; i < p[2] && at + 19 <= p.size(); ++i, at += 19)
            fresh.patches.add(fixedName(&p[at + 3]));
        first = static_cast<uint8_t>(first + p[2]);
        if (p[2] == 0 || first >= p[0])
            break;
    }
    if (!readCatalog(client, fresh))
        return false;
    const uint32_t fw = gp50_get32(&r[6]);
    update([&](View& v) {
        v.device = fixedName(&r[44]) + ", firmware " + juce::String(fw >> 16 & 0xFF) + "." + juce::String(fw >> 8 & 0xFF) + "."
                 + juce::String(fw & 0xFF) + ", protocol " + juce::String(r[0]) + "." + juce::String(r[1])
                 + (gp50_get32(&r[2]) & 0x80000000u ? " (simulated)" : "");
        v.rate = static_cast<int>(gp50_get32(&r[20]));
        v.block = gp50_get32(&r[14]);
        v.reserve = gp50_get32(&r[60]);
        v.ramLimit = gp50_get32(&r[64]);
        v.models = fresh.models;
        v.patches = fresh.patches;
    });
    return readEdit(client) && client.call(GP50_SUBSCRIBE, std::array<uint8_t, 3>{100, 0, GP50_SUB_BUDGET | GP50_SUB_CHANGES | GP50_SUB_ERRORS}) == GP50_OK;
}

void LinkDevice::onEvent(uint8_t cmd, std::span<const uint8_t> body) {
    if (cmd == GP50_BUDGET) {
        update([&](View& v) { readBudget(v, body); });
    } else if (cmd == GP50_CHANGED && body.size() >= 5 && body[0] == GP50_CHANGED_KNOB) {
        const KnobMove move{body[1], body[2], static_cast<int16_t>(gp50_get16(&body[3]))};
        update([&](View& v) {
            if (move.slot < static_cast<int>(v.slots.size()) && move.knob < static_cast<int>(v.slots[static_cast<size_t>(move.slot)].knobs.size()))
                v.slots[static_cast<size_t>(move.slot)].knobs[static_cast<size_t>(move.knob)] = static_cast<int16_t>(move.value);
        });
        const auto scope = knobsInFifo_.write(1);
        if (scope.blockSize1 > 0)
            knobsIn_[static_cast<size_t>(scope.startIndex1)] = move;
    } else if (cmd == GP50_CHANGED && !body.empty()) {
        {
            const std::lock_guard lock(mutex_);
            editChanged_ = true;
        }
        wake_.notify_all();
    }
}

void LinkDevice::run() {
    juce::Thread::setCurrentThreadName("GP-50 link");
    std::unique_lock lock(mutex_);
    while (!quit_) {
        wake_.wait(lock, [this] { return quit_ || target_.isNotEmpty(); });
        if (quit_)
            return;
        const auto target = target_;
        const bool resuming = view_.state == State::lost;
        view_.state = resuming ? State::lost : State::connecting;
        view_.message = resuming ? (view_.upload >= 0 ? "Link lost at " + juce::String(juce::roundToInt(view_.upload * 100)) + " % sent: the upload resumes when the pedal answers"
                                                      : "Link lost: reconnecting")
                                 : "Connecting to " + target;
        lock.unlock();
        gp50::Client client(transportFor(target));
        client.onEvent = [this](uint8_t cmd, std::span<const uint8_t> body) { onEvent(cmd, body); };
        const bool linked = client.start() && snapshot(client);
        lock.lock();
        if (linked && target_ == target) {
            view_.state = State::linked;
            view_.message = view_.upload >= 0 ? "Resuming the upload" : "";
        }
        while (linked && client.alive() && !quit_ && target_ == target) {
            const auto knobs = std::exchange(knobsOut_, {});
            const bool edit = std::exchange(editChanged_, false);
            Job job = jobs_.empty() ? Job{} : jobs_.front();
            lock.unlock();
            for (const auto& [id, value] : knobs) {
                std::array<uint8_t, 6> args{};
                gp50_put16(&args[0], static_cast<uint16_t>(0x8000 | id));
                gp50_put32(&args[2], static_cast<uint32_t>(value));
                client.call(GP50_SET, args, nullptr, 300, 1);
            }
            const bool lost = (edit && !readEdit(client) && !client.alive()) || (job && !job(client));
            lock.lock();
            if (lost)
                break;
            if (job && !jobs_.empty())
                jobs_.pop_front();
            if (!job && knobs.empty() && !edit)
                wake_.wait_for(lock, std::chrono::milliseconds(30), [&] { return quit_ || target_ != target || !jobs_.empty() || editChanged_ || !knobsOut_.empty(); });
        }
        lock.unlock();
        client.stop();
        lock.lock();
        if (target_ == target && !quit_) {
            view_.state = linked ? State::lost : view_.state;
            view_.message = linked ? "Link lost: reconnecting" : view_.state == State::lost ? view_.message : "Connecting to " + target + ": no answer, retrying";
            wake_.wait_for(lock, std::chrono::seconds(1), [&] { return quit_ || target_ != target; });
        }
    }
}

void LinkDevice::timerCallback() {
    const auto v = view();
    if (v.version != mappedVersion_) {
        mappedVersion_ = v.version;
        sent_.assign(v.slots.size(), {});
        for (size_t s = 0; s < v.slots.size(); ++s)
            if (const auto found = knobMap_.find(v.slots[s].key); found != knobMap_.end())
                for (auto* parameter : found->second)
                    sent_[s].push_back(parameter != nullptr ? parameter->getValue() : -1.0f);
    }
    const auto in = knobsInFifo_.read(knobsInFifo_.getNumReady());
    in.forEach([&](int i) {
        const auto& move = knobsIn_[static_cast<size_t>(i)];
        if (move.slot >= static_cast<int>(v.slots.size()))
            return;
        if (const auto found = knobMap_.find(v.slots[static_cast<size_t>(move.slot)].key);
            found != knobMap_.end() && move.knob < static_cast<int>(found->second.size()) && found->second[static_cast<size_t>(move.knob)] != nullptr) {
            const float value = static_cast<float>(move.value) / GP50_KNOB_FULL;
            found->second[static_cast<size_t>(move.knob)]->setValueNotifyingHost(value);
            sent_[static_cast<size_t>(move.slot)][static_cast<size_t>(move.knob)] = found->second[static_cast<size_t>(move.knob)]->getValue();
        }
    });
    std::map<int, int> moves;
    for (size_t s = 0; s < sent_.size(); ++s)
        for (size_t k = 0; k < sent_[s].size(); ++k)
            if (auto* parameter = knobMap_[v.slots[s].key][k]; parameter != nullptr && std::abs(parameter->getValue() - sent_[s][k]) > 1.0e-4f) {
                sent_[s][k] = parameter->getValue();
                moves[static_cast<int>(s << 5 | k)] = juce::roundToInt(sent_[s][k] * GP50_KNOB_FULL);
            }
    if (!moves.empty() && v.state == State::linked) {
        {
            const std::lock_guard lock(mutex_);
            for (const auto& [id, value] : moves)
                knobsOut_[id] = value;
        }
        wake_.notify_all();
    }
}

void LinkDevicePanel::Bar::paint(juce::Graphics& g) {
    auto area = getLocalBounds().toFloat();
    if (chip)
        glow::drawChip(g, area.removeFromLeft(area.getHeight()), glow::getColourTextSecondary());
    const auto bar = area.reduced(chip ? 4.0f : 0.0f, 2.0f);
    g.setColour(glow::getColourBorder());
    g.fillRoundedRectangle(bar, 3.0f);
    const auto fill = glow::getColourBudget(share);
    g.setColour(fill);
    g.fillRoundedRectangle(bar.withWidth(bar.getWidth() * std::clamp(share, 0.0f, 1.0f)), 3.0f);
    if (peak > 0.0f) {
        g.setColour(glow::getColourTextPrimary().withAlpha(.85f));
        const float x = bar.getX() + bar.getWidth() * std::clamp(peak, 0.0f, 1.0f);
        g.drawLine(x, bar.getY(), x, bar.getBottom(), 1.5f);
    }
    g.setColour(glow::getColourTextPrimary());
    g.setFont(editor::Fonts::monoSemiBold(11.0f));
    g.drawFittedText(text, bar.reduced(6.0f, 0.0f).toNearestInt(), juce::Justification::centredLeft, 1, 0.8f);
}

LinkDevicePanel::LinkDevicePanel(LinkDevice& link) : link_(link) {
    target_.addItemList(LinkDevice::targets(), 1);
    target_.setTooltip("The pedal over USB, or the simulated pedal (tools/gp50_sim) on this computer. Bluetooth comes later.");
    connect_.onClick = [this] {
        if (link_.view().target.isEmpty())
            link_.connect(target_.getText());
        else
            link_.disconnect();
    };
    send_.onClick = [this] { link_.sendRig(); };
    load_.onClick = [this] {
        if (patches_.getSelectedItemIndex() >= 0)
            link_.loadPatch(patches_.getSelectedItemIndex());
    };
    status_.setFont(editor::Fonts::semiBold(Ui::bodyFont));
    status_.setMinimumHorizontalScale(0.8f);
    refusal_.setColour(juce::Label::textColourId, juce::Colour(0xFFE77870));
    refusal_.setFont(editor::Fonts::semiBold(Ui::bodyFont));
    refusal_.setJustificationType(juce::Justification::topLeft);
    refusal_.setMinimumHorizontalScale(1.0f);
    total_.chip = ram_.chip = true;
    total_.setTooltip("The pedal's DSP time per 64-sample block: every slot's worst case plus I/O and effects, against the 85 % line. The tick is the last block.");
    ram_.setTooltip("DSP RAM the slots' models take");
    patches_.setTextWhenNothingSelected("The pedal's patches");
    for (auto* child : std::initializer_list<juce::Component*>{&target_, &connect_, &status_, &total_, &ram_, &refusal_, &patches_,
                                                             &load_, &send_, &progressBar_})
        addAndMakeVisible(child);
    const auto v = link_.view();
    target_.setText(v.target.isNotEmpty() ? v.target : LinkDevice::targets()[0], juce::dontSendNotification);
    rebuild(v);
    timerCallback();
    startTimerHz(10);
}

void LinkDevicePanel::rebuild(const LinkDevice::View& v) {
    shownVersion_ = v.version;
    rows_.clear();
    const bool linked = v.state == LinkDevice::State::linked;
    // The pedal's own admission rule over this rig with one slot swapped, so the list marks what it would refuse.
    // The pedal's link size and block are unknown here: the 65 % control share stands in (the pedal's own fit,
    // reflected in the reported limit, is the authority).
    const auto fitWith = [&v](size_t slot, const LinkDevice::Model& model) {
        const rig_budget budget{v.block, v.reserve, v.ramLimit, 64u, 0u, 0u};
        std::vector<rig_cost> costs;
        for (size_t s = 0; s < std::max(v.slots.size(), slot + 1); ++s) {
            const auto found = s < v.slots.size() ? std::ranges::find(v.models, v.slots[s].key, &LinkDevice::Model::key) : v.models.end();
            costs.push_back(s == slot ? rig_cost{model.cycles, model.ram, 0u}
                            : found != v.models.end() ? rig_cost{found->cycles, found->ram, 0u} : rig_cost{0, 0, 0});
        }
        return rig_fits(&budget, costs.data(), static_cast<unsigned>(costs.size()));
    };
    for (size_t s = 0; linked && s <= v.slots.size() && s < GP50_SLOTS_MAX; ++s) {
        auto& row = rows_.emplace_back();
        const bool used = s < v.slots.size();
        row.tag.setText(juce::String(s + 1), juce::dontSendNotification);
        row.tag.setJustificationType(juce::Justification::centred);
        row.device.setTextWhenNothingSelected(used ? "Unknown model" : "Add a device...");
        for (size_t m = 0; m < v.models.size(); ++m) {
            const auto fit = fitWith(s, v.models[m]);
            row.device.addItem(v.models[m].name + (v.models[m].user ? "  (yours)" : "") + "  " + kilo(v.models[m].cycles)
                                   + (fit.fits ? "" : fit.total_cycles > fit.limit_cycles ? "  - over by " + kilo(fit.total_cycles - fit.limit_cycles)
                                                                                         : "  - no RAM left"),
                               static_cast<int>(m) + 1);
            if (used && v.models[m].key == v.slots[s].key)
                row.device.setSelectedId(static_cast<int>(m) + 1, juce::dontSendNotification);
        }
        if (used)
            row.device.addItem("Empty the slot", -1 + 1000);
        row.device.onChange = [this, s, &row] {
            const int id = row.device.getSelectedId();
            link_.pick(static_cast<int>(s), id == 999 ? -1 : id - 1);
        };
        row.on.setToggleState(used && v.slots[s].on, juce::dontSendNotification);
        row.on.setTooltip("On or bypassed; its budget stays reserved either way");
        row.on.onClick = [this, s, &row] { link_.setOn(static_cast<int>(s), row.on.getToggleState()); };
        for (auto* child : std::initializer_list<juce::Component*>{&row.tag, &row.device, &row.on, &row.bar})
            addAndMakeVisible(child);
        row.on.setVisible(used);
        row.bar.setVisible(used);
    }
    patches_.clear(juce::dontSendNotification);
    patches_.addItemList(v.patches, 1);
    const int rows = 3 + static_cast<int>(rows_.size()) + (linked ? 3 : 0);
    setSize(420, Ui::gap + rows * (Ui::deviceButton + Ui::gap) + (linked ? 2 * Ui::deviceButton : 0));
    resized();
}

void LinkDevicePanel::timerCallback() {
    const auto v = link_.view();
    if (v.version != shownVersion_ || (v.state == LinkDevice::State::linked) != (rows_.size() > 0))
        rebuild(v);
    const bool linked = v.state == LinkDevice::State::linked;
    connect_.setButtonText(v.target.isEmpty() ? "Connect" : "Disconnect");
    target_.setEnabled(v.target.isEmpty());
    status_.setText(v.state == LinkDevice::State::idle ? "Not connected: choose the pedal's USB port or the simulator"
                    : v.message.isNotEmpty() ? v.message : linked ? v.device : juce::String(), juce::dontSendNotification);
    status_.setColour(juce::Label::textColourId, v.state == LinkDevice::State::lost ? juce::Colour(0xFFE3B85E) : glow::getColourTextPrimary());
    refusal_.setText(v.refusal, juce::dontSendNotification);
    const float limit = static_cast<float>(std::max<uint32_t>(v.limit, 1));
    total_.share = linked ? static_cast<float>(v.total) / limit : 0.0f;
    total_.peak = linked ? static_cast<float>(v.last) / limit : 0.0f;
    total_.text = linked ? "DSP  " + kilo(v.total) + " of " + kilo(v.limit) + " cycles" : "DSP  -";
    ram_.share = linked ? static_cast<float>(v.ram) / static_cast<float>(std::max<uint32_t>(v.ramLimit, 1)) : 0.0f;
    ram_.text = linked ? "RAM  " + juce::String(v.ram / 1024) + " of " + juce::String(v.ramLimit / 1024) + " KB" : "RAM  -";
    for (size_t s = 0; s < rows_.size() && s < v.slots.size(); ++s) {
        rows_[s].bar.share = static_cast<float>(v.slots[s].worst) / limit;
        rows_[s].bar.peak = static_cast<float>(v.slots[s].last) / limit;
        rows_[s].bar.text = kilo(v.slots[s].worst);
        rows_[s].bar.repaint();
    }
    for (auto* child : std::initializer_list<juce::Component*>{&patches_, &load_, &send_, &progressBar_, &refusal_})
        child->setVisible(linked);
    progressBar_.setVisible(linked && v.upload >= 0);
    send_.setEnabled(v.upload < 0);
    progress_ = std::max(0.0, v.upload);
    total_.repaint();
    ram_.repaint();
}

void LinkDevicePanel::resized() {
    auto area = getLocalBounds().reduced(Ui::gap);
    const auto next = [&area](int height = Ui::deviceButton) {
        auto row = area.removeFromTop(height);
        area.removeFromTop(Ui::gap);
        return row;
    };
    auto top = next();
    connect_.setBounds(top.removeFromRight(110));
    top.removeFromRight(Ui::gap);
    target_.setBounds(top);
    status_.setBounds(next());
    auto bars = next();
    ram_.setBounds(bars.removeFromRight(bars.getWidth() * 2 / 5));
    total_.setBounds(bars.withTrimmedRight(Ui::gap));
    for (auto& row : rows_) {
        auto line = next();
        row.tag.setBounds(line.removeFromLeft(24));
        row.bar.setBounds(line.removeFromRight(70).reduced(0, 6));
        row.on.setBounds(line.removeFromRight(36));
        row.device.setBounds(line.withTrimmedLeft(4).withTrimmedRight(Ui::gap));
    }
    refusal_.setBounds(next(2 * Ui::deviceButton - Ui::gap));
    auto patchRow = next();
    load_.setBounds(patchRow.removeFromRight(80));
    patches_.setBounds(patchRow.withTrimmedRight(Ui::gap));
    send_.setBounds(next());
    progressBar_.setBounds(next(Ui::deviceButton / 2 + 4));
}

} // namespace livewdf
