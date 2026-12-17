#include "PrepareLite.h"
#include "LitePool.h"

#include <algorithm>
#include <map>

namespace livewdf {
namespace {

juce::File cacheFile(const wdf::ProfileSection& section) {
    juce::String setting;
    for (const auto& [name, position] : section.when)
        setting << name << '=' << position << '\n';
    return juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory).getChildFile("LiveWDF").getChildFile("Lites")
        .getChildFile(juce::String(section.fingerprint) + "-" + juce::String::toHexString(setting.hashCode64()) + ".lite");
}

}

std::vector<wdf::ProfileSection> missingLites(const wdf::LiveWDFDocument& doc, std::vector<int>* channels) {
    const auto labelOf = [](const wdf::SchematicComponent& part) {
        const auto label = part.properties.find("label");
        return label != part.properties.end() && !label->second.empty() ? label->second : part.id;
    };
    // A switch that gates parts of the preamp or device (a channel, input or version) makes a circuit per position. One such
    // switch moves at a time from where the player has them, so a bright or boost toggle adds no fit; as they sit comes first.
    std::vector<wdf::LiveWDFDocument> settings{doc};
    std::map<std::string, std::string> gates;  // label -> id
    const auto drawn = doc.sections();
    for (const auto& part : doc.components)
        if (const auto gate = part.properties.find("enabledBy"); gate != part.properties.end() && !(part.properties.contains("powerAmp") && part.properties.at("powerAmp") == "1")) {
            const auto sw = std::ranges::find(doc.components, gate->second.substr(gate->second.starts_with('!')), &wdf::SchematicComponent::id);
            if (sw != doc.components.end() && std::ranges::none_of(drawn, [&](const auto& section) { return section.tremolo.sw == sw->id; }))
                gates.emplace(labelOf(*sw), sw->id);
        }
    for (const auto& [label, id] : gates) {
        const auto& sw = *std::ranges::find(doc.components, id, &wdf::SchematicComponent::id);
        for (int position = 0; position < wdf::switchResThrowCount(sw); ++position)
            if (position != wdf::switchResPosition(sw))
                for (auto& part : settings.emplace_back(doc).components)
                    if (part.type == "switch_res" && labelOf(part) == label)
                        part.properties["select"] = std::to_string(position);
    }
    std::vector<wdf::ProfileSection> missing;
    for (size_t channel = 0; channel < settings.size(); ++channel) {
        const auto& setting = settings[channel];
        auto sections = setting.sections();
        // The whole sheet. The fit finds its kind, and a device plays a drive Lite and an eq Lite the same way.
        if (sections.empty()) {
            auto& device = sections.emplace_back();
            device.id = device.type = "drive";
        }
        for (auto section : sections) {
            // An eq section plays the Lite derived from its circuit.
            if (section.type == "eq")
                continue;
            if (!section.detected && (!section.modelFile.empty() || !section.modelInline.empty())
                && (section.fingerprint.empty() || section.fingerprint == setting.sectionFingerprint(section))
                && (section.type == "dynamics" || section.type == "modulation" || setting.sectionSwitchedAsFitted(section)))
                continue;
            // As the document will hold it: what load finds is not saved, so the fingerprint is taken without it.
            section.detected = false;
            section.modelFile.clear(), section.modelInline.clear();
            section.parts.clear(), section.switches.clear(), section.note.clear(), section.when.clear();
            for (const auto& part : setting.components)
                if (part.type == "switch_res" && (setting.inSection(part, section) || (section.type != "power-amp" && gates.contains(labelOf(part)))))
                    section.when[labelOf(part)] = wdf::switchResPosition(part);
            section.fingerprint = setting.sectionFingerprint(section);
            if (std::ranges::any_of(missing, [&](const auto& other) { return other.type == section.type && other.when == section.when; }))
                continue;
            missing.push_back(std::move(section));
            if (channels)
                channels->push_back(static_cast<int>(channel));
        }
    }
    return missing;
}

wdf::LiveWDFDocument withCachedLites(const wdf::LiveWDFDocument& doc) {
    auto result = doc;
    bool added = false;
    for (auto section : missingLites(doc))
        if (const auto text = cacheFile(section).loadFileAsString(); text.isNotEmpty()) {
            section.modelInline = text.toStdString();
            std::erase_if(result.profileSections, [&](const auto& old) { return old.type == section.type && old.when == section.when; });
            result.profileSections.push_back(std::move(section));
            added = true;
        }
    if (!added)
        return result;
    // The first kind plays in the device's or power amp's place, so the kinds keep the order the sheet has them in.
    const auto drawn = doc.sections();
    std::ranges::stable_sort(result.profileSections, {}, [&](const wdf::ProfileSection& section) {
        return std::ranges::find(drawn, section.type, &wdf::ProfileSection::type) - drawn.begin();
    });
    return result;
}

void PrepareLiteJob::start(const wdf::LiveWDFDocument& doc, int threads) {
    forget();
    const std::lock_guard lock(mutex_);
    std::vector<int> channels;
    targets_ = missingLites(doc, &channels);
    progress_ = {"Starting", 0, -1};
    running_ = true;
    thread_ = std::thread([this, doc, threads, targets = targets_, channels] {
        litefit::lowerThreadPriority();
        std::vector<int> ordinal;  // which of the channels fitted each target is, from 1
        for (size_t i = 0; i < channels.size(); ++i)
            ordinal.push_back((i == 0 ? 0 : ordinal.back()) + (i == 0 || channels[i] != channels[i - 1]));
        const int count = ordinal.empty() ? 0 : ordinal.back();
        std::string outcome = "Lite ready";
        for (size_t i = 0; i < targets.size() && !cancel_; ++i) {
            auto section = targets[i], asked = section;
            if (asked.id == "drive" && doc.profileSections.empty())
                asked.type.clear();
            // Each channel's Lite plays as soon as it is fitted, so a cancel keeps the ones done.
            const auto channel = count > 1 ? "channel " + std::to_string(ordinal[i]) + " of " + std::to_string(count) : std::string();
            const auto result = litefit::prepareLite(doc, asked, threads, cancel_, [&](const litefit::Progress& progress) {
                const std::lock_guard progressLock(mutex_);
                progress_ = progress;
                progress_.stage = channel;
            });
            auto fitted = result.outcome;
            if (fitted == litefit::Result::Outcome::ok) {
                section.modelInline = result.profileJson;
                const auto file = cacheFile(section);
                if (file.getParentDirectory().createDirectory().wasOk() && file.replaceWithText(section.modelInline, false, false, "\n")) {
                    const std::lock_guard doneLock(mutex_);
                    done_.push_back(section);
                    continue;
                }
                fitted = litefit::Result::Outcome::failed;  // a full disk or a folder it may not write
            }
            if (fitted != litefit::Result::Outcome::cancelled && outcome == "Lite ready")
                outcome = (fitted == litefit::Result::Outcome::failed ? "Lite failed" : "No Lite for this kind yet")
                    + (channel.empty() ? std::string() : " on " + channel) + (fitted == litefit::Result::Outcome::failed ? ": Retry" : "");
        }
        const std::lock_guard doneLock(mutex_);
        if (!cancel_)
            outcome_ = outcome;
        running_ = false;
    });
}

void PrepareLiteJob::forget() {
    cancel_ = true;
    if (thread_.joinable()) {
        const litefit::MessageThreadWaits waits(cancel_);
        thread_.join();
    }
    cancel_ = false;
    const std::lock_guard lock(mutex_);
    targets_.clear(), outcome_.clear();
}

void PrepareLiteJob::loaded(const wdf::LiveWDFDocument& doc) {
    const std::lock_guard lock(mutex_);
    if (std::ranges::any_of(targets_, [&](const wdf::ProfileSection& section) { return section.fingerprint != doc.sectionFingerprint(section); })) {
        cancel_ = true;
        targets_.clear(), done_.clear(), outcome_.clear();
    }
}

std::vector<wdf::ProfileSection> PrepareLiteJob::take() {
    const std::lock_guard lock(mutex_);
    return std::exchange(done_, {});
}

juce::String PrepareLiteJob::text() const {
    const std::lock_guard lock(mutex_);
    if (!running_ || cancel_)
        return running_ ? "Cancelling" : outcome_;
    const auto dot = juce::String::fromUTF8(" \xc2\xb7 ");
    return "Cancel" + (progress_.stage.empty() ? juce::String() : dot + progress_.stage) + dot + juce::String(juce::roundToInt(progress_.fraction * 100)) + " %"
        + (progress_.secondsLeft > 0 ? dot + juce::String(std::max(1, juce::roundToInt(progress_.secondsLeft / 60))) + " min" : juce::String());
}

}
