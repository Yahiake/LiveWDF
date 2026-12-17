#include "PrepareLite.h"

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

std::vector<wdf::ProfileSection> missingLites(const wdf::LiveWDFDocument& doc) {
    auto sections = doc.sections();
    // The whole sheet. The fit finds its kind, and a device plays a drive Lite and an eq Lite the same way.
    if (sections.empty()) {
        auto& device = sections.emplace_back();
        device.id = device.type = "drive";
    }
    std::vector<wdf::ProfileSection> missing;
    for (auto section : sections) {
        // An eq section plays the Lite derived from its circuit.
        if (section.type == "eq")
            continue;
        if (!section.detected && (!section.modelFile.empty() || !section.modelInline.empty())
            && (section.fingerprint.empty() || section.fingerprint == doc.sectionFingerprint(section))
            && (section.type == "dynamics" || section.type == "modulation" || doc.sectionSwitchedAsFitted(section)))
            continue;
        // As the document will hold it: what load finds is not saved, so the fingerprint is taken without it.
        section.detected = false;
        section.modelFile.clear(), section.modelInline.clear();
        section.parts.clear(), section.switches.clear(), section.note.clear(), section.when.clear();
        for (const auto& part : doc.components)
            if (part.type == "switch_res" && doc.inSection(part, section)) {
                const auto label = part.properties.find("label");
                section.when[label != part.properties.end() && !label->second.empty() ? label->second : part.id] = wdf::switchResPosition(part);
            }
        section.fingerprint = doc.sectionFingerprint(section);
        missing.push_back(std::move(section));
    }
    return missing;
}

void addLite(wdf::LiveWDFDocument& doc, const wdf::ProfileSection& section) {
    std::erase_if(doc.profileSections, [&](const wdf::ProfileSection& old) { return old.type == section.type && old.when == section.when; });
    doc.profileSections.insert(doc.profileSections.begin(), section);
}

wdf::LiveWDFDocument withCachedLites(const wdf::LiveWDFDocument& doc) {
    auto result = doc;
    for (auto section : missingLites(doc))
        if (const auto text = cacheFile(section).loadFileAsString(); text.isNotEmpty()) {
            section.modelInline = text.toStdString();
            addLite(result, section);
        }
    return result;
}

void PrepareLiteJob::start(const wdf::LiveWDFDocument& doc, int threads) {
    forget();
    const std::lock_guard lock(mutex_);
    targets_ = missingLites(doc);
    progress_ = {"Starting", 0, -1};
    running_ = true;
    thread_ = std::thread([this, doc, threads, targets = targets_] {
        litefit::lowerThreadPriority();
        std::vector<wdf::ProfileSection> fitted;
        std::string outcome;
        for (auto section : targets) {
            auto asked = section;
            if (asked.id == "drive" && doc.profileSections.empty())
                asked.type.clear();
            const auto result = litefit::prepareLite(doc, asked, threads, cancel_, [this](const litefit::Progress& progress) {
                const std::lock_guard progressLock(mutex_);
                progress_ = progress;
            });
            if (cancel_ || result.outcome == litefit::Result::Outcome::cancelled)
                break;
            if (result.outcome == litefit::Result::Outcome::ok) {
                section.modelInline = result.profileJson;
                const auto file = cacheFile(section);
                file.getParentDirectory().createDirectory();
                file.replaceWithText(section.modelInline, false, false, "\n");
                fitted.push_back(section);
                outcome = "Lite ready";
            } else
                outcome = result.outcome == litefit::Result::Outcome::failed ? "Lite failed: Retry" : "No Lite for this kind yet";
        }
        const std::lock_guard doneLock(mutex_);
        if (!cancel_)
            done_ = std::move(fitted), outcome_ = outcome;
        running_ = false;
    });
}

void PrepareLiteJob::forget() {
    cancel_ = true;
    if (thread_.joinable())
        thread_.join();
    cancel_ = false;
    const std::lock_guard lock(mutex_);
    targets_.clear(), done_.clear(), outcome_.clear();
}

bool PrepareLiteJob::stale(const wdf::LiveWDFDocument& doc) const {
    const std::lock_guard lock(mutex_);
    return std::ranges::any_of(targets_, [&](const wdf::ProfileSection& section) { return section.fingerprint != doc.sectionFingerprint(section); });
}

std::vector<wdf::ProfileSection> PrepareLiteJob::take() {
    const std::lock_guard lock(mutex_);
    return running_ ? std::vector<wdf::ProfileSection>() : std::exchange(done_, {});
}

juce::String PrepareLiteJob::text() const {
    const std::lock_guard lock(mutex_);
    if (!running_)
        return outcome_;
    const auto dot = juce::String::fromUTF8(" \xc2\xb7 ");
    return juce::String(progress_.stage) + " " + juce::String(juce::roundToInt(progress_.fraction * 100)) + " %"
        + (progress_.secondsLeft > 0 ? dot + "about " + juce::String(std::max(1, juce::roundToInt(progress_.secondsLeft / 60))) + " min left" : juce::String())
        + dot + "Cancel";
}

}
