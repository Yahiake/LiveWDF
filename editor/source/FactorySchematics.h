#pragma once

#include <juce_core/juce_core.h>

#include <vector>

namespace livewdf {

/// The factory circuits that ship with the editor and the plugin.
///
/// The repository keeps them as ordinary `.livewdf` files under `schematics/`.
/// An installed binary cannot see that checkout, so the build embeds a zip of
/// the folder and this helper writes it into the application data directory on
/// first use.
///
/// Each version of the contents has its own folder, so two installed builds
/// never replace each other's files, and one no build started for 30 days goes.
/// Older builds share `Documents/LiveWDF/Factory`, which stays theirs.
class FactorySchematics {
public:
    enum class Collection { Amps, Pedals, Studio, Synths, Other };

    struct Preset {
        juce::File file;
        Collection collection;
        juce::String effect;
        bool featured;
    };

    /// This version's folder in the application data directory.
    static juce::File folder();
    /// `Documents/LiveWDF`, where the user's own circuits and rigs are.
    static juce::File userFolder();
    /// A file saved by its path in another version's factory folder, in this version's; any other file as it is.
    static juce::File current(const juce::File& file);

    /// Create the folder and unpack the embedded archive if it is missing or
    /// stale. Safe to call on every launch.
    static juce::Result ensureInstalled();
    /// Install this version at `target` and drop the versions beside it that are no longer used.
    static juce::Result installVersion(const juce::File& target);

    /// Install into a caller-supplied folder. This is the
    /// same operation `ensureInstalled()` performs and exists so tests (and a
    /// future command-line installer) do not have to write to the user's folders.
    static juce::Result ensureInstalledAt(const juce::File& targetFolder);

    /// Classify and sort the installed catalog without reading the circuits.
    static std::vector<Preset> list(const juce::File& root);
    /// A "(DSP)" sheet only names the knobs of a plain-DSP device that the Rig plays, so only the Rig lists one.
    static inline bool listDsp = false;
    /// The Synth app lists only the instruments under `synths/`, and the other apps never list them.
    static inline bool listSynths = false;
    static juce::String collectionName(Collection collection);
};

} // namespace livewdf
