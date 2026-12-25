#pragma once

// What probing a circuit at load decided, kept in its sheet's `compiled` block so the next load decides the same without
// probing: a compiled-artifact cache like Vulkan's pipeline cache and ccache. A hit is used as is, any other key probes.

#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "spice/Circuit.h"

namespace wdf {

class ProbeCache {
public:
    struct Entry {
        std::string probe, key, decision;
    };

    /// Everything a probe's answer depends on, the engine's own sources included (cmake/EngineHash.cmake). Values count to six
    /// digits, since tapers and fitted supplies end in different last bits per platform; net names and part order follow the
    /// drawing's layout, so they do not count.
    static std::string key(const Circuit& circuit, double fs, size_t input, const std::vector<double>& settings,
                           const std::string& engine = engineHash());
    static std::string engineHash();
    /// The kept decision of `probe` for this circuit, or `screen`'s, which is then kept. A fixed screen always decides anew.
    static std::string decide(const Circuit& circuit, const char* probe, double fs, size_t input,
                              const std::vector<double>& settings, const std::function<std::string()>& screen);

    void add(const std::vector<Entry>& entries);
    std::vector<Entry> entries() const;

    std::string sheetKey;  // LiveWDFDocument::compiledKey() when a refresh wrote the block; --check finds a stale sheet by it

private:
    mutable std::mutex mutex_;
    std::vector<Entry> entries_;  // last used last
};

} // namespace wdf
