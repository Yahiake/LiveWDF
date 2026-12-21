#include "wdf/compile/DcStarts.h"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <unordered_map>

namespace wdf::engine {
namespace {

std::mutex mutex;
std::unordered_map<std::uint64_t, DcStart> starts, isolatedStarts;
std::filesystem::path folder;
int isolated = 0;

std::filesystem::path fileFor(std::uint64_t key) {
    char name[24];
    std::snprintf(name, sizeof name, "%016llx.dc", static_cast<unsigned long long>(key));
    return folder / name;
}

} // namespace

IsolatedDcStarts::IsolatedDcStarts() {
    const std::lock_guard lock(mutex);
    if (isolated++ == 0)
        isolatedStarts.clear();
}

IsolatedDcStarts::~IsolatedDcStarts() {
    const std::lock_guard lock(mutex);
    --isolated;
}

void keepDcStartsIn(const std::string& utf8Folder) {
    const std::lock_guard lock(mutex);
    folder = std::u8string(utf8Folder.begin(), utf8Folder.end());
}

bool findDcStart(std::uint64_t key, std::size_t roots, DcStart& start) {
    const std::lock_guard lock(mutex);
    if (isolated > 0) {
        const auto found = isolatedStarts.find(key);
        return found != isolatedStarts.end() && (start = found->second).rootV.size() == roots;
    }
    if (const auto found = starts.find(key); found != starts.end()) {
        start = found->second;
    } else {
        std::ifstream in(folder.empty() ? std::filesystem::path() : fileFor(key));
        if (!(in >> start.gmin >> start.tol))
            return false;
        for (double v; in >> v;)
            start.rootV.push_back(v);
    }
    return start.rootV.size() == roots;
}

void keepDcStart(std::uint64_t key, const DcStart& start) {
    const std::lock_guard lock(mutex);
    if (isolated > 0) {
        isolatedStarts.emplace(key, start);  // the first answer stays, so which worker solves again cannot change it
        return;
    }
    starts[key] = start;
    if (folder.empty())
        return;
    std::error_code error;
    std::filesystem::create_directories(folder, error);
    const auto file = fileFor(key);
    auto partial = file;
    partial += ".part";
    {
        std::ofstream out(partial);
        out.precision(17);
        out << start.gmin << ' ' << start.tol;
        for (const double v : start.rootV)
            out << ' ' << v;
    }
    std::filesystem::rename(partial, file, error);
}

} // namespace wdf::engine
