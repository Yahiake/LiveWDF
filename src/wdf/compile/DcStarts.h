#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace wdf::engine {

// Solved DC points by compiled topology, in memory and, once a folder is named,
// on disk: the next compile of a circuit (a knob, a mode, a reload) starts Newton
// from its last answer, so a cold start that needs the source ladder pays once.
struct DcStart {
    std::vector<double> rootV;
    double gmin = 0.0, tol = 1e-14;
};

void keepDcStartsIn(const std::string& utf8Folder);
// While one lives, compiles read and keep starts only among themselves, in memory and by `valued` (the topology with
// its sources' values), so a render repeats bit for bit whatever this process or an earlier one compiled before (Prepare
// Lite's fits).
struct IsolatedDcStarts {
    IsolatedDcStarts();
    ~IsolatedDcStarts();
};
bool findDcStart(std::uint64_t key, std::uint64_t valued, std::size_t roots, DcStart& start);
void keepDcStart(std::uint64_t key, std::uint64_t valued, const DcStart& start);

} // namespace wdf::engine
