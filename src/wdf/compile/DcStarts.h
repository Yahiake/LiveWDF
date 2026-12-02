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
bool findDcStart(std::uint64_t key, std::size_t roots, DcStart& start);
void keepDcStart(std::uint64_t key, const DcStart& start);

} // namespace wdf::engine
