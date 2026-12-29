#pragma once

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>



namespace wdf {

/// Experiment: LIVEWDF_OPAMP_DUMP=<file> writes the joint problem of every sample that took over 8 steps and of every
/// 997th: a header with Z and the device cards, then one line of drive, start, op-amp state and answer per sample.
struct OpAmpDump {
    static const char* path() {
        static const char* p = std::getenv("LIVEWDF_OPAMP_DUMP");
        return p;
    }
    std::FILE* file = nullptr;
    long long samples = 0;
    int written = 0;
    OpAmpDump() = default;
    OpAmpDump(const OpAmpDump&) {}
    OpAmpDump& operator=(const OpAmpDump&) { return *this; }
    ~OpAmpDump() {
        if (file)
            std::fclose(file);
    }
    void row(const std::vector<double>& v) const {
        for (double x : v)
            std::fprintf(file, " %.17g", x);
    }
};

}  // namespace wdf
