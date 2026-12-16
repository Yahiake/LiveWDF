#include "NamPlayer.h"

#include "NAM/get_dsp.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>

// At the file's rate a slot plays exactly what NeuralAmpModelerCore plays, and it refuses a file whose network would
// make core allocate without bound.
int main() {
    std::string weights;
    for (int i = 0; i < 131; ++i)
        weights += (i > 0 ? "," : "") + std::to_string(.3 * std::sin(1.7 * i));
    const auto write = [&](const char* name, const char* dilations) {
        const auto path = std::filesystem::temp_directory_path() / name;
        std::ofstream(path) << R"({"version":"0.5.4","architecture":"WaveNet","sample_rate":48000,"config":{"layers":[)"
            R"({"input_size":1,"condition_size":1,"head_size":2,"channels":3,"kernel_size":3,"dilations":)" << dilations
            << R"(,"activation":"Tanh","gated":false,"head_bias":false},{"input_size":3,"condition_size":1,"head_size":1,)"
               R"("channels":2,"kernel_size":3,"dilations":[8],"activation":"Tanh","gated":false,"head_bias":true}],)"
               R"("head":null,"head_scale":0.02},"weights":[)" << weights << "]}";
        return path;
    };
    const auto tiny = write("livewdf-nam-tiny.nam", "[1,2]"), deep = write("livewdf-nam-deep.nam", "[1,2000000000]");
    livewdf::NamPlayer player(tiny, 48000., 1.);
    const auto reference = nam::get_dsp(tiny);
    reference->Reset(48000., 128);
    bool same = true;
    for (int block = 0; block < 20; ++block) {
        float in[128], ours[128], theirs[128];
        for (int i = 0; i < 128; ++i)
            in[i] = .5f * std::sin(.01f * static_cast<float>(128 * block + i));
        float* input[1] = {in};
        float* output[1] = {theirs};
        reference->process(input, output, 128);
        player.process(in, ours, 128, 1.f, 1.f);
        same = same && std::equal(ours, ours + 128, theirs);
    }
    bool refused = false;
    try {
        livewdf::NamPlayer(deep, 48000., 1.);
    } catch (const std::runtime_error& e) {
        refused = std::printf("%s\n", e.what()) > 0;
    }
    std::filesystem::remove(tiny);
    std::filesystem::remove(deep);
    std::printf("same as core: %d, deep file refused: %d\n", same, refused);
    return same && refused ? 0 : 1;
}
