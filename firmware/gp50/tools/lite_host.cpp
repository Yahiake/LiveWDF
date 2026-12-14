// Host side of the GP-50 model pack: export Lite profiles as device blobs, and play a blob through the same float
// player the pedal runs (the reference its output is checked against).
//   lite_host export RATE OUT_DIR PROFILE.json...   writes OUT_DIR/<stem>.lite, prints "refused <path>" otherwise
//   lite_host play BLOB IN.f32 OUT.f32 [POSITION...]  mono float32 in and out, 64-sample blocks, knobs 0..1
//   lite_host upgrade OUT_DIR BLOB...                 rewrites blobs of the layout before the knob controls were sized
#include "SuperSimplePowerAmp.cpp"
#include "lite_export.h"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <sstream>

int main(int argc, char** argv) {
    const std::string mode = argc > 1 ? argv[1] : "";
    if (mode == "export" || mode == "upgrade") {
        const bool upgrade = mode == "upgrade";
        for (int i = upgrade ? 3 : 4; i < argc; ++i) {
            std::ifstream in(argv[i], std::ios::binary); std::stringstream text; text << in.rdbuf();
            const std::string bytes = text.str();
            const auto blob = upgrade ? livewdf::upgradeLite({bytes.begin(), bytes.end()}) : livewdf::exportLite(bytes, std::atof(argv[2]));
            if (blob.empty()) { std::cout << "refused " << argv[i] << '\n'; continue; }
            std::ofstream(std::filesystem::path(argv[upgrade ? 2 : 3]) / (std::filesystem::path(argv[i]).stem().string() + ".lite"), std::ios::binary)
                .write(reinterpret_cast<const char*>(blob.data()), static_cast<std::streamsize>(blob.size()));
        }
        return 0;
    }
    if (mode != "play" || argc < 5) { std::cerr << "usage: see the file header\n"; return 2; }
    std::ifstream b(argv[2], std::ios::binary), in(argv[3], std::ios::binary);
    const std::vector<unsigned char> blob((std::istreambuf_iterator<char>(b)), {});
    std::vector<std::max_align_t> memory(lite_player_size(blob.data(), blob.size()) / sizeof(std::max_align_t) + 1);
    lite_player* player = lite_player_load(memory.data(), blob.data(), blob.size());
    if (!player) { std::cerr << "not a blob for this player\n"; return 1; }
    lite_player_reset(player);
    for (int k = 5; k < argc; ++k) lite_player_set_knob(player, k - 5, std::strtof(argv[k], nullptr));
    std::ofstream out(argv[4], std::ios::binary);
    float x[64];
    while (in.read(reinterpret_cast<char*>(x), sizeof x)) {
        lite_player_process(player, x, 64);
        out.write(reinterpret_cast<const char*>(x), sizeof x);
    }
}
