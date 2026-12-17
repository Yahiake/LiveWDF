#include "NamPlayer.h"

#include "NAM/get_dsp.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

std::string weights(int count, double scale = .3) {
    std::string list;
    for (int i = 0; i < count; ++i)
        list += (i > 0 ? "," : "") + std::to_string(scale * std::sin(1.7 * i));
    return "[" + list + "]";
}

std::string model(const std::string& architecture, const std::string& config, const std::string& weightList) {
    return R"({"version":"0.5.4","architecture":")" + architecture + R"(","sample_rate":48000,"config":)" + config
        + R"(,"weights":)" + weightList + "}";
}

// Two layer arrays, 131 weights.
std::string waveNet(const std::string& weightList, const std::string& dilations = "[1,2]", const std::string& channels = "3",
                    const std::string& extra = "") {
    return model("WaveNet", R"({"layers":[{"input_size":1,"condition_size":1,"head_size":2,"channels":)" + channels
        + R"(,"kernel_size":3,"dilations":)" + dilations + R"(,"activation":"Tanh","gated":false,"head_bias":false},)"
          R"({"input_size":)" + channels + R"(,"condition_size":1,"head_size":1,"channels":2,"kernel_size":3,"dilations":[8],)"
          R"("activation":"Tanh","gated":false,"head_bias":true}],"head":null,"head_scale":0.5)" + extra + "}", weightList);
}

std::string replaced(std::string text, const std::string& from, const std::string& to) { return text.replace(text.find(from), from.size(), to); }

// Plays at full size, so its weights are the same.
std::string slimmable(const std::string& waveNet) {
    return replaced(waveNet, R"("head_bias":false})", R"("head_bias":false,"slimmable":{"method":"slice_channels_uniform"}})");
}

std::string ones(int count) {
    std::string list = "[1";
    while (--count > 0)
        list += ",1";
    return list + "]";
}

// One layer of two, 39 weights.
std::string lstm(int count) { return model("LSTM", R"({"num_layers":1,"input_size":1,"hidden_size":2})", weights(count)); }

} // namespace

// At the file's rate a slot plays what NeuralAmpModelerCore plays at the one gain that sets its loudness, and every file that would make core read
// past its weights, allocate without bound, overflow the stack or play numbers that are not finite is refused instead.
int main() {
    const auto tiny = waveNet(weights(131));
    livewdf::NamPlayer player(tiny, 48000.);
    const auto reference = nam::get_dsp(nlohmann::json::parse(tiny));
    reference->Reset(48000., 128);
    std::vector<float> ours(20 * 128), theirs(ours.size());
    for (int block = 0; block < 20; ++block) {
        float in[128];
        for (int i = 0; i < 128; ++i)
            in[i] = .5f * std::sin(.01f * static_cast<float>(128 * block + i));
        float* input[1] = {in};
        float* output[1] = {theirs.data() + 128 * block};
        reference->process(input, output, 128);
        player.process(in, ours.data() + 128 * block, 128, 1.f, 1.);
    }
    const auto loudest = std::ranges::max_element(theirs, {}, [](float y) { return std::abs(y); }) - theirs.begin();
    const double gain = ours[static_cast<size_t>(loudest)] / theirs[static_cast<size_t>(loudest)];
    bool same = true;
    double energy = 0.;
    for (size_t i = 0; i < ours.size(); ++i) {
        same = same && std::abs(ours[i] - gain * theirs[i]) <= 1e-6 * std::abs(gain * theirs[i]) + 1e-12;
        energy += ours[i] * ours[i];
    }
    const double rms = std::sqrt(energy / (20 * 128));

    const std::pair<const char*, std::string> hostile[] = {
        {"deep nesting", std::string(100000, '[') + std::string(100000, ']')},
        {"WaveNet one weight short", waveNet(weights(130))},
        {"slimmable WaveNet one weight short", slimmable(waveNet(weights(130)))},
        {"LSTM one weight short", lstm(38)},
        {"Linear one weight short", model("Linear", R"({"receptive_field":4,"bias":false})", weights(3))},
        {"short model in a container", model("SlimmableContainer", R"({"submodels":[{"max_value":1,"model":)" + lstm(38) + "}]}", "[]")},
        {"short model in a sequence", model("Sequential", R"({"models":[)" + lstm(39) + "," + lstm(38) + "]}", "[]")},
        {"short condition model", waveNet(weights(131), "[1,2]", "3", R"(,"condition_dsp":)" + lstm(38))},
        {"wrapping dilations", waveNet(weights(131), "[9223372036854775807,9223372036854775807,2]")},
        {"zero dilation", waveNet(weights(131), "[0,2]")},
        {"far reach", waveNet(weights(131), "[100000,100000]")},
        {"huge channels", waveNet(weights(131), "[1,2]", "100000")},
        {"huge LSTM", model("LSTM", R"({"num_layers":1,"input_size":1,"hidden_size":2000000000})", weights(39))},
        {"weight past float", waveNet("[1e39," + weights(130).substr(1))},
        {"overflowing weights", waveNet(weights(131, 3e38))},
        {"model inside a slimmable config", slimmable(waveNet(weights(131), "[1,2]", "3", R"(,"model":{"layers":[{"dilations":[536870912]}]})"))},
        {"PReLU without slopes", replaced(tiny, R"("activation":"Tanh")", R"("activation":{"type":"PReLU","negative_slopes":[]})")},
        {"one PReLU slope on a gated layer", replaced(tiny, R"("activation":"Tanh","gated":false)", R"("activation":{"type":"PReLU","negative_slopes":[0.1]},"gated":true)")},
        {"two billion input channels", waveNet(weights(131), "[1,2]", "3", R"(,"in_channels":2000000000)")},
        {"a hundred thousand layers", waveNet(weights(131), ones(100000))},
        {"two output channels in a container", model("SlimmableContainer", R"({"submodels":[{"max_value":1,"model":)"
            + replaced(waveNet(weights(134)), R"("head_size":1,)", R"("head_size":2,)") + "}]}", "[]")},
        {"wider head input than the array before gives", replaced(waveNet(weights(153)), R"("channels":2,)", R"("channels":2,"bottleneck":4,)")},
        {"layer1x1 without its groups", replaced(tiny, R"("head_bias":false})", R"("head_bias":false,"layer1x1":{"active":true}})")},
        {"ConvNet", model("ConvNet", R"({"channels":2,"dilations":[1],"batchnorm":false,"activation":"Tanh"})", weights(8))},
    };
    int refused = 0;
    for (const auto& [name, bytes] : hostile)
        try {
            livewdf::NamPlayer(bytes, 48000.);
            std::printf("not refused: %s\n", name);
        } catch (const std::exception& e) {
            std::printf("%s: %s\n", name, e.what());
            ++refused;
        }
    std::printf("same as core: %d at %.3f rms, refused %d of %zu\n", same, rms, refused, std::size(hostile));
    return same && rms > .01 && refused == static_cast<int>(std::size(hostile)) ? 0 : 1;
}
