#include "NamPlayer.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <chrono>
#include <climits>
#include <cmath>
#include <span>
#include <stdexcept>
#include <vector>

#include "NAM/activations.h"
#include "NAM/container.h"
#include "NAM/convnet.h"
#include "NAM/get_dsp.h"
#include "NAM/linear.h"
#include "NAM/lstm.h"
#include "NAM/sequential.h"
#include "NAM/wavenet/model.h"
#include "a2_engine_install.h"
// The resampler comes from the NAM plugin, whose iPlug headers define these two.
namespace iplug {
inline constexpr double PI = 3.14159265358979323846;
}
#define DEFAULT_BLOCK_SIZE 128
#include "dsp/ResamplingContainer/ResamplingContainer.h"

namespace livewdf {

// Core registers each architecture from a static object in that architecture's file, which a static library drops
// unless something else in the file is used; naming each parser keeps them.
extern const decltype(&nam::linear::create_config) namArchitectures[] = {
    nam::wavenet::create_config, nam::lstm::create_config, nam::convnet::create_config, nam::linear::create_config,
    nam::container::create_config, nam::sequential::create_config};

namespace {

// A capture comes from anyone, and core trusts it: it reads as many weights as the sizes ask for, past the end of a
// short list, and sizes its buffers before it looks at one weight. So every model in the file, nested ones too, is
// checked first: sizes and reach within bounds no real capture comes near, weights exactly as many as core will read.
constexpr int kMaxDepth = 64;
constexpr long long kMaxSize = 256, kMaxKernel = 64, kMaxHistory = 1 << 17;
constexpr int kChunk = 128;

[[noreturn]] void refuse(const std::string& why) { throw std::runtime_error(why); }

long long within(long long value, long long most) {
    if (value < 1 || value > most)
        refuse("a size in it is out of range");
    return value;
}

// Before anything recursive reads the file.
void checkDepth(std::string_view bytes) {
    int depth = 0;
    bool text = false, escaped = false;
    for (const char c : bytes)
        if (escaped)
            escaped = false;
        else if (text) {
            escaped = c == '\\';
            text = c != '"';
        } else if (c == '"')
            text = true;
        else if ((c == '[' || c == '{') && ++depth > kMaxDepth)
            refuse("it nests deeper than any capture");
        else if (c == ']' || c == '}')
            --depth;
}

bool isModel(const nlohmann::json& j) { return j.is_object() && j.contains("architecture"); }

// Core reads its sizes as int, so a bigger number would wrap on the way in.
void checkNumbers(const nlohmann::json& j) {
    if (j.is_number() && !(std::abs(j.get<double>()) <= INT_MAX))
        refuse("a size in it is out of range");
    if (j.is_structured() && !isModel(j))
        for (const auto& value : j)
            checkNumbers(value);
}

long long conv(long long in, long long out, long long kernel, bool bias, long long groups) {
    return out * in / within(groups, kMaxSize) * kernel + (bias ? out : 0);
}

void checkModel(const nlohmann::json& model, long long& history);

// In the order WaveNet::set_weights_ reads them.
long long waveNetWeights(const nlohmann::json& model, long long& history) {
    const auto& config = model.at("config");
    for (const auto& layers : config.at("layers"))
        if (layers.contains("slimmable"))
            refuse("a slimmable WaveNet is not one a slot can check");
    if (config.contains("condition_dsp") && !config.at("condition_dsp").is_null())
        checkModel(config.at("condition_dsp"), history);
    const auto c = nam::wavenet::parse_config_json(config, nam::get_sample_rate_from_nam_file(model));
    const auto reach = [&history](long long samples) {
        if ((history += samples) > kMaxHistory)
            refuse("its network reaches further back than any capture");
    };
    long long n = 1;
    for (const auto& p : c.layer_array_params) {
        for (const int size : {p.input_size, p.condition_size, p.head_size, p.channels, p.bottleneck})
            within(size, kMaxSize);
        const long long headIn = p.head1x1_params.active ? within(p.head1x1_params.out_channels, kMaxSize) : p.bottleneck;
        n += conv(p.input_size, p.channels, 1, false, 1) + conv(headIn, p.head_size, within(p.head_kernel_size, kMaxKernel), p.head_bias, 1);
        reach(within(p.head_dilation, kMaxHistory) * (p.head_kernel_size - 1));
        const auto film = [&p](const nam::wavenet::_FiLMParams& f, long long channels, bool present) {
            return f.active && present ? conv(p.condition_size, (f.shift ? 2 : 1) * channels, 1, true, f.groups) : 0;
        };
        for (std::size_t i = 0; i < p.dilations.size(); ++i) {
            const long long kernel = within(p.kernel_sizes[i], kMaxKernel);
            const long long z = (p.gating_modes[i] == nam::wavenet::GatingMode::NONE ? 1 : 2) * p.bottleneck;
            reach(within(p.dilations[i], kMaxHistory) * (kernel - 1));
            n += conv(p.channels, z, kernel, true, p.groups_input) + conv(p.condition_size, z, 1, false, p.groups_input_mixin)
                + (p.layer1x1_params.active ? conv(p.bottleneck, p.channels, 1, true, p.layer1x1_params.groups) : 0)
                + (p.head1x1_params.active ? conv(p.bottleneck, headIn, 1, true, p.head1x1_params.groups) : 0)
                + film(p.conv_pre_film_params, p.channels, true) + film(p.conv_post_film_params, z, true)
                + film(p.input_mixin_pre_film_params, p.condition_size, true) + film(p.input_mixin_post_film_params, z, true)
                + film(p.activation_pre_film_params, z, true) + film(p.activation_post_film_params, p.bottleneck, true)
                + film(p._layer1x1_post_film_params, p.channels, p.layer1x1_params.active)
                + film(p.head1x1_post_film_params, headIn, p.head1x1_params.active);
        }
    }
    if (const auto& head = c.head_params) {
        long long in = head->in_channels;
        for (std::size_t i = 0; i < head->kernel_sizes.size(); ++i) {
            const long long out = within(i + 1 == head->kernel_sizes.size() ? head->out_channels : head->channels, kMaxSize);
            const long long kernel = within(head->kernel_sizes[i], kMaxKernel);
            n += conv(in, out, kernel, true, 1);
            reach(kernel - 1);
            in = out;
        }
    }
    return n;
}

// In the order the LSTM constructor reads them.
long long lstmWeights(const nlohmann::json& config) {
    const long long layers = within(config.at("num_layers").get<int>(), kMaxSize);
    const long long input = within(config.at("input_size").get<int>(), kMaxSize);
    const long long hidden = within(config.at("hidden_size").get<int>(), kMaxSize);
    const long long out = within(config.value("out_channels", 1), kMaxSize);
    if (config.value("in_channels", 1) != input)
        refuse("its input size is not its channel count");
    long long n = out * hidden + out;
    for (long long i = 0; i < layers; ++i)
        n += 4 * hidden * ((i == 0 ? input : hidden) + hidden) + 6 * hidden;
    return n;
}

void checkModel(const nlohmann::json& model, long long& history) {
    const auto architecture = model.value("architecture", std::string());
    const auto& config = model.at("config");
    const auto& weights = model.at("weights");
    checkNumbers(config);
    for (const auto& weight : weights)
        if (!weight.is_number() || !(std::abs(weight.get<double>()) <= FLT_MAX))
            refuse("a weight in it is not a number a capture holds");
    long long expected = static_cast<long long>(weights.size());
    if (architecture == "WaveNet")
        expected = waveNetWeights(model, history);
    else if (architecture == "LSTM")
        expected = lstmWeights(config);
    else if (architecture == "Linear") {
        // Core counts a Linear's weights before it reads one.
        within(config.value("in_channels", 1), kMaxSize);
        within(config.value("out_channels", 1), kMaxSize);
        if ((history += within(config.at("receptive_field").get<int>(), kMaxHistory)) > kMaxHistory)
            refuse("its network reaches further back than any capture");
    } else if (architecture == "SlimmableContainer")
        for (const auto& entry : config.at("submodels"))
            checkModel(entry.at("model"), history);
    else if (architecture == "Sequential")
        for (const auto& child : config.at("models"))
            checkModel(child, history);
    else
        refuse("its architecture " + architecture + " is not one a slot can check");
    if (expected != static_cast<long long>(weights.size()))
        refuse("it has " + std::to_string(weights.size()) + " weights where its network takes " + std::to_string(expected));
}

double peakVolts(double dbu) { return 0.775 * std::sqrt(2.) * std::pow(10., dbu / 20.); }

} // namespace

struct NamPlayer::Model {
    std::unique_ptr<nam::DSP> dsp;
    std::unique_ptr<dsp::ResamplingContainer<float, 1, 12>> resampler;
    std::array<float, kChunk> scratch;
    double inputPeak = 0., outputPeak = 0.;
};

NamPlayer::NamPlayer(std::string_view bytes, double hostRate) : model_(std::make_unique<Model>()), hostRate_(hostRate) {
    if (bytes.size() > static_cast<std::size_t>(maxBytes))
        refuse("it is too big for a capture");
    checkDepth(bytes);
    const auto file = nlohmann::json::parse(bytes);
    long long history = 0;
    checkModel(file, history);
    auto& m = *model_;
    // As the official plugin plays: its fast tanh, about -45 dB from the exact one on A1 captures.
    static const bool engine = (nam::activations::Activation::enable_fast_tanh(), nam_a2_engine::install(), true);
    (void)engine;
    m.dsp = nam::get_dsp(file);
    if (m.dsp->NumInputChannels() != 1 || m.dsp->NumOutputChannels() != 1)
        refuse("only mono captures play in a slot");
    // Files from before 0.5.2 name no rate, and NAM trains at 48 kHz.
    const double fileRate = m.dsp->GetExpectedSampleRate() > 0. ? m.dsp->GetExpectedSampleRate() : 48000.;
    if (!(fileRate >= 8000. && fileRate <= 384000.))
        refuse("its sample rate is not an audio rate");
    const auto peak = [](bool has, double dbu) {
        if (has && !(std::abs(dbu) <= 60.))
            refuse("its level is not a level");
        return has ? peakVolts(dbu) : 0.;
    };
    m.inputPeak = peak(m.dsp->HasInputLevel(), m.dsp->HasInputLevel() ? m.dsp->GetInputLevel() : 0.);
    m.outputPeak = peak(m.dsp->HasOutputLevel(), m.dsp->HasOutputLevel() ? m.dsp->GetOutputLevel() : 0.);
    int inner = kChunk;
    if (!m.dsp->SupportsArbitrarySampleRate() && fileRate != hostRate) {
        m.resampler = std::make_unique<dsp::ResamplingContainer<float, 1, 12>>(fileRate);
        m.resampler->Reset(hostRate, kChunk);
        inner = static_cast<int>(std::ceil(kChunk * fileRate / hostRate));
    }
    const double modelRate = m.resampler ? fileRate : hostRate;
    m.dsp->Reset(modelRate, inner);

    std::vector<float> block(kChunk), times;
    for (int i = 0; i < 40; ++i) {
        for (auto& x : block)
            x = .05f * std::sin(.37f * static_cast<float>(&x - block.data() + kChunk * i));
        const auto begin = std::chrono::steady_clock::now();
        process(block.data(), block.data(), kChunk, 1.f, 1.f, m.inputPeak > 0. ? m.inputPeak : 1.);
        times.push_back(std::chrono::duration<float, std::micro>(std::chrono::steady_clock::now() - begin).count());
    }
    if (poisoned())
        refuse("its output is not finite");
    std::ranges::nth_element(times, times.begin() + 20);
    blockMicros_ = times[20];
    if (m.resampler) {
        m.resampler->Reset(hostRate, kChunk);
        latency_ = m.resampler->GetLatency();
    }
    m.dsp->Reset(modelRate, inner);
}

NamPlayer::~NamPlayer() = default;

void NamPlayer::process(const float* in, float* out, int count, float inputGain, float outputGain, double voltsPerFullScale) noexcept {
    auto& m = *model_;
    const float into = inputGain * static_cast<float>(m.inputPeak > 0. ? voltsPerFullScale / m.inputPeak : 1.);
    const float from = outputGain * static_cast<float>(m.outputPeak > 0. ? m.outputPeak / voltsPerFullScale : 1.);
    const auto play = [&m](float** input, float** output, int frames) { m.dsp->process(input, output, frames); };
    for (int at = 0; at < count; at += kChunk) {
        const int n = std::min(kChunk, count - at);
        std::transform(in + at, in + at + n, m.scratch.begin(), [into](float x) { return x * into; });
        float* input[1] = {m.scratch.data()};
        float* output[1] = {out + at};
        if (m.resampler)
            m.resampler->ProcessBlock(input, output, n, play);
        else
            play(input, output, n);
        for (float& y : std::span(out + at, static_cast<std::size_t>(n)))
            if (y *= from; !std::isfinite(y)) {
                y = 0.f;
                poisoned_.store(true, std::memory_order_relaxed);
            }
    }
}

} // namespace livewdf
