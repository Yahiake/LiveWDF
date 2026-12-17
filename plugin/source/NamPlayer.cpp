#include "NamPlayer.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <chrono>
#include <climits>
#include <cmath>
#include <map>
#include <numbers>
#include <random>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "NAM/activations.h"
#include "NAM/container.h"
#include "NAM/get_dsp.h"
#include "NAM/linear.h"
#include "NAM/lstm.h"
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
    nam::wavenet::create_config, nam::lstm::create_config, nam::linear::create_config, nam::container::create_config};

namespace {

// A capture comes from anyone, and core trusts it: it reads as many weights as the sizes ask for, sizes its buffers
// before it looks at one weight, and indexes by whatever the file says. So the file is walked once, nested models too,
// against what real captures hold (the trainer's A1, LSTM and Linear, A2, slimmable containers, the 59 we have) and
// refused at the first thing past it: a key none has, an architecture or activation none uses, a size or reach far
// past theirs, layers that do not connect, or a weight count other than what core will read.
constexpr int kMaxDepth = 64;
constexpr long long kMaxSize = 64, kMaxKernel = 32, kMaxLayers = 256, kMaxReach = 1 << 15, kMaxWeights = 1 << 16;
constexpr int kChunk = 128;
constexpr double kTargetLoudness = -21.;

struct Budget {
    long long reach = 0, layers = 0, weights = 0;
};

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

// Core reads the first `required` keys without looking whether they are there.
void known(const nlohmann::json& object, std::initializer_list<std::string_view> keys, std::size_t required = 0) {
    if (!object.is_object())
        refuse("it is not shaped like a capture");
    for (const auto& item : object.items())
        if (std::ranges::find(keys, item.key()) == keys.end())
            refuse("it has a setting no capture has: " + item.key());
    for (const auto key : std::span(keys.begin(), required))
        if (!object.contains(std::string(key)))
            refuse("it lacks " + std::string(key));
}

void part(const nlohmann::json& parent, const char* key, std::initializer_list<std::string_view> keys, std::size_t required = 0) {
    if (const auto at = parent.find(key); at != parent.end() && !at->is_null())
        known(*at, keys, required);
}

// One activation or a list of them, named from those captures use; a layer without gating names none as "" or null.
void checkActivation(const nlohmann::json& activation) {
    static const std::map<std::string, std::vector<std::string_view>, std::less<>> takes = {
        {"Tanh", {}}, {"Hardtanh", {}}, {"ReLU", {}}, {"Sigmoid", {}}, {"SiLU", {}}, {"Hardswish", {}}, {"Softsign", {}},
        {"LeakyReLU", {"negative_slope"}}, {"PReLU", {"negative_slopes"}},
        {"LeakyHardtanh", {"min_val", "max_val", "min_slope", "max_slope"}}};
    if (activation.is_array()) {
        for (const auto& each : activation)
            checkActivation(each);
        return;
    }
    if (activation.is_null() || activation == "")
        return;
    const auto type = activation.is_object() ? activation.value("type", nlohmann::json()) : activation;
    const auto kind = type.is_string() ? takes.find(type.get<std::string>()) : takes.end();
    if (kind == takes.end())
        refuse("it uses an activation no capture uses");
    if (activation.is_object())
        for (const auto& item : activation.items())
            if (item.key() != "type" && std::ranges::find(kind->second, item.key()) == kind->second.end())
                refuse("its " + kind->first + " has a setting no capture has: " + item.key());
}

// Core reads its sizes as int, so a bigger number would wrap on the way in.
void checkNumbers(const nlohmann::json& j) {
    if (j.is_number() && !(std::abs(j.get<double>()) <= INT_MAX))
        refuse("a size in it is out of range");
    if (j.is_structured() && !(j.is_object() && j.contains("architecture")))
        for (const auto& value : j)
            checkNumbers(value);
}

void reach(Budget& budget, long long samples) {
    if ((budget.reach += samples) > kMaxReach)
        refuse("its network reaches further back than any capture");
}

long long conv(long long in, long long out, long long kernel, bool bias, long long groups) {
    if (in % within(groups, kMaxSize) != 0 || out % groups != 0)
        refuse("its groups do not divide its channels");
    return out * in / groups * kernel + (bias ? out : 0);
}

void checkModel(const nlohmann::json& model, Budget& budget, bool nested, long long outputs);

// In the order WaveNet::set_weights_ reads them. A slimmable WaveNet plays at full size, the same network.
long long waveNetWeights(const nlohmann::json& model, Budget& budget, bool nested, long long outputs) {
    const auto& config = model.at("config");
    known(config, {"layers", "head_scale", "head", "condition_dsp"}, 2);
    if (!config.value("head", nlohmann::json()).is_null())
        refuse("its network ends in a head no capture has");
    const bool conditioned = !config.value("condition_dsp", nlohmann::json()).is_null();
    if (conditioned && nested)
        refuse("its condition model has a condition model");
    const long long condition = conditioned ? config.at("layers").at(0).at("condition_size").get<int>() : 1;
    if (conditioned)
        checkModel(config.at("condition_dsp"), budget, true, condition);
    for (const auto& layer : config.at("layers")) {
        known(layer, {"input_size", "condition_size", "head_size", "channels", "bottleneck", "kernel_size", "kernel_sizes", "dilations",
                      "activation", "secondary_activation", "gated", "gating_mode", "head_bias", "head", "groups_input",
                      "groups_input_mixin", "layer1x1", "head1x1", "slimmable", "conv_pre_film", "conv_post_film",
                      "input_mixin_pre_film", "input_mixin_post_film", "activation_pre_film", "activation_post_film",
                      "layer1x1_post_film", "head1x1_post_film", "packing"});
        if (!layer.value("packing", nlohmann::json()).is_null())
            refuse("it packs its layers in a way no capture does");
        for (const char* film : {"conv_pre_film", "conv_post_film", "input_mixin_pre_film", "input_mixin_post_film", "activation_pre_film",
                                 "activation_post_film", "layer1x1_post_film", "head1x1_post_film"})
            part(layer, film, {"active", "shift", "groups"});
        part(layer, "layer1x1", {"active", "groups"}, 2);
        part(layer, "head1x1", {"active", "out_channels", "groups"}, 3);
        part(layer, "head", {"out_channels", "kernel_size", "bias"});
        part(layer, "slimmable", {"method", "kwargs"});
        if (const auto slim = layer.value("slimmable", nlohmann::json()); slim.is_object())
            part(slim, "kwargs", {"allowed_channels"});
        checkActivation(layer.value("activation", nlohmann::json()));
        checkActivation(layer.value("secondary_activation", nlohmann::json()));
    }
    const auto c = nam::wavenet::parse_config_json(config, nam::get_sample_rate_from_nam_file(model));
    // Core takes these sizes as equal where its parts meet without checking them: an array reads the input or the layer
    // outputs of the array before (input_size), adds its heads to that array's head outputs (head1x1.out_channels, or
    // bottleneck), and reads the condition (condition_size: the input, or the condition model's last head_size); the
    // last head_size is what the model plays, or conditions with. Core itself checks the rest it needs equal.
    long long n = 1, input = 1, head = 0;
    for (const auto& p : c.layer_array_params) {
        for (const int size : {p.channels, p.bottleneck, p.head_size, p.condition_size})
            within(size, kMaxSize);
        const long long headIn = p.head1x1_params.active ? within(p.head1x1_params.out_channels, kMaxSize) : p.bottleneck;
        if (p.input_size != std::exchange(input, p.channels) || (head && headIn != head) || p.condition_size != condition)
            refuse("its layers do not connect the way a capture's do");
        head = p.head_size;
        if (p.dilations.empty() || (budget.layers += static_cast<long long>(p.dilations.size())) > kMaxLayers)
            refuse("it has more layers than any capture");
        n += conv(p.input_size, p.channels, 1, false, 1) + conv(headIn, p.head_size, within(p.head_kernel_size, kMaxKernel), p.head_bias, 1);
        reach(budget, p.head_kernel_size - 1);
        const auto film = [&p](const nam::wavenet::_FiLMParams& f, long long channels, bool present) {
            return f.active && present ? conv(p.condition_size, (f.shift ? 2 : 1) * channels, 1, true, f.groups) : 0;
        };
        for (std::size_t i = 0; i < p.dilations.size(); ++i) {
            const long long kernel = within(p.kernel_sizes[i], kMaxKernel);
            const bool gated = p.gating_modes[i] != nam::wavenet::GatingMode::NONE;
            const long long z = (gated ? 2 : 1) * p.bottleneck;
            // Core takes a PReLU's slopes one per row without counting them.
            for (const auto* a : {&p.activation_configs[i], gated ? &p.secondary_activation_configs[i] : nullptr})
                if (a && a->type == nam::activations::ActivationType::PReLU
                    && (!a->negative_slopes || static_cast<long long>(a->negative_slopes->size()) != p.bottleneck))
                    refuse("its PReLU has a slope count other than its channels");
            reach(budget, within(p.dilations[i], kMaxReach) * (kernel - 1));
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
    if (head != outputs)
        refuse("it gives a channel count its place does not take");
    return n;
}

// In the order the LSTM constructor reads them.
long long lstmWeights(const nlohmann::json& config, Budget& budget) {
    known(config, {"num_layers", "input_size", "hidden_size"}, 3);
    const long long layers = within(config.at("num_layers").get<int>(), 4);
    const long long hidden = within(config.at("hidden_size").get<int>(), 32);
    if (config.at("input_size") != 1 || (budget.layers += layers) > kMaxLayers)
        refuse("its LSTM is not one a capture has");
    long long n = hidden + 1;
    for (long long i = 0; i < layers; ++i)
        n += 4 * hidden * ((i == 0 ? 1 : hidden) + hidden) + 6 * hidden;
    return n;
}

void checkModel(const nlohmann::json& model, Budget& budget, bool nested, long long outputs) {
    known(model, {"version", "architecture", "config", "weights", "sample_rate", "metadata", "notes"}, 4);
    const auto architecture = model.at("architecture").is_string() ? model.at("architecture").get<std::string>() : "";
    const auto& config = model.at("config");
    const auto& weights = model.at("weights");
    checkNumbers(config);
    if ((budget.weights += static_cast<long long>(weights.size())) > kMaxWeights)
        refuse("it has more weights than any capture");
    for (const auto& weight : weights)
        if (!weight.is_number() || !(std::abs(weight.get<double>()) <= FLT_MAX))
            refuse("a weight in it is not a number a capture holds");
    long long expected = 0;
    if (architecture == "WaveNet")
        expected = waveNetWeights(model, budget, nested, outputs);
    else if (outputs != 1)
        refuse("it gives a channel count its place does not take");
    else if (architecture == "LSTM")
        expected = lstmWeights(config, budget);
    else if (architecture == "Linear" && !nested) {
        known(config, {"receptive_field", "bias"}, 2);
        expected = within(config.at("receptive_field").get<int>(), kMaxReach) + (config.at("bias") == true);
        reach(budget, expected);
    } else if (architecture == "SlimmableContainer" && !nested) {
        known(config, {"submodels"}, 1);
        within(static_cast<long long>(config.at("submodels").size()), 8);
        for (const auto& entry : config.at("submodels")) {
            known(entry, {"max_value", "model"}, 2);
            checkModel(entry.at("model"), budget, true, 1);
        }
    } else
        refuse("its architecture " + architecture + " is not one a slot plays");
    if (expected != static_cast<long long>(weights.size()))
        refuse("it has " + std::to_string(weights.size()) + " weights where its network takes " + std::to_string(expected));
}

double peakVolts(double dbu) { return 0.775 * std::sqrt(2.) * std::pow(10., dbu / 20.); }

// A second-order section from the bilinear transform at `hz`: numerator(K, K / q) with K = tan(pi hz / rate) gives b,
// as scipy's butter and BS.1770's K-weighting (libebur128) write them.
struct Biquad {
    double b0, b1, b2, a1, a2, z1 = 0., z2 = 0.;
    Biquad(double hz, double q, double rate, auto numerator) {
        const double K = std::tan(std::numbers::pi * hz / rate), a0 = 1. + K / q + K * K;
        const auto [n0, n1, n2] = numerator(K, K / q);
        b0 = n0 / a0, b1 = n1 / a0, b2 = n2 / a0, a1 = 2. * (K * K - 1.) / a0, a2 = (1. - K / q + K * K) / a0;
    }
    double operator()(double x) {
        const double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
};

// The trainer's loudness, measured (neural-amp-modeler, nam/models/base.py): seven 0.25 s bursts of pink noise shaped
// like a guitar (70 Hz high-pass, 1 kHz low-pass) from -39 to -15 dBFS RMS, the output K-weighted (BS.1770), each
// burst's level without 30 ms at either edge, averaged in dB, plus its 3 dB. Within about 0.2 dB of its own stimulus.
double loudness(nam::DSP& dsp, double rate) {
    const int burst = static_cast<int>(rate / 4), edge = static_cast<int>(rate / 100), trim = static_cast<int>(.03 * rate);
    std::vector<float> x(7 * static_cast<std::size_t>(burst)), y(x.size());
    std::mt19937 random(1217);
    for (int b = 0; b < 7; ++b) {
        Biquad high(70., std::numbers::sqrt2 / 2., rate, [](double, double) { return std::array{1., -2., 1.}; });
        Biquad low(1000., std::numbers::sqrt2 / 2., rate, [](double K, double) { return std::array{K * K, 2. * K * K, K * K}; });
        double pink[3] = {}, square = 0.;
        std::span part(x.data() + static_cast<std::ptrdiff_t>(b) * burst, static_cast<std::size_t>(burst));
        for (int i = -static_cast<int>(rate); i < burst; ++i) {
            const double white = random() * (2. / 4294967295.) - 1.;
            pink[0] = .99765 * pink[0] + white * .0990460, pink[1] = .96300 * pink[1] + white * .2965164;
            pink[2] = .57000 * pink[2] + white * 1.0526913;
            const double v = low(high(pink[0] + pink[1] + pink[2] + white * .1848));
            if (i >= 0)
                square += v * v, part[static_cast<std::size_t>(i)] = static_cast<float>(v);
        }
        const double scale = std::pow(10., (-39. + 4. * b) / 20.) / std::sqrt(square / burst);
        for (int i = 0; i < burst; ++i)
            part[static_cast<std::size_t>(i)] *= static_cast<float>(
                scale * (i < edge ? .5 - .5 * std::cos(std::numbers::pi * i / edge) : burst - 1 - i < edge ? .5 - .5 * std::cos(std::numbers::pi * (burst - 1 - i) / edge) : 1.));
    }
    for (std::size_t at = 0; at < x.size(); at += kChunk) {
        float* in[1] = {x.data() + at};
        float* out[1] = {y.data() + at};
        dsp.process(in, out, static_cast<int>(std::min<std::size_t>(kChunk, x.size() - at)));
    }
    const double Vh = std::pow(10., 3.999843853973347 / 20.), Vb = std::pow(Vh, .4996667741545416);
    Biquad shelf(1681.974450955533, .7071752369554196, rate, [&](double K, double k) { return std::array{Vh + Vb * k + K * K, 2. * (K * K - Vh), Vh - Vb * k + K * K}; });
    Biquad pass(38.13547087602444, .5003270373238773, rate, [](double K, double k) { const double a0 = 1. + k + K * K; return std::array{a0, -2. * a0, a0}; });
    double sum = 0.;
    for (int b = 0; b < 7; ++b) {
        double square = 0.;
        for (int i = 0; i < burst; ++i)
            if (const double v = pass(shelf(y[static_cast<std::size_t>(b * burst + i)])); i >= trim && i < burst - trim)
                square += v * v;
        sum += -.691 + 10. * std::log10(square / (burst - 2 * trim) + 1e-30);
    }
    return sum / 7. + 3.;
}

} // namespace

struct NamPlayer::Model {
    std::unique_ptr<nam::DSP> dsp;
    std::unique_ptr<dsp::ResamplingContainer<float, 1, 12>> resampler;
    std::array<float, kChunk> scratch;
    double inputPeak = 0., outputPeak = 0., outputGain = 1.;
};

NamPlayer::NamPlayer(std::string_view bytes, double hostRate) : model_(std::make_unique<Model>()), hostRate_(hostRate) {
    if (bytes.size() > static_cast<std::size_t>(maxBytes))
        refuse("it is too big for a capture");
    checkDepth(bytes);
    const auto file = nlohmann::json::parse(bytes);
    Budget budget;
    checkModel(file, budget, false, 1);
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
    // Without an output level a capture plays as loud as our amps play a guitar at their default knobs (the median of
    // the 1959, Twin, JCM800 and Deluxe on a DI), from its loudness as the official plugin's Normalized mode does; a file
    // without one is measured as the trainer measures it, which matches the file's to 0.1 dB on 37 of 40 captures.
    if (!m.dsp->HasOutputLevel()) {
        const double level = m.dsp->HasLoudness() ? m.dsp->GetLoudness() : (m.dsp->Reset(fileRate, kChunk), loudness(*m.dsp, fileRate));
        if (std::abs(level) <= 120.)
            m.outputGain = std::pow(10., (kTargetLoudness - level) / 20.);
    }
    m.dsp->Reset(modelRate, inner);

    std::vector<float> block(kChunk), times;
    for (int i = 0; i < 40; ++i) {
        for (auto& x : block)
            x = .05f * std::sin(.37f * static_cast<float>(&x - block.data() + kChunk * i));
        const auto begin = std::chrono::steady_clock::now();
        process(block.data(), block.data(), kChunk, 1.f, m.inputPeak > 0. ? m.inputPeak : 1.);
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

void NamPlayer::process(const float* in, float* out, int count, float outputGain, double voltsPerFullScale) noexcept {
    auto& m = *model_;
    const float into = static_cast<float>(m.inputPeak > 0. ? voltsPerFullScale / m.inputPeak : 1.);
    const float from = outputGain * static_cast<float>(m.outputPeak > 0. ? m.outputPeak / voltsPerFullScale : m.outputGain);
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
