#include "NamPlayer.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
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

constexpr std::uintmax_t kMaxFileBytes = 64u << 20;
// Core sizes its rings and prewarm from the dilations before it checks a single weight; real captures reach back a few
// thousand samples.
constexpr long long kMaxHistory = 1 << 20;
constexpr int kChunk = 128;

long long history(const nlohmann::json& j) {
    long long sum = 0;
    if (j.is_structured())
        for (const auto& [key, value] : j.items()) {
            if (key != "dilations" || !value.is_array())
                sum += history(value);
            else
                for (const auto& d : value)
                    sum += d.is_number_integer() ? std::llabs(d.get<long long>()) : kMaxHistory;
        }
    return sum;
}

double peakVolts(double dbu) { return 0.775 * std::sqrt(2.) * std::pow(10., dbu / 20.); }

} // namespace

struct NamPlayer::Model {
    std::unique_ptr<nam::DSP> dsp;
    std::unique_ptr<dsp::ResamplingContainer<float, 1, 12>> resampler;
    std::array<float, kChunk> scratch;
    float inputCalibration = 1.f, outputCalibration = 1.f;
};

NamPlayer::NamPlayer(const std::filesystem::path& file, double hostRate, double voltsPerFullScale)
    : model_(std::make_unique<Model>()) {
    const auto name = file.filename().string();
    std::error_code error;
    const auto size = std::filesystem::file_size(file, error);
    if (error)
        throw std::runtime_error("cannot read " + name);
    if (size > kMaxFileBytes)
        throw std::runtime_error(name + " is too big for a capture");
    std::ifstream stream(file, std::ios::binary);
    const std::string bytes(std::istreambuf_iterator<char>(stream), {});
    std::uint64_t hash = 14695981039346656037ull;
    for (const unsigned char c : bytes)
        hash = (hash ^ c) * 1099511628211ull;
    char hex[17];
    std::snprintf(hex, sizeof hex, "%016llx", static_cast<unsigned long long>(hash));
    hash_ = hex;

    auto& m = *model_;
    try {
        const auto config = nlohmann::json::parse(bytes);
        if (history(config) > kMaxHistory)
            throw std::runtime_error("its network reaches further back than any capture");
        // As the official plugin plays: its fast tanh, about -45 dB from the exact one on A1 captures.
        static const bool engine = (nam::activations::Activation::enable_fast_tanh(), nam_a2_engine::install(), true);
        (void)engine;
        m.dsp = nam::get_dsp(config);
        if (m.dsp->NumInputChannels() != 1 || m.dsp->NumOutputChannels() != 1)
            throw std::runtime_error("only mono captures play in a slot");
        // Files from before 0.5.2 name no rate, and NAM trains at 48 kHz.
        const double fileRate = m.dsp->GetExpectedSampleRate() > 0. ? m.dsp->GetExpectedSampleRate() : 48000.;
        if (fileRate < 8000. || fileRate > 384000.)
            throw std::runtime_error("its sample rate is not an audio rate");
        int inner = kChunk;
        if (!m.dsp->SupportsArbitrarySampleRate() && fileRate != hostRate) {
            m.resampler = std::make_unique<dsp::ResamplingContainer<float, 1, 12>>(fileRate);
            m.resampler->Reset(hostRate, kChunk);
            inner = static_cast<int>(std::ceil(kChunk * fileRate / hostRate));
        }
        const double modelRate = m.resampler ? fileRate : hostRate;
        m.dsp->Reset(modelRate, inner);
        if (m.dsp->HasInputLevel())
            m.inputCalibration = static_cast<float>(voltsPerFullScale / peakVolts(m.dsp->GetInputLevel()));
        if (m.dsp->HasOutputLevel())
            m.outputCalibration = static_cast<float>(peakVolts(m.dsp->GetOutputLevel()) / voltsPerFullScale);
        
        std::vector<float> block(128), times;
        for (int i = 0; i < 40; ++i) {
            for (auto& x : block)
                x = .05f * std::sin(.37f * static_cast<float>(&x - block.data() + 128 * i));
            const auto begin = std::chrono::steady_clock::now();
            process(block.data(), block.data(), 128, 1.f, 1.f);
            times.push_back(std::chrono::duration<float, std::micro>(std::chrono::steady_clock::now() - begin).count());
        }
        std::ranges::nth_element(times, times.begin() + 20);
        blockMicros_ = times[20];
        if (m.resampler)
            m.resampler->Reset(hostRate, kChunk);
        m.dsp->Reset(modelRate, inner);
    } catch (const std::exception& e) {
        throw std::runtime_error(name + " does not open as a capture: " + e.what());
    }
}

NamPlayer::~NamPlayer() = default;

void NamPlayer::process(const float* in, float* out, int count, float inputGain, float outputGain) noexcept {
    auto& m = *model_;
    const float into = inputGain * m.inputCalibration, from = outputGain * m.outputCalibration;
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
        std::transform(out + at, out + at + n, out + at, [from](float x) { return x * from; });
    }
}

int NamPlayer::latency() const noexcept {
    return model_->resampler ? model_->resampler->GetLatency() : 0;
}

} // namespace livewdf
