#include "../source/LiteFit.h"

#include <cmath>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

// The fit's hand-written gradient against torch's autograd of the reference fitter, on the fixture's four pieces
// (tests/fixtures/lite_fit_gradient.txt: torch through the clip amount term, directfit-2026-12-10/cpp-parity2/fix.py; the amount bands
// to 10 kHz, the clip knees at 1.7 and 3 and the smooth loss since, checked against central differences: cpp-quality2/README.md), with the same bits
// on any thread count; and a fit asked to stop returns within a second with nothing.
int main(int argc, char** argv) {
    using namespace livewdf::litefit;
    std::ifstream in(argc > 1 ? argv[1] : "");
    std::map<std::string, std::vector<double>> fixture;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream words(line);
        std::string key;
        words >> key;
        for (double v; words >> v;)
            fixture[key].push_back(v);
    }
    Pool pool;
    pool.knobs = {{"LEVEL", .5, true}, {"DRIVE", .726014534440514}, {"TONE", .5}};
    pool.length = 16384;
    pool.positions.assign(fixture["positions"].begin(), fixture["positions"].end());
    for (int i = 0; i < 4; i++) {
        std::vector<float> x(16384);
        for (int t = 0; t < 16384; t++)
            x[static_cast<size_t>(t)] = static_cast<float>(0.3 * std::sin(2 * 3.14159265358979323846 * (110.0 * (i + 1) + 40.0 * t / 16384) * t / 48000.0) * std::exp(-t / (6000.0 * (i + 1))));
        for (int t = 0; t < 16384; t++)
            pool.target.push_back(static_cast<float>(0.2 * std::tanh(4.0 * x[static_cast<size_t>((t + 16384 - 3) % 16384)]) + static_cast<float>(0.01f * x[static_cast<size_t>(t)])));
        pool.input.insert(pool.input.end(), x.begin(), x.end());
    }
    Model model({"biquad", "clip", "biquad", "kfir", "clip", "biquad"}, pool.knobs, {2, 1});
    model.eqLayer = 5;
    model.theta = fixture["theta"];
    model.polarity = fixture["polarity"][0];
    model.tied = false;
    std::vector<double> gradient;
    const double loss = lossAndGradient(model, Kind::drive, pool, {0, 1, 2, 3}, 16384, 8192, &gradient, 2);
    bool ok = std::fabs(loss / fixture["loss"][0] - 1) < 1e-5;
    std::printf("loss %.9g torch %.9g\n", loss, fixture["loss"][0]);
    const auto& expected = fixture["gradient"];
    for (size_t i = 0; i < model.names.size(); i++) {
        const size_t from = static_cast<size_t>(model.names[i].second), to = i + 1 < model.names.size() ? static_cast<size_t>(model.names[i + 1].second) : model.theta.size();
        double difference = 0, norm = 0;
        for (size_t j = from; j < to; j++) {
            difference += (gradient[j] - expected[j]) * (gradient[j] - expected[j]);
            norm += expected[j] * expected[j];
        }
        const double relative = std::sqrt(difference / std::max(norm, 1e-300));
        if (relative > 1e-4) {
            std::printf("%s: relative error %.3g\n", model.names[i].first.c_str(), relative);
            ok = false;
        }
    }
    std::vector<int> mixed;
    for (int i = 0; i < 32; i++)
        mixed.push_back((i * i + i / 4) % 4);
    std::vector<double> one, more;
    const double oneLoss = lossAndGradient(model, Kind::drive, pool, mixed, 16384, 8192, &one, 1);
    for (const int threads : {3, 8}) {
        const bool same = lossAndGradient(model, Kind::drive, pool, mixed, 16384, 8192, &more, threads) == oneLoss && more == one;
        std::printf("%d threads: %s as one thread\n", threads, same ? "the same bits" : "other bits");
        ok = ok && same;
    }

    std::atomic<bool> cancel{false}, started{false};
    std::chrono::steady_clock::time_point asked;
    Result stopped;
    std::thread fitting([&] { stopped = fit(Kind::drive, pool, {}, 2, cancel, [&](const Progress&) { started = true; }); });
    while (!started)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    asked = std::chrono::steady_clock::now();
    cancel = true;
    fitting.join();
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - asked).count();
    std::printf("cancelled fit returned in %.3f s\n", seconds);
    ok = ok && seconds < 1 && stopped.outcome == Result::Outcome::cancelled && stopped.profileJson.empty();
    return ok ? 0 : 1;
}
