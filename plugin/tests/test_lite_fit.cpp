#include "../source/LiteFit.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

// The fit's hand-written gradient against torch's autograd of the reference fitter, on the fixture's four pieces
// (tests/fixtures/lite_fit_gradient.txt, written by the parity harness in prepare-lite-incapp-2026-12-06).
int main() {
    using namespace livewdf::litefit;
    std::ifstream in(LITE_FIT_FIXTURE);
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
    DriveModel model(pool.knobs, {2, 1});
    model.theta = fixture["theta"];
    model.polarity = fixture["polarity"][0];
    model.tied = false;
    std::vector<double> gradient;
    const double loss = lossAndGradient(model, pool, {0, 1, 2, 3}, 16384, 8192, true, &gradient, 2);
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
    return ok ? 0 : 1;
}
