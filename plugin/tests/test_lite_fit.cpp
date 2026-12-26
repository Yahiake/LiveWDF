#include "../source/GainLite.h"
#include "../source/LiteFit.h"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <thread>
#include <vector>

// The fit's hand-written gradient against central differences of its loss along each parameter group's gradient, on four pieces,
// with the same bits on any thread count; a monotone clip table stays monotone between its knots on its smooth curve, and
// straight past its ends; and a fit asked to stop returns within a second with nothing; a straight Full leaves a straight clip table.
int main() {
    using namespace livewdf::litefit;
    Pool pool;
    pool.knobs = {{"LEVEL", .5, true}, {"DRIVE", .726014534440514}, {"TONE", .5}};
    pool.length = 16384;
    pool.positions = {.5f, .73f, .5f, .2f, .9f, .1f, .8f, .3f, .7f, .6f, .5f, .9f};
    for (int i = 0; i < 4; i++) {
        std::vector<float> x(16384);
        for (int t = 0; t < 16384; t++)
            x[static_cast<size_t>(t)] = static_cast<float>(0.3 * std::sin(2 * 3.14159265358979323846 * (110.0 * (i + 1) + 40.0 * t / 16384) * t / 48000.0) * std::exp(-t / (6000.0 * (i + 1))));
        for (int t = 0; t < 16384; t++)
            pool.target.push_back(static_cast<float>(0.2 * std::tanh(4.0 * x[static_cast<size_t>((t + 16384 - 3) % 16384)]) + static_cast<float>(0.01f * x[static_cast<size_t>(t)])));
        pool.input.insert(pool.input.end(), x.begin(), x.end());
    }
    Pool tones = pool;  // a cleaner Full than the model, up to 0 dBFS as toneLevels
    for (size_t t = 0; t < tones.input.size(); t++)
        tones.target[t] = tones.input[t] = static_cast<float>(.25 * static_cast<double>(1 + t / 16384) * std::sin(2 * 3.14159265358979323846 * static_cast<double>(t % 48) / 48));
    const Pool music = pool;
    pool.tones = std::make_shared<Pool>(std::move(tones));
    Model model({"biquad", "clip", "biquad", "kfir", "clip", "biquad"}, pool.knobs, {2, 1}, 5, -1, Setting{}.table, true);
    size_t pairs = 0;  // the last layer's: after the clips, so no clip sees another level
    for (const auto& [name, at] : model.names)
        pairs = name.ends_with("level_mix") ? static_cast<size_t>(at + 3) : pairs;
    std::fill_n(model.theta.begin() + static_cast<std::ptrdiff_t>(pairs), 3, .1);
    model.eqLayer = 5;
    model.tied = false;
    std::vector<double> gradient;
    lossAndGradient(model, Kind::drive, pool, {0, 1, 2, 3}, 16384, 8192, &gradient, 2);
    double total = 0;
    for (const double g : gradient)
        total += g * g;
    bool ok = total > 0;
    for (size_t i = 0; i < model.names.size(); i++) {
        const size_t from = static_cast<size_t>(model.names[i].second), to = i + 1 < model.names.size() ? static_cast<size_t>(model.names[i + 1].second) : model.theta.size();
        double norm = 0;
        for (size_t j = from; j < to; j++)
            norm += gradient[j] * gradient[j];
        if (norm == 0)  // the prune masks' groups and the clip values only the export reads
            continue;
        norm = std::sqrt(norm);
        constexpr double h = 1e-3;  // the table's kinks: a sine's peaks dwell on a knot, so a wider step averages slopes
        Model up = model, down = model;
        for (size_t j = from; j < to; j++) {
            up.theta[j] += h * gradient[j] / norm;
            down.theta[j] -= h * gradient[j] / norm;
        }
        const auto& name = model.names[i].first;  // the tones move only a clip's table, drive and bias
        const Pool& on = name.ends_with("clip_table") || name.ends_with("input_gain_raw") || name.ends_with("clip_bias_raw") ? pool : music;
        const double central = (lossAndGradient(up, Kind::drive, on, {0, 1, 2, 3}, 16384, 8192, nullptr, 2) -
                                lossAndGradient(down, Kind::drive, on, {0, 1, 2, 3}, 16384, 8192, nullptr, 2)) / (2 * h);
        if (std::fabs(central - norm) > .1 * norm + 1e-3 * std::sqrt(total)) {
            std::printf("%s: gradient %.6g, central difference %.6g\n", model.names[i].first.c_str(), norm, central);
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

    const double knots[] = {-1, -.9, -.5, 0, .2, .21, .9, 1};
    wdf::Hermite<double> cubic[8];
    livewdf::lite::clipTable(knots, 8, 4.).monotone(cubic);
    const auto smooth = livewdf::lite::clipTable(knots, 8, 4., cubic), straight = livewdf::lite::clipTable(knots, 8, 4.);
    bool monotone = true;
    for (double x = -6, before = -2; x <= 6; before = smooth.at(x), x += 1e-3)
        monotone = monotone && smooth.at(x) >= before && (std::fabs(x) < 4 || std::fabs(smooth.at(x) - straight.at(x)) < 1e-12);
    std::printf("smooth clip table: %s\n", monotone ? "monotone, straight past the ends" : "not monotone or bent past the ends");
    ok = ok && monotone;

    std::atomic<bool> cancel{false}, started{false};
    std::chrono::steady_clock::time_point asked;
    Result stopped;
    std::thread fitting([&] { stopped = fit(Kind::drive, pool, 2, cancel, [&](const Progress&) { started = true; }); });
    while (!started)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    asked = std::chrono::steady_clock::now();
    cancel = true;
    fitting.join();
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - asked).count();
    std::printf("cancelled fit returned in %.3f s\n", seconds);
    ok = ok && seconds < 1 && stopped.outcome == Result::Outcome::cancelled && stopped.profileJson.empty();

    // a Full that is a straight line leaves no bend in the clip's table, which starts as a soft clip
    Pool line = pool, held = *pool.tones;
    line.category = "power";
    for (int copy = 1; copy < 4; copy++) {
        line.positions.insert(line.positions.end(), pool.positions.begin(), pool.positions.end());
        for (const float x : pool.input)
            line.input.push_back(x / static_cast<float>(copy + 1));
    }
    line.target = line.input;
    line.tones = std::make_shared<Pool>(std::move(held));
    cancel = false;
    const auto json = fit(Kind::power, line, 2, cancel, nullptr).profileJson;
    const auto from = json.find("\"clip_table\": [");
    std::vector<double> table;
    for (const char* p = from == std::string::npos ? "]" : json.c_str() + from + 15; *p != ']';) {
        char* end = nullptr;
        table.push_back(std::strtod(p + 1, &end));
        p = end;
    }
    double bend = 0;
    for (size_t j = 1; j + 1 < table.size(); j++)
        bend = std::max(bend, std::fabs(table[j - 1] - 2 * table[j] + table[j + 1]) / (table.back() - table.front()));
    std::printf("table of a straight Full: %zu knots, largest bend %.2g of its span\n", table.size(), bend);
    ok = ok && table.size() > 2 && bend < 1e-3;
    return ok ? 0 : 1;
}
