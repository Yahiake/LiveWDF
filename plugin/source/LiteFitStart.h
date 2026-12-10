// The direct fit's start measured on Full itself (LiteFit.cpp includes this inside its anonymous namespace), in the order of
// Eichas, Moeller and Zoelzer, DAFx-17: the linear chain from a small-signal measurement, a grid over the clip drive, the nonlinear
// part fitted on multisines at stepped levels with the filters held, then (the caller) everything on guitar. The probes are
// random-phase multisines (Schoukens, Vaes and Pintelon 2016) at the default knobs and at each knob's ends, at a small-signal level
// and at the training list's own input levels; the stage family (plain clips or a rectifier) is the one that fits the probes
// best. A type prior, other devices' shipped Lites at their median, competes with it on the list.

// a curve the probes read at a few fractional indices xs: every point onto the polyline through what those read
void fillCurve(double* v, int points, std::vector<double> xs) {
    std::ranges::sort(xs);
    xs.erase(std::unique(xs.begin(), xs.end(), [](double a, double b) { return b - a < 1e-9; }), xs.end());
    std::vector<double> ys;
    for (const double x : xs) {
        const int i = std::min(static_cast<int>(x), points - 2);
        ys.push_back(v[i] + (v[i + 1] - v[i]) * (x - i));
    }
    for (int i = 0; xs.size() > 1 && i < points; i++) {
        size_t a = 0;
        while (a + 2 < xs.size() && i > xs[a + 1])
            a++;
        v[i] = ys[a] + (ys[a + 1] - ys[a]) * (i - xs[a]) / (xs[a + 1] - xs[a]);
    }
}

double median(std::vector<double> v) {
    std::ranges::sort(v);
    return v.size() % 2 ? v[v.size() / 2] : .5 * (v[v.size() / 2 - 1] + v[v.size() / 2]);
}

template <typename Fresh, typename Seed, typename Drive>
std::optional<std::pair<double, Model>> measuredStart(Kind kind, const Pool& pool, const std::vector<int>& pieces, const Batch& first, Kernel& kernel,
                                                      const std::vector<std::string>& shape, const Fresh& fresh, const Seed& seed, const Drive& drive,
                                                      const std::function<void(const std::string&)>& log) {
    const auto began = std::chrono::steady_clock::now();
    const auto seconds = [&] { return number(std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count()); };
    std::vector<double> rms;  // the list's input levels
    for (const int piece : pieces) {
        const float* x = pool.input.data() + static_cast<size_t>(piece + 1) * static_cast<size_t>(pool.length) - chunk;
        rms.push_back(std::sqrt(std::inner_product(x, x + chunk, x, 0.0) / chunk));
    }
    std::ranges::sort(rms);
    const auto quantile = [&](double q) { return rms[static_cast<size_t>(q * static_cast<double>(rms.size() - 1))]; };
    const double small = std::getenv("LIVEWDF_START_SMALL") ? quantile(std::atof(std::getenv("LIVEWDF_START_SMALL"))) : quantile(.5) * .01;
    std::vector<double> wave(2 * chunk);  // lines of the chunk's own grid, log-spaced over the seed bands, at equal amplitude
    std::mt19937 phases(11);
    for (int i = 0, last = 0; i < 64; i++)
        if (const int k = static_cast<int>(std::lround(seedEdge(seedBands * i / 63.0) * chunk / sampleRate)); k > last) {
            last = k;
            const double phase = 2 * pi * phases() / 4294967296.0;
            for (size_t t = 0; t < wave.size(); t++)
                wave[t] += std::cos(2 * pi * k * static_cast<double>(t) / chunk + phase);
        }
    const double norm = std::sqrt(std::inner_product(wave.begin(), wave.end(), wave.begin(), 0.0) / static_cast<double>(wave.size()));

    Pool probe;
    probe.knobs = pool.knobs;
    probe.length = 2 * chunk;
    std::vector<int> quiet, all;
    const auto add = [&](std::vector<float> row, int knob, double at, double level) {
        if (knob >= 0)
            row[static_cast<size_t>(knob)] = static_cast<float>(at);
        (level <= small ? quiet : all).push_back(probe.pieces());
        probe.positions.insert(probe.positions.end(), row.begin(), row.end());
        for (const double v : wave)
            probe.input.push_back(static_cast<float>(v / norm * level));
    };
    std::vector<float> defaults;
    for (const auto& k : pool.knobs)
        defaults.push_back(static_cast<float>(k.defaultValue));
    const auto low = [&](int j) { return pool.knobs[static_cast<size_t>(j)].level ? .15 : 0.0; };  // a level knob's low end the pool's
    for (const double level : {small, quantile(.25), quantile(.75), rms.back()})
        add(defaults, -1, 0, level);
    for (int j = 0; j < static_cast<int>(pool.knobs.size()); j++)
        for (const double end : {low(j), 1.0})
            for (const double level : {small, rms.back()})
                if (!pool.knobs[static_cast<size_t>(j)].isSwitch)
                    add(defaults, j, end, level);
    for (int i = 0; probe.pieces() % lanes; i++)
        add(defaults, -1, 0, quantile(.1 + .1 * i));
    all.insert(all.end(), quiet.begin(), quiet.end());
    if (!pool.full || !pool.full(probe.knobs, probe.positions, probe.input, probe.target, probe.length))
        return std::nullopt;
    log("start: " + std::to_string(probe.pieces()) + " probes through Full, " + seconds() + " s");
    const char* data = std::getenv("LIVEWDF_START_DATA");  // DEBUG: "list" fits on list pieces instead of the probes
    std::vector<int> sub, seedOn;
    for (size_t j = 0; data && j < pieces.size(); j += pieces.size() / std::atoi(data))
        sub.push_back(pieces[j]);
    for (size_t j = 0; data && j < pieces.size(); j += 4)
        seedOn.push_back(pieces[j]);
    const Pool& on = data ? pool : probe;
    const std::vector<int>& alignOn = data ? sub : all;
    const Batch probes = data ? kernel.batch(pool, sub, 2 * chunk, chunk, true) : kernel.batch(probe, all, 2 * chunk, chunk, false);

    const auto align = [&](Model& m, const Pool& on, const std::vector<int>& which) {  // the output gain by least squares, its sign the polarity
        const auto out = kernel.forward(m, on, which, chunk);
        double pp = 0, pt = 0;
        for (size_t j = 0; j < which.size(); j++) {
            const float* y = on.target.data() + static_cast<size_t>(which[j] + 1) * static_cast<size_t>(on.length) - chunk;
            for (int t = 0; t < chunk; t++) {
                const double p = out[j * chunk + static_cast<size_t>(t)];
                pp += p * p;
                pt += p * y[t];
            }
        }
        if (pt < 0)
            m.polarity = -m.polarity;
        m.theta[static_cast<size_t>(m.layer.back().out)] += std::log(pp <= 1e-12 ? 1.0 : std::clamp(std::fabs(pt) / pp, .05, 20.0));
    };
    const auto fitNonlinear = [&](Model& m, int iterations) {  // the filters stay as measured
        std::vector<char> held(m.theta.size(), 0);
        for (size_t l = 0; l < m.pattern.size(); l++) {
            const auto& at = m.layer[l];
            if (m.pattern[l] == biquad) {
                for (const int i : {at.freq, at.gain, at.q})
                    std::fill_n(held.begin() + i, sections, 1);
                std::fill_n(held.begin() + at.eq, sections * 2 * static_cast<int>(m.knobs.size()), 1);
            } else if (m.pattern[l] == kfir)
                std::fill_n(held.begin() + at.taps, kernelSize << m.kfirKnobs.size(), 1);
        }
        const Objective objective = [&](const Vec& x, Vec& g) {
            m.theta = x;
            const double loss = kernel.evaluate(m, on, probes, &g);
            for (size_t i = 0; i < g.size(); i++)
                g[i] = held[i] ? 0 : g[i];
            return loss;
        };
        m.theta = lbfgs(objective, m.theta, iterations, [](int, double, int) {});
    };
    const auto fill = [&](Model& m) {  // knob curves and K rows between the probed positions
        for (int j = 0; j < static_cast<int>(m.knobs.size()); j++) {
            std::vector<double> xs;
            for (const double p : {low(j), m.knobs[static_cast<size_t>(j)].defaultValue, 1.0})
                xs.push_back((m.knobWarp ? std::sqrt(p) : p) * (m.curvePoints - 1));
            if (!m.knobs[static_cast<size_t>(j)].isSwitch)
                fillCurve(m.theta.data() + m.curve + j * m.curvePoints, m.curvePoints, xs);
        }
        for (size_t l = 0; m.clipKnob >= 0 && l < m.layer.size(); l++)
            for (int c = 0; m.layer[l].kclip >= 0 && c < 3; c++)
                fillCurve(m.theta.data() + m.layer[l].kclip + c * maxCurve, maxCurve,
                          {low(m.clipKnob) * (maxCurve - 1), m.knobs[static_cast<size_t>(m.clipKnob)].defaultValue * (maxCurve - 1), maxCurve - 1.0});
    };

    std::vector<std::vector<std::string>> families{shape};
    if (kind == Kind::drive) {  // a full-wave rectifier (octave fuzz) after the first filter, the clips near-linear
        families.push_back(shape);
        families.back().insert(families.back().begin() + 3, "rect");
    }
    std::vector<int> few;  // every eighth list piece aligns a candidate's output gain
    for (size_t j = 0; j < pieces.size(); j += 8)
        few.push_back(pieces[j]);
    double loss = INFINITY;
    Model best = fresh(shape), measured = best;
    for (const auto& layers : families) {
        const bool rectified = layers.size() > shape.size();
        const Model seeded = seed(fresh(layers), on, data ? seedOn : quiet);
        log("DEBUG seeded " + seconds());
        Model chosen = seeded;
        double gridLoss = INFINITY;
        for (int i = 0; i < 13; i++) {
            Model c = seeded;
            drive(c, rectified ? 1.0 / 16 : .25 * std::pow(64.0, i / 12.0));
            if (rectified)  // the knee width, e^-9 to e^2
                c.theta[static_cast<size_t>(c.layer[3].rect + 4)] = -9 + 11.0 * i / 12;
            align(c, on, alignOn);
            if (const double loss = kernel.evaluate(c, on, probes, nullptr); loss < gridLoss) {
                gridLoss = loss;
                chosen = std::move(c);
            }
        }
        if (std::getenv("LIVEWDF_START_DEBUG")) { Model d = seeded; std::vector<int> f8; for (size_t j = 0; j < pieces.size(); j += 8) f8.push_back(pieces[j]); align(d, pool, f8); log("DEBUG seeded list " + number(kernel.evaluate(d, pool, first, nullptr))); d = chosen; align(d, pool, f8); log("DEBUG grid list " + number(kernel.evaluate(d, pool, first, nullptr))); }
        log("DEBUG grid " + seconds());
        fitNonlinear(chosen, std::getenv("LIVEWDF_START_ITS") ? std::atoi(std::getenv("LIVEWDF_START_ITS")) : 30);
        if (std::getenv("LIVEWDF_START_DEBUG")) { Model d = chosen; std::vector<int> f8; for (size_t j = 0; j < pieces.size(); j += 8) f8.push_back(pieces[j]); align(d, pool, f8); log("DEBUG fitted list " + number(kernel.evaluate(d, pool, first, nullptr))); }
        if (!data)
            fill(chosen);
        align(chosen, pool, few);
        const double listLoss = kernel.evaluate(chosen, pool, first, nullptr);
        log("start " + std::string(rectified ? "rect" : "clip") + ": probe loss grid " + number(gridLoss) + ", list loss " + number(listLoss) + ", " + seconds() + " s");
        if (listLoss < loss) {
            loss = listLoss;
            best = std::move(chosen);
            measured = seeded;
        }
    }
    std::vector<Model> shipped;
    for (const auto& text : pool.priors)
        if (const juce::var d = juce::JSON::parse(juce::String(text)); d["layer_pattern"].isArray() && d["layers"].isArray() &&
            d["layer_pattern"].size() == static_cast<int>(best.pattern.size()) &&
            std::ranges::all_of(*d["layers"].getArray(), [](const juce::var& l) { return l["layer_mode"] != "biquad" || l["biquad_sections"].size() == sections; }))
            if (Model q = loadProfile(text, best.curvePoints); q.pattern == best.pattern)
                shipped.push_back(std::move(q));
    if (!shipped.empty()) {  // every clip and rectifier stage at the shipped median, its small-signal gain (input times output) as measured
        Model prior = measured;
        using Field = int Model::Layer::*;
        for (size_t l = 0; l < prior.layer.size(); l++) {
            const auto& at = prior.layer[l];
            const double gain = at.in >= 0 ? prior.theta[static_cast<size_t>(at.in)] + prior.theta[static_cast<size_t>(at.out)] : 0;
            for (const Field f : {&Model::Layer::in, &Model::Layer::over, &Model::Layer::threshold, &Model::Layer::sharpness, &Model::Layer::shape,
                                  &Model::Layer::texture, &Model::Layer::leak, &Model::Layer::knee, &Model::Layer::bias, &Model::Layer::rect})
                for (int k = 0; at.*f >= 0 && k < (f == &Model::Layer::rect ? 6 : 1); k++) {
                    std::vector<double> v;
                    for (const auto& q : shipped)
                        if (const double x = q.theta[static_cast<size_t>(q.layer[l].*f + k)]; std::isfinite(x))
                            v.push_back(x);
                    if (!v.empty())
                        prior.theta[static_cast<size_t>(at.*f + k)] = median(v);
                }
            if (at.in >= 0)
                prior.theta[static_cast<size_t>(at.out)] = gain - prior.theta[static_cast<size_t>(at.in)];
        }
        align(prior, pool, few);
        const double priorLoss = kernel.evaluate(prior, pool, first, nullptr);
        log("start: list loss measured " + number(loss) + ", type prior of " + std::to_string(shipped.size()) + " " + number(priorLoss));
        if (priorLoss < loss) {
            loss = priorLoss;
            best = std::move(prior);
        }
    }
    log("start: " + seconds() + " s");
    return std::pair{loss, std::move(best)};
}
