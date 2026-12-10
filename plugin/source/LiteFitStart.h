// The direct fit's start (LiteFit.cpp includes this inside its anonymous namespace): per stage family (plain clips; for a drive
// also the rectifier) the linear chain from the spectral seed on every fourth list piece (Eichas, Moeller and Zoelzer, DAFx-17:
// the small-signal filters first), the output gain by least squares with its sign as the polarity; and a type prior, every clip
// and rectifier stage at the median of other devices' shipped Lites of the kind and pattern with each stage's small-signal gain
// kept. The lowest loss on the whole list is the start. Probing Full with multisines and fitting the clips on them was tried and
// scored worse on the list (directfit-2026-12-10/cpp-start/README.md).

double median(std::vector<double> v) {
    std::ranges::sort(v);
    return v.size() % 2 ? v[v.size() / 2] : .5 * (v[v.size() / 2 - 1] + v[v.size() / 2]);
}

template <typename Fresh, typename Seed>
std::pair<double, Model> measuredStart(Kind kind, const Pool& pool, const std::vector<int>& pieces, const Batch& first, Kernel& kernel,
                                       const std::vector<std::string>& shape, const Fresh& fresh, const Seed& seed,
                                       const std::function<void(const std::string&)>& log) {
    std::vector<int> quarter, few;
    for (size_t j = 0; j < pieces.size(); j += 4)
        (j % 8 ? quarter : few).push_back(pieces[j]);
    quarter.insert(quarter.end(), few.begin(), few.end());
    const auto align = [&](Model& m) {  // the output gain on every eighth list piece, a negative fit flips the polarity
        const auto out = kernel.forward(m, pool, few, chunk);
        double pp = 0, pt = 0;
        for (size_t j = 0; j < few.size(); j++) {
            const float* y = pool.target.data() + static_cast<size_t>(few[j] + 1) * static_cast<size_t>(pool.length) - chunk;
            for (int t = 0; t < chunk; t++) {
                const double p = out[j * chunk + static_cast<size_t>(t)];
                pp += p * p;
                pt += p * y[t];
            }
        }
        if (pt < 0)
            m.polarity = -m.polarity;
        m.theta[static_cast<size_t>(m.layer.back().out)] += std::log(pp <= 1e-12 ? 1.0 : std::clamp(std::fabs(pt) / pp, 1e-3, 1e3));
        return kernel.evaluate(m, pool, first, nullptr);
    };
    std::vector<std::vector<std::string>> families{shape};
    if (kind == Kind::drive) {  // a full-wave rectifier (octave fuzz) after the first filter
        families.push_back(shape);
        families.back().insert(families.back().begin() + 3, "rect");
    }
    std::pair<double, Model> best{INFINITY, fresh(shape)};
    Model seeded = best.second;
    for (const auto& layers : families) {
        Model m = seed(fresh(layers), pool, quarter), unaligned = m;
        const double loss = align(m);
        log("start " + std::string(layers.size() > shape.size() ? "rect" : "clip") + ": list loss " + number(loss));
        if (loss < best.first) {
            best = {loss, std::move(m)};
            seeded = std::move(unaligned);
        }
    }
    std::vector<Model> shipped;
    for (const auto& text : pool.priors)
        if (const juce::var d = juce::JSON::parse(juce::String(text)); d["layer_pattern"].isArray() && d["layers"].isArray() &&
            d["layer_pattern"].size() == static_cast<int>(seeded.pattern.size()) &&
            std::ranges::all_of(*d["layers"].getArray(), [](const juce::var& l) { return l["layer_mode"] != "biquad" || l["biquad_sections"].size() == sections; }))
            if (Model q = loadProfile(text, seeded.curvePoints); q.pattern == seeded.pattern)
                shipped.push_back(std::move(q));
    if (shipped.empty())
        return best;
    using Field = int Model::Layer::*;
    for (size_t l = 0; l < seeded.layer.size(); l++) {
        const auto& at = seeded.layer[l];
        const double gain = at.in >= 0 ? seeded.theta[static_cast<size_t>(at.in)] + seeded.theta[static_cast<size_t>(at.out)] : 0;
        for (const Field f : {&Model::Layer::in, &Model::Layer::over, &Model::Layer::threshold, &Model::Layer::sharpness, &Model::Layer::shape,
                              &Model::Layer::texture, &Model::Layer::leak, &Model::Layer::knee, &Model::Layer::bias, &Model::Layer::rect})
            for (int k = 0; at.*f >= 0 && k < (f == &Model::Layer::rect ? 6 : 1); k++) {
                std::vector<double> v;
                for (const auto& q : shipped)
                    if (const double x = q.theta[static_cast<size_t>(q.layer[l].*f + k)]; std::isfinite(x))
                        v.push_back(x);
                if (!v.empty())
                    seeded.theta[static_cast<size_t>(at.*f + k)] = median(v);
            }
        if (at.in >= 0)
            seeded.theta[static_cast<size_t>(at.out)] = gain - seeded.theta[static_cast<size_t>(at.in)];
    }
    const double loss = align(seeded);
    log("start: type prior of " + std::to_string(shipped.size()) + " list loss " + number(loss));
    return loss < best.first ? std::pair{loss, std::move(seeded)} : best;
}
