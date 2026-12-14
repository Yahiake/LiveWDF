// The direct fit's start (LiteFit.cpp includes this inside its anonymous namespace): the fixed shape's linear chain from the
// spectral seed on every fourth list piece (Eichas, Moeller and Zoelzer, DAFx-17: the small-signal filters first), the output gain
// by least squares with its sign as the polarity; and a type prior, every clip stage at the median of other devices' shipped
// Lites of the kind and pattern with each stage's small-signal gain kept. The lower loss on the whole list is the start. Probing
// Full with multisines and fitting the clips on them was tried and scored worse on the list (directfit-2026-12-10/cpp-start/README.md).

double median(std::vector<double> v) {
    std::ranges::sort(v);
    return v.size() % 2 ? v[v.size() / 2] : .5 * (v[v.size() / 2 - 1] + v[v.size() / 2]);
}

template <typename Fresh, typename Seed>
std::pair<double, Model> measuredStart(const Pool& pool, const std::vector<int>& pieces, const Batch& first, Kernel& kernel,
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
    std::pair<double, Model> best{INFINITY, fresh(shape)};
    Model seeded = seed(fresh(shape), pool, quarter);
    // the gain before and after a clip is a flat direction the optimiser leaves where the order put it, too little drive plays
    // too little compression: the first clip's split on a grid, its small-signal gain kept
    const size_t c = static_cast<size_t>(std::ranges::find(seeded.pattern, clip) - seeded.pattern.begin());
    for (int db = -12; db <= 48; db += 6) {
        Model m = seeded;
        double drive = 0;
        if (c > 0 && c < m.layer.size()) {
            m.theta[static_cast<size_t>(m.layer[c].in)] += db * std::numbers::ln10 / 20;
            m.theta[static_cast<size_t>(m.layer[c].out)] -= db * std::numbers::ln10 / 20;
            drive = 20 / std::numbers::ln10 * (m.theta[static_cast<size_t>(m.layer[c].in)] + m.theta[static_cast<size_t>(m.layer[c - 1].out)]);
        }
        const double listLoss = align(m);
        log("start clip drive " + number(drive) + " dB: list loss " + number(listLoss));
        if (listLoss < best.first)
            best = {listLoss, std::move(m)};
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
                              &Model::Layer::texture, &Model::Layer::leak, &Model::Layer::knee, &Model::Layer::bias})
            if (at.*f >= 0) {
                std::vector<double> v;
                for (const auto& q : shipped)
                    if (const double x = q.theta[static_cast<size_t>(q.layer[l].*f)]; std::isfinite(x))
                        v.push_back(x);
                if (!v.empty())
                    seeded.theta[static_cast<size_t>(at.*f)] = median(v);
            }
        if (at.in >= 0)
            seeded.theta[static_cast<size_t>(at.out)] = gain - seeded.theta[static_cast<size_t>(at.in)];
    }
    const double loss = align(seeded);
    log("start: type prior of " + std::to_string(shipped.size()) + " list loss " + number(loss));
    return loss < best.first ? std::pair{loss, std::move(seeded)} : best;
}
