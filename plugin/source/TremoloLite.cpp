#include "TremoloLite.h"

#include "format/MainsSupply.h"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <numbers>
#include <numeric>

namespace livewdf {
namespace {

std::vector<double> restingSources(const wdf::Circuit& circuit) {
    std::vector<double> sources;
    for (const auto& source : circuit.src)
        sources.push_back(source.dc);
    for (const auto& source : circuit.isrc)
        sources.push_back(source.dc);
    return sources;
}

// The section's gain at its output for a small 1 kHz sine from its DC operating point; `hold` runs before every step.
double measure(const wdf::LiveWDFDocument& section, double rate, const std::function<void(wdf::Engine&)>& hold) {
    try {
        auto circuit = section.toCircuit();
        wdf::replaceMainsSupplies(circuit, section, rate, true);
        wdf::Engine engine(circuit, rate);
        auto sources = restingSources(circuit);
        const auto in = static_cast<size_t>(std::ranges::find(circuit.src, section.inputId(), &wdf::Src::name) - circuit.src.begin());
        const int out = engine.nodeIndex(section.outputNet());
        if (in >= circuit.src.size() || out < 0)
            return 0.;
        const int settle = static_cast<int>(rate * .05), span = static_cast<int>(rate * .02);
        double re = 0., im = 0.;
        for (int i = 0; i < settle + span; ++i) {
            const double phase = 2. * std::numbers::pi * 1000. * i / rate;
            sources[in] = 1e-3 * std::sin(phase);
            hold(engine);
            const double v = engine.step(sources)[static_cast<size_t>(out)];
            re += i < settle ? 0. : v * std::cos(phase);
            im += i < settle ? 0. : v * std::sin(phase);
        }
        return std::hypot(re, im);
    } catch (const std::exception&) {
        return 0.;
    }
}

} // namespace

bool TremoloLite::load(const wdf::LiveWDFDocument& doc, const wdf::ProfileSection& section, double rate, const Knob& knob) {
    spec_ = section.tremolo;
    power = section.type == "power-amp";
    rate_ = rate;
    auto cut = doc;
    std::erase_if(cut.components, [&](const auto& part) { return !covers(spec_, part); });
    for (auto& part : cut.components)
        part.properties.erase("preampOnly");
    try {
        const auto circuit = cut.toCircuit();
        engine_ = std::make_unique<wdf::Engine>(circuit, rate);
        sources_ = restingSources(circuit);
    } catch (const std::exception&) {
        return false;
    }
    for (size_t pot = 0; pot < engine_->pots().size(); ++pot)
        if (const auto* position = knob(engine_->pots()[pot].name))
            knobs_.emplace_back(static_cast<int>(pot), position);
    const auto net = [&](const std::string& part, const std::string& pin) {
        const auto found = std::ranges::find(doc.components, part, &wdf::SchematicComponent::id);
        return found == doc.components.end() || !found->pins.contains(pin) ? std::string() : found->pins.at(pin);
    };
    const auto drawn = [&](const wdf::LiveWDFDocument& sheet) {
        wdf::LiveWDFDocument out;
        std::string error;
        return (power ? sheet.makePowerAmpDocument(out, error) : sheet.makePreampDocument(out, error)) ? out : wdf::LiveWDFDocument{};
    };
    if (const auto colon = spec_.gain.find(':'); colon == std::string::npos) {
        const auto shunted = net(spec_.gain, "a");
        const auto pot = std::ranges::find_if(doc.components, [&](const auto& part) {
            return part.type == "pot" && part.pins.contains("wiper") && part.pins.at("wiper") == shunted;
        });
        const int index = pot == doc.components.end() ? -1 : engine_->potIndexByName(pot->id);
        ldr_ = engine_->controlledResistorIndexByName(spec_.gain);
        if (ldr_ < 0 || index < 0)
            return false;
        pot_ = engine_->pots()[static_cast<size_t>(index)];
        potKnob_ = knob(pot->id);
        // With the pot fully up its top leg is all between the LDR and the signal, so a lit LDR reads clearest.
        auto up = doc;
        std::ranges::find(up.components, pot->id, &wdf::SchematicComponent::id)->values["pos"] = 1.;
        const auto playing = drawn(up);
        const auto level = [&](double ohms) {
            return measure(playing, rate, [&](wdf::Engine& engine) { engine.setControlledResistance(spec_.gain, ohms); });
        };
        const double ratio = level(1e3) / level(1e12);
        const auto [top, bottom] = wdf::Pot::resistances(pot_.totalResistance, 1., pot_.taper, pot_.taperMid);
        outside_ = (1. / (top + bottom) - ratio / (top + bottom * 1e3 / (bottom + 1e3))) / (ratio - 1.);
        if (!(outside_ > 0.) || !std::isfinite(outside_))
            return false;
    } else {
        grid_ = engine_->nodeIndex(net(spec_.gain.substr(0, colon), spec_.gain.substr(colon + 1)));
        // The section as fitted, the tremolo off, with its bias rail stepped around its own volts.
        auto off = doc;
        std::erase_if(off.components, [&](const auto& part) { return covers(spec_, part) && part.properties.contains("enabledBy"); });
        const auto rail = std::ranges::find(off.components, spec_.bias, &wdf::SchematicComponent::id);
        if (grid_ < 0 || rail == off.components.end() || !rail->values.contains("dc"))
            return false;
        const double rest = rail->values.at("dc");
        for (int step = -3; step <= 3; ++step) {
            volts_.push_back(rail->values["dc"] = rest + step * std::abs(rest) / 4.);
            gains_.push_back(measure(drawn(off), rate, [](wdf::Engine&) {}));
        }
        const double fitted = gains_[3];
        if (!(fitted > 0.))
            return false;
        for (auto& gain : gains_)
            gain /= fitted;
    }
    record();
    refresher_ = std::thread([this] {
        while (!stop_.load(std::memory_order_relaxed)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (!settled_ || std::ranges::any_of(knobs_, [&](const auto& knob) {
                    return knob.second->load(std::memory_order_relaxed) != engine_->pots()[static_cast<size_t>(knob.first)].position;
                }))
                record();
        }
    });
    return true;
}

TremoloLite::~TremoloLite() {
    stop_ = true;
    if (refresher_.joinable())
        refresher_.join();
}

bool TremoloLite::covers(const wdf::ProfileSection::Tremolo& tremolo, const wdf::SchematicComponent& part) {
    const auto gate = part.properties.find("enabledBy");
    return (gate != part.properties.end() && gate->second == tremolo.sw) || std::ranges::find(tremolo.parts, part.id) != tremolo.parts.end();
}

void TremoloLite::record() {
    std::vector<std::pair<int, double>> moves;
    for (const auto& [pot, knob] : knobs_)
        if (const double at = knob->load(std::memory_order_relaxed); at != engine_->pots()[static_cast<size_t>(pot)].position)
            moves.emplace_back(pot, at);
    settling_ = moves.empty() ? settling_ : 0;
    engine_->setParametersByIndex(moves, {}, {});
    const long long begun = stepped_;
    std::vector<double> trace;
    std::vector<size_t> up;
    const auto agree = [&] {
        const auto n = up.size();
        return n >= 3 && std::abs(static_cast<double>(up[n - 1] - up[n - 2]) - static_cast<double>(up[n - 2] - up[n - 3])) <= (up[n - 1] - up[n - 2]) / 20.;
    };
    // A quarter second at a time until two cycles agree, four seconds at most for an oscillator that stopped.
    for (int chunk = 0; chunk < 16 && !agree(); ++chunk) {
        for (int i = 0; i < static_cast<int>(rate_ / 4.); ++i, ++stepped_) {
            const auto& nodes = engine_->step(sources_);
            trace.push_back(grid_ >= 0 ? nodes[static_cast<size_t>(grid_)] : engine_->controlledResistanceValues()[static_cast<size_t>(ldr_)]);
        }
        const auto last = trace.end() - std::min<std::ptrdiff_t>(std::ssize(trace), static_cast<std::ptrdiff_t>(rate_));
        const double mean = std::accumulate(last, trace.end(), 0.) / static_cast<double>(trace.end() - last);
        up.clear();
        for (size_t i = 1; i < trace.size(); ++i)
            if (trace[i - 1] < mean && trace[i] >= mean)
                up.push_back(i);
    }
    const size_t from = agree() ? up[up.size() - 2] : trace.size() - 1, to = agree() ? up.back() : trace.size();
    cycles_[static_cast<size_t>(back_)].assign(trace.begin() + static_cast<std::ptrdiff_t>(from), trace.begin() + static_cast<std::ptrdiff_t>(to));
    // The first cycle lines up with an exact circuit that started with the cut, as Full did.
    if (begun == 0)
        phase_ = std::fmod(-static_cast<double>(from) / static_cast<double>(to - from), 1.) + 1.;
    back_ = middle_.exchange(back_ | fresh) & ~fresh;
    // Its slow cathode bias settles for seconds, so the cycle is recorded again from where it got until two agree closely.
    settled_ = std::abs(static_cast<double>(to - from) - static_cast<double>(period_)) <= 2. + (to - from) / 500.
        || (settling_ += stepped_ - begun) > 15 * rate_;
    period_ = to - from;
}

double TremoloLite::gain(double element) const noexcept {
    if (grid_ >= 0) {
        const double v = std::clamp(element, volts_.front(), volts_.back());
        const auto i = static_cast<size_t>(std::clamp<std::ptrdiff_t>(std::ranges::upper_bound(volts_, v) - volts_.begin() - 1, 0, std::ssize(volts_) - 2));
        return gains_[i] + (gains_[i + 1] - gains_[i]) * (v - volts_[i]) / (volts_[i + 1] - volts_[i]);
    }
    const double position = potKnob_ != nullptr ? potKnob_->load(std::memory_order_relaxed) : pot_.position;
    const auto [top, bottom] = wdf::Pot::resistances(pot_.totalResistance, position, pot_.taper, pot_.taperMid);
    return (outside_ + 1. / (top + bottom)) / (outside_ + 1. / (top + bottom * element / (bottom + element)));
}

void TremoloLite::process(float* const* channels, int numChannels, int frames) noexcept {
    if (middle_.load(std::memory_order_relaxed) & fresh)
        front_ = middle_.exchange(front_) & ~fresh;
    const auto& cycle = cycles_[static_cast<size_t>(front_)];
    if (cycle.empty())
        return;
    const double length = static_cast<double>(cycle.size());
    for (int i = 0; i < frames; ++i) {
        phase_ = std::fmod(phase_, 1.);
        const double at = phase_ * length;
        const auto k = static_cast<size_t>(at);
        const double element = cycle[k] + (cycle[(k + 1) % cycle.size()] - cycle[k]) * (at - static_cast<double>(k));
        const auto g = static_cast<float>(gain(element));
        for (int ch = 0; ch < numChannels; ++ch)
            channels[ch][i] *= g;
        phase_ += 1. / length;
    }
}

} // namespace livewdf
