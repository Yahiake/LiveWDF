#include "TremoloLite.h"

#include "format/MainsSupply.h"

#include <algorithm>
#include <chrono>
#include <numbers>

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

std::string netOf(const wdf::LiveWDFDocument& doc, const std::string& part, const std::string& pin) {
    const auto found = std::ranges::find(doc.components, part, &wdf::SchematicComponent::id);
    return found == doc.components.end() || !found->pins.contains(pin) ? std::string() : found->pins.at(pin);
}

// The drawn power or preamp section's gain for a small 1 kHz sine from its DC operating point, `ohms` held on `ldr`.
double measure(const wdf::LiveWDFDocument& doc, bool power, double rate, const std::string& ldr = {}, double ohms = 0.) {
    wdf::LiveWDFDocument section;
    std::string error;
    try {
        if (!(power ? doc.makePowerAmpDocument(section, error) : doc.makePreampDocument(section, error)))
            return 0.;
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
            engine.setControlledResistance(ldr, ohms);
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
    const auto colon = spec_.gain.find(':');
    grid_ = colon != std::string::npos;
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
    at_ = grid_ ? engine_->nodeIndex(netOf(doc, spec_.gain.substr(0, colon), spec_.gain.substr(colon + 1)))
                : engine_->controlledResistorIndexByName(spec_.gain);
    // The oscillator's plate carries no signal in Full either, so it times the cycles and Full's oscillator.
    const auto oscillator = std::ranges::find(cut.components, "triode", &wdf::SchematicComponent::type);
    if (at_ < 0 || oscillator == cut.components.end() || (plate_ = engine_->nodeIndex(plateNet_ = netOf(doc, oscillator->id, "plate"))) < 0)
        return false;
    if (!grid_) {
        const auto pot = std::ranges::find_if(doc.components, [&, shunted = netOf(doc, spec_.gain, "a")](const auto& part) {
            return part.type == "pot" && netOf(doc, part.id, "wiper") == shunted;
        });
        const int index = pot == doc.components.end() ? -1 : engine_->potIndexByName(pot->id);
        if (index < 0)
            return false;
        pot_ = engine_->pots()[static_cast<size_t>(index)];
        potKnob_ = knob(pot->id);
        // With the pot fully up its top leg is all between the LDR and the signal, so a lit LDR reads clearest.
        auto up = doc;
        std::ranges::find(up.components, pot->id, &wdf::SchematicComponent::id)->values["pos"] = 1.;
        const double ratio = measure(up, power, rate, spec_.gain, 1e3) / measure(up, power, rate, spec_.gain, 1e12);
        const auto [top, bottom] = wdf::Pot::resistances(pot_.totalResistance, 1., pot_.taper, pot_.taperMid);
        outside_ = (1. / (top + bottom) - ratio / (top + bottom * 1e3 / (bottom + 1e3))) / (ratio - 1.);
        if (!(outside_ > 0.) || !std::isfinite(outside_))
            return false;
    } else {
        auto off = doc;
        std::erase_if(off.components, [&](const auto& part) { return covers(spec_, part) && part.properties.contains("enabledBy"); });
        const auto rail = std::ranges::find(off.components, spec_.bias, &wdf::SchematicComponent::id);
        if (rail == off.components.end() || !rail->values.contains("dc"))
            return false;
        const double rest = rail->values.at("dc");
        for (int step = -3; step <= 3; ++step) {
            volts_.push_back(rail->values["dc"] = rest + step * std::abs(rest) / 4.);
            gains_.push_back(measure(off, power, rate));
        }
        if (!(gains_[3] > 0.))
            return false;
    }
    // The LDR's pot only sets the gain law, read live, so moving it records nothing.
    for (size_t pot = 0; pot < engine_->pots().size(); ++pot)
        if (const auto* position = knob(engine_->pots()[pot].name); position != nullptr && position != potKnob_)
            knobs_.emplace_back(static_cast<int>(pot), position);
    record();
    refresher_ = std::thread([this] {
        while (!stop_.load(std::memory_order_relaxed)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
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

void TremoloLite::bindFull(const wdf::Engine& full) {
    full_ = full.nodeIndex(plateNet_);
}

void TremoloLite::record() {
    // The first records the document's positions, which a load gives the knobs after this.
    std::vector<std::pair<int, double>> moves;
    for (const auto& [pot, knob] : knobs_)
        if (const float at = knob->load(std::memory_order_relaxed); at != static_cast<float>(engine_->pots()[static_cast<size_t>(pot)].position))
            moves.emplace_back(pot, at);
    const bool first = std::isnan(mid_);
    if (first)
        moves.clear();
    else if (moves.empty())
        return;
    engine_->setParametersByIndex(moves, {}, {});
    // A cycle ends where the plate, once well under the last one's middle, rises through it; a starting oscillator gets a second.
    std::vector<float> trace;
    const auto cycle = [&] {
        trace.clear();
        double lo = HUGE_VAL, hi = -HUGE_VAL;
        for (bool low = false; trace.size() < static_cast<size_t>(rate_);) {
            const auto& nodes = engine_->step(sources_);
            const double plate = nodes[static_cast<size_t>(plate_)];
            trace.push_back(static_cast<float>(grid_ ? nodes[static_cast<size_t>(at_)] : engine_->controlledResistanceValues()[static_cast<size_t>(at_)]));
            lo = std::min(lo, plate);
            hi = std::max(hi, plate);
            if (low && plate >= mid_)
                break;
            low = low || plate < (lo_ + mid_) / 2.;
        }
        mid_ = (lo + hi) / 2.;
        lo_ = lo;
    };
    if (first)
        cycle();
    // The driver's cathode cap takes seconds to settle, closing in geometrically cycle by cycle, so Aitken extrapolation
    // jumps every cap to its periodic steady state; more rounds while a Speed change still moves the period.
    std::array<std::vector<double>, 3> seen;
    for (double round = 0., last = 0.; round < 2. || (round < 5. && std::abs(static_cast<double>(trace.size()) - last) > 2. + static_cast<double>(trace.size()) / 1e3); ++round) {
        for (auto& states : seen) {
            last = static_cast<double>(trace.size());
            cycle();
            states = engine_->capacitorStates();
        }
        for (size_t k = 0; k < seen[0].size(); ++k)
            if (const double d1 = seen[1][k] - seen[0][k], d2 = seen[2][k] - seen[1][k]; d1 * d2 > 0. && std::abs(d2) < .99 * std::abs(d1))
                engine_->setCapacitorState(k, seen[2][k] + d2 * d2 / (d1 - d2));
    }
    cycle();
    cycle();
    cycles_[static_cast<size_t>(back_)] = {std::move(trace), mid_, lo_};
    back_ = middle_.exchange(back_ | fresh) & ~fresh;
}

double TremoloLite::gain(double element) const noexcept {
    if (grid_) {
        const double v = std::clamp(element, volts_.front(), volts_.back());
        const auto i = static_cast<size_t>(std::clamp<std::ptrdiff_t>(std::ranges::upper_bound(volts_, v) - volts_.begin() - 1, 0, std::ssize(volts_) - 2));
        return (gains_[i] + (gains_[i + 1] - gains_[i]) * (v - volts_[i]) / (volts_[i + 1] - volts_[i])) / gains_[3];
    }
    const double position = potKnob_ != nullptr ? potKnob_->load(std::memory_order_relaxed) : pot_.position;
    const auto [top, bottom] = wdf::Pot::resistances(pot_.totalResistance, position, pot_.taper, pot_.taperMid);
    return (outside_ + 1. / (top + bottom)) / (outside_ + 1. / (top + bottom * element / (bottom + element)));
}

void TremoloLite::follow(int sample, const std::vector<double>& nodes) noexcept {
    if (full_ < 0)
        return;
    const auto& cycle = cycles_[static_cast<size_t>(front_)];
    const double v = nodes[static_cast<size_t>(full_)];
    rose_ = low_ && v >= cycle.mid ? sample : rose_;
    low_ = (low_ && v < cycle.mid) || v < (cycle.lo + cycle.mid) / 2.;
}

void TremoloLite::process(float* const* channels, int numChannels, int frames) noexcept {
    if (middle_.load(std::memory_order_relaxed) & fresh)
        front_ = middle_.exchange(front_) & ~fresh;
    const auto& cycle = cycles_[static_cast<size_t>(front_)].trace;
    if (cycle.empty())
        return;
    const double length = static_cast<double>(cycle.size());
    // A recorded cycle ends where the plate rose through its middle, so the sample after Full's rise starts it.
    if (const int rose = std::exchange(rose_, -1); rose >= 0)
        phase_ = 1. - std::fmod((rose + 1.) / length, 1.);
    for (int i = 0; i < frames; ++i) {
        phase_ = std::fmod(phase_, 1.);
        const double at = phase_ * length;
        const auto k = static_cast<size_t>(at);
        const auto g = static_cast<float>(gain(cycle[k] + (cycle[(k + 1) % cycle.size()] - cycle[k]) * (at - static_cast<double>(k))));
        for (int ch = 0; ch < numChannels; ++ch)
            channels[ch][i] *= g;
        phase_ += 1. / length;
    }
}

} // namespace livewdf
