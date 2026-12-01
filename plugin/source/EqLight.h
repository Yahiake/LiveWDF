#pragma once

#include "SuperSimplePowerAmp.h"
#include "spice/Circuit.h"

#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace wdf {
struct LiveWDFDocument;
} // namespace wdf

namespace livewdf {

/// An op-amp EQ's Light, or a dynamics device's whole audio path. Its biquad layers are derived, not fitted: the
/// engine's own step is linearised around the operating point (op-amps by their linear-region law, transistors and
/// tubes at their bias), and every stage on all paths from input to output closes a layer, an op-amp with its rail
/// clamp, any other stage with its static curve. A dynamics device's gain element sits between two such cascades:
/// a shunt element (photocells, a FET channel) feeds back through the network's impedance at its node, a VCA scales
/// the signal, each following its own device law driven through the network from the control rail. A knob move
/// derives again off the audio thread, and the new layers fade in.
class EqLight {
public:
    using Moves = std::vector<std::pair<int, double>>;
    /// The series stages in signal order and, for a dynamics device, where its gain element and sense pin sit.
    struct Plan {
        struct Point {
            enum class Kind { stage, shunt, vca, sense } kind;
            std::string part, net;
        };
        std::vector<Point> points;
        std::vector<std::string> element;
    };
    struct Biquad {
        double b1 = 0., b2 = 0., a1 = 0., a2 = 0., z1 = 0., z2 = 0.;
    };
    /// Biquads with b0 = 1 after a gain, so the share of the next output the next input does not set is known first.
    struct Cascade {
        std::vector<Biquad> sections;
        double gain = 1.;
        double memory() const noexcept;
        double process(double input) noexcept;
    };
    struct Cell {
        wdf::PhotoresistorControl law;
        double darkOhms = 1., attack = 1., release = 1., conductance = 0.;
    };
    struct Model {
        SuperSimplePowerAmp layers, after;
        double inputDc = 0., outputDc = 0.;
        int fadeSamples = 1;
        /// Above 1 an op-amp off the series path (a gyrator) rails before the series ones, which Light cannot follow.
        double gyratorRatio = 0.;

        enum class Element { none, cells, vca, jfet } element = Element::none;
        std::vector<Cell> cells;
        wdf::VcaControl vca;
        wdf::JfetModel jfet;
        /// The element's conductance where the layers were derived.
        double conductance = 0.;
        Cascade port, control, sense;
        double railDc = 0., controlDc = 0., senseDc = 0., senseVolts = 0.;
        // The sense branch leaves after layer `senseLayer` of `after` (or of `layers`), -1 being that cascade's input.
        int senseLayer = -1;
        bool senseAfter = false;
    };

    static std::optional<Plan> plan(const wdf::LiveWDFDocument& doc, const std::string& senseNet, std::string& error);
    static std::optional<Model> derive(const wdf::Circuit& circuit, double rate, const Moves& pots, const Moves& varRes,
                                       const Moves& resistors, const std::vector<double>& sources, size_t input,
                                       int output, const Plan& plan, int control, std::string& error);

    void offer(const Model& model);
    void clear();
    /// The output node's volts, or none before the first model arrives. `controlVolts` drives the gain element.
    std::optional<double> process(double inputVolts, double controlVolts = 0.) noexcept;
    /// The sense pin's volts after the last sample.
    double sense() const noexcept { return current_ ? current_->senseVolts : 0.; }

private:
    std::mutex mutex_;
    std::atomic<bool> hasPending_{false};
    // The audio thread swaps pointers only; the model it lets go waits in `pending_` to be freed off it.
    std::unique_ptr<Model> pending_, current_, next_;
    int fade_ = 0;
};

} // namespace livewdf
