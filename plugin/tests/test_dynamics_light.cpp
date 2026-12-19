#include "../source/DynamicsLight.h"

#include <cmath>
#include <cstdio>

// A switch that moves a law plays at each throw: the Ratio switch scales the control map, one value per throw.
int main() {
    livewdf::DynamicsLight lite;
    const bool loaded = lite.load(R"({"format": "livewdf-dynamics-light", "removed": ["D1"], "sense": {"part": "R1", "pin": 0},
        "control": {"part": "C1", "pin": 0}, "quiescent_volts": 0, "knots": [0], "slopes": [1],
        "attack": {"knob": "", "values": [0.001]}, "release": {"knob": "", "values": [0.1]}, "gain": {"knob": "", "values": [1]},
        "peak_gain": {"knob": "", "values": [1]}, "scale": {"knob": "", "values": [1], "by": [{"knob": "Ratio", "values": [1, 2, 4]}]}})");
    const int ratio = lite.switchKnobIndex("Ratio", 3);
    if (!loaded || ratio < 0 || lite.switchKnobIndex("Ratio", 2) >= 0)
        return std::puts("the Ratio switch has no law"), 1;
    double control[3];
    for (int position = 0; position < 3; ++position) {
        lite.setKnob(ratio, position / 2.f);
        lite.prepare(48000);
        lite.reset();
        for (int i = 0; i < 4800; ++i)
            control[position] = lite.process(std::sin(i * .13));
    }
    const bool ok = std::abs(control[1] / control[0] - 2) < 1e-6 && std::abs(control[2] / control[0] - 4) < 1e-6;
    std::printf("control at the throws %g %g %g\n", control[0], control[1], control[2]);
    return ok ? 0 : 1;
}
