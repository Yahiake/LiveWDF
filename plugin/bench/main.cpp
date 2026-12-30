#include "Bench.h"
#include "SolverLab.h"

namespace {

struct WavFlag {
    std::string_view name;
    int values;
    void (*set)(WavOptions& options, char** values);
};

const WavFlag wavFlags[] = {
    {"--wav", 1, [](WavOptions& o, char** v) { o.wav = juce::File(v[0]); }},
    {"--block", 1, [](WavOptions& o, char** v) { o.blockSize = std::stoi(v[0]); }},
    {"--accurate", 0, [](WavOptions& o, char**) { o.mode = BenchMode::Accurate; }},
    {"--live-preview", 0, [](WavOptions& o, char**) { o.mode = BenchMode::CompiledPreview; }},
    {"--no-power-profile", 0, [](WavOptions& o, char**) { o.powerProfile = false; }},
    {"--no-fallback", 0, [](WavOptions& o, char**) { o.timedFallback = false; }},
    {"--right-channel", 0, [](WavOptions& o, char**) { o.rightChannel = true; }},
    {"--paced", 0, [](WavOptions& o, char**) { o.paced = true; }},
    {"--like-app", 0, [](WavOptions& o, char**) { o.likeApp = true; }},
    {"--audio-cpu", 1, [](WavOptions& o, char** v) { o.audioCpu = std::stoi(v[0]); }},
    {"--slot-costs", 0, [](WavOptions& o, char**) { o.slotCosts = true; }},
    {"--set", 2, [](WavOptions& o, char** v) { o.settings.emplace_back(v[0], std::stof(v[1])); }},
    {"--set-at", 3, [](WavOptions& o, char** v) { o.moves.emplace_back(std::stoi(v[0]), v[1], std::stof(v[2])); }},
    {"--slot", 2, [](WavOptions& o, char** v) {
         o.slots.emplace_back(std::stoi(v[0]), juce::File::getCurrentWorkingDirectory().getChildFile(v[1])); }},
    {"--series", 1, [](WavOptions& o, char** v) { o.seriesPath = v[0]; }},
    {"--expect", 1, [](WavOptions& o, char** v) { o.expectPath = v[0]; }},
    {"--note-at", 3, [](WavOptions& o, char** v) {
         o.notes.addEvent(juce::MidiMessage::noteOn(1, std::stoi(v[1]), static_cast<juce::uint8>(std::stoi(v[2]))), std::stoi(v[0])); }},
    {"--note-off-at", 2, [](WavOptions& o, char** v) { o.notes.addEvent(juce::MidiMessage::noteOff(1, std::stoi(v[1])), std::stoi(v[0])); }},
    {"--bend-at", 2, [](WavOptions& o, char** v) { o.notes.addEvent(juce::MidiMessage::pitchWheel(1, std::stoi(v[1])), std::stoi(v[0])); }},
    {"--lite-fallback-off", 0, [](WavOptions&, char**) { livewdf::liteFallback::on = false; }},
    {"--force-fallback", 1, [](WavOptions& o, char** v) { o.forceFallbackEvery = std::stoi(v[0]); }},
    {"--force-fallback-at", 1, [](WavOptions& o, char** v) { o.forceFallbackAt.insert(std::stoi(v[0])); }},
};

std::optional<WavOptions> parseWav(int argc, char** argv) {
    WavOptions options;
    for (int i = 2; i < argc; ++i) {
        const auto flag = std::ranges::find(wavFlags, std::string_view(argv[i]), &WavFlag::name);
        if (flag == std::end(wavFlags) || i + flag->values >= argc)
            return {};
        flag->set(options, argv + i + 1);
        i += flag->values;
    }
    if (options.wav == juce::File())
        return {};
    return options;
}

const BenchCommand* findCommand(bool circuit, int argc, char** argv) {
    const int at = circuit ? 2 : 1;
    for (const auto commands : {checkCommands(), fitCommands(), engineCommands(), uiCommands()})
        for (const auto& command : commands)
            if (command.circuit == circuit && argc > at && argv[at] == command.flag && argc >= command.minArgc && argc <= command.maxArgc)
                return &command;
    return nullptr;
}

int usage() {
    std::printf("usage: LiveWDF_PluginBench <circuit.livewdf> --wav <file> [--block <n>] [--accurate | --live-preview] "
                "[--no-power-profile] [--no-fallback] [--lite-fallback-off] [--paced] [--like-app [--audio-cpu <n>]] [--slot-costs] [--set <parameter> <value>]... [--set-at <sample> <parameter> <value>]... "
                "[--slot <index> <circuit>]... [--note-at <sample> <note> <velocity>]... [--note-off-at <sample> <note>]... [--bend-at <sample> <0..16383>]... [--force-fallback <period>] [--series <csv> [--expect <f32>] [--right-channel]]\n"
                "       LiveWDF_PluginBench <circuit.livewdf> --calibration-render <in.f32> <out.f32> [--live-preview] [--preamp-only | --power-amp-only] [--chain-input] [--chain-output] [--power-profile on|off] [--cabinet <id>] [--reverb <id> [--channel 0|1]] [--slot <index> <circuit>]... [--order <units>] [--taps <prefix>] [--reset-every <samples> [--knob-schedule <csv>]] [--set-at <sample> <parameter> <value>]... [--block <n>] [--rate <hz>] [--force-fallback <period>[,<offset>] | --force-fallback-at <list> [--as-abort]] [--unit <serial or unit json>] [--calibrate] [--no-adapt] [--adapt-all] [--like-app] [--paced] [--set <parameter> <value>]...\n"
                "       LiveWDF_PluginBench <circuit.livewdf> --probe | --plugin-probe <csv> [--probe-rate <hz>] [--probe-drive <volts>] [--probe-freq <hz>]\n"
                "       LiveWDF_PluginBench <circuit.livewdf> --prepare-lite | --prepare-pool <out> [--threads <n>] [--starts <n>] [--pieces <n>] [--signal <wav>] [--section <id>]\n"
                "       LiveWDF_PluginBench [<circuit.livewdf>] <mode> [<args>...], modes:");
    for (const auto commands : {checkCommands(), engineCommands(), uiCommands()})
        for (const auto& command : commands)
            std::printf(" %s", command.flag.data());
    std::printf("\n");
    return 1;
}

}  // namespace

int main(int argc, char** argv) {
    wdf::gLeanStep = SolverLab::get().lean;  // refuses a bad LIVEWDF_SOLVER before anything runs
    juce::ScopedJuceInitialiser_GUI init;
    livewdf::CpuMeter::keepLog = false;
    // The checks run with the Lite fallback and the exact output tube solve on, whatever this machine's app settings say.
    livewdf::liteFallback::load();
    livewdf::liteFallback::on = true;
    livewdf::pairSolve::load();
    wdf::solver::setPairSolve(true);
    if (const auto* command = findCommand(false, argc, argv))
        return command->run({}, argc, argv);
    const juce::File file(argc > 1 ? argv[1] : "");
    if (!file.existsAsFile())
        return usage();
    if (const auto* command = findCommand(true, argc, argv))
        return command->run(file, argc, argv);
    if (const auto options = parseWav(argc, argv))
        return runWav(file, *options);
    return usage();
}
