# LiveWDF

[![Tests](https://github.com/Yahiake/LiveWDF/actions/workflows/tests.yml/badge.svg?branch=main)](https://github.com/Yahiake/LiveWDF/actions/workflows/tests.yml) [![Beta](https://github.com/Yahiake/LiveWDF/workflows/Beta/badge.svg)](https://github.com/Yahiake/LiveWDF/actions/workflows/beta.yml)

**An open-source, real-time Wave Digital Filter circuit simulator for audio.**

LiveWDF simulates real circuits from their schematics, part by part: pedals, amps and studio gear. **LiveWDF Rig** plays them as one chain, as a standalone app and a VST3 plugin on Windows, macOS, Linux and Raspberry Pi. **LiveWDF Synth** plays analog synths and drum machines from MIDI: Minimoog Model D, Korg MS-20, Oberheim SEM, Sequential Prophet-5, Roland Juno-60, Juno-106, SH-101, TB-303, TR-808 and TR-909.

![LiveWDF Rig on the desktop: the chain from gate to reverb, with the Hiwatt DR103 amp open below it](docs/assets/screens/rig-desktop.webp)

<p>
  <img src="docs/assets/screens/picker-desktop.webp" width="49%" alt="The device picker with drawn pedals and a CPU bar per device">
  <img src="docs/assets/screens/tuner-desktop.webp" width="49%" alt="The tuner">
</p>

What's in the Rig:

- A free chain of gate, wah, compressor, drive, distortion, amp, modulation, EQ, cab, delay and reverb. Add a device at any "+", drag blocks to reorder them, or into the amp's effects loop.
- At least 40 amps and 100 pedals, effects and studio devices, each drawn in the picker with its CPU cost. The Delay slot also has a Digital and a Tape Echo.
- Factory rig presets by player and band, your own, and four quick rigs to switch between.
- A tuner, and Preview and Accurate modes to trade CPU for detail.
- A Full, Auto or Lite switch per block, the Preview configuration. Lite is a fitted copy that costs far less CPU. It applies in Preview only: Accurate plays every block Full, and so do exports while Accurate export is on, as it is by default.
- Cab and reverb impulse responses.

The [LiveWDF website](https://yahiake.github.io/LiveWDF/) has the details: the [guide](https://yahiake.github.io/LiveWDF/guide.html), [how it works](https://yahiake.github.io/LiveWDF/how-it-works.html), [optimizations and decisions](https://yahiake.github.io/LiveWDF/optimizations.html) and the searchable [factory preset catalogue](https://yahiake.github.io/LiveWDF/#presets).

Download the [latest stable release](https://github.com/Yahiake/LiveWDF/releases/latest) of LiveWDF Rig, LiveWDF Synth, the single-circuit plugin and the editor (1.0.10 and older have no Synth). It has a setup.exe and zip for Windows x64 and arm64, a pkg and zip for macOS arm64 and x86_64, and a deb and zip for Linux x86_64, aarch64 and armv6 (Raspberry Pi), plus an rpm and an Arch package. SHA256SUMS lists the checksums. Beta builds are under prereleases on [GitHub Releases](https://github.com/Yahiake/LiveWDF/releases).

On Ubuntu, Debian and Raspberry Pi OS, install it with apt instead:

```sh
sudo curl -fsSLo /etc/apt/keyrings/livewdf-archive-keyring.gpg https://jopdorp.github.io/livewdf-apt/livewdf-archive-keyring.gpg
echo "deb [signed-by=/etc/apt/keyrings/livewdf-archive-keyring.gpg] https://jopdorp.github.io/livewdf-apt stable main" | sudo tee /etc/apt/sources.list.d/livewdf.list
sudo apt update && sudo apt install livewdf
```

![The Fuzz Face schematic in the editor, then the factory preset browser and Fuzz Factory in the VST3 plugin](media/livewdf.gif)

LiveWDF is a C++ project focused on simulating analog audio circuits using Wave Digital Filters (WDFs). The goal is to make circuit-level simulation practical for real-time audio processing, with guitar amplifiers and effects as a primary application.

The project is being developed around three parts: a simulation engine, a circuit editor, and an audio plugin.

## What is LiveWDF?

Rather than recreating an amplifier's sound with EQ curves or neural models, LiveWDF takes a circuit-based approach. You build a circuit from its components, and the engine simulates how that circuit behaves.

The project has two main applications built around the same simulation core:

- **Circuit Editor:** Design, modify and save circuits. The idea is to work directly with components and their values, rather than being limited to a collection of fixed amplifier models.
- **Audio Plugin:** Load circuits created in the editor and run them on live audio inside a DAW. LiveWDF plays one circuit, LiveWDF Rig a whole chain.

At the center of both is the WDF engine, which handles the circuit simulation.

## Who is it for?

LiveWDF is being built with a few different audiences in mind:

- **Musicians and guitar players** who want to experiment with circuit-based amplifier and effect simulations without having to design circuits themselves. The [searchable factory library](docs/factory-presets.md) includes amps, pedals, and studio circuits.
- **Circuit enthusiasts and tinkerers** who want to build their own circuits and experiment with analog components.
- **Developers and researchers** interested in Wave Digital Filters, real-time simulation, numerical methods, and audio software development.

You don't need to understand circuit theory to eventually use the plugin. But if you want to understand or contribute to the engine, some C++ and electronics knowledge will certainly help.

## Project status

LiveWDF is open source and under active development.

The C++ simulation core builds and its test suite passes. Some tests can also compare results against ngspice, when it is installed.


**Contributions, testing, bug reports and ideas are welcome.** There is still a lot to build, and the project would benefit from people interested in working on it.

## Getting started

This builds the simulation core and runs its tests. To just use LiveWDF, download a [release](https://github.com/Yahiake/LiveWDF/releases/latest).

### Requirements

**Windows**
- Visual Studio Build Tools with the *Desktop development with C++* workload
- CMake 3.22 or newer
- Git

**Linux**
- GCC or Clang with C++20 support
- CMake 3.22 or newer
- Git

On Debian or Ubuntu:

```bash
sudo apt install git cmake g++ pkg-config libasound2-dev libjack-jackd2-dev libfreetype-dev libfontconfig1-dev libx11-dev libxcomposite-dev libxcursor-dev libxext-dev libxinerama-dev libxrandr-dev libxrender-dev libxi-dev
```

### Clone the repository

```bash
git clone https://github.com/Yahiake/LiveWDF.git
cd LiveWDF
```

### Initialize JUCE

JUCE is used by the editor and audio plugin. It is not required to build the simulation core alone.

```bash
git submodule update --init modules/JUCE
```

### Build the core and run the tests

**Windows (PowerShell or terminal)**

```bash
cmake -S . -B build/core -DLIVEWDF_BUILD_EDITOR=OFF -DLIVEWDF_BUILD_PLUGIN=OFF -DLIVEWDF_BUILD_RENDER=OFF

cmake --build build/core --config Release

ctest --test-dir build/core -C Release --output-on-failure
```

**Linux**

```bash
cmake -S . -B build/core -DLIVEWDF_BUILD_EDITOR=OFF -DLIVEWDF_BUILD_PLUGIN=OFF -DLIVEWDF_BUILD_RENDER=OFF -DCMAKE_BUILD_TYPE=Release

cmake --build build/core

ctest --test-dir build/core --output-on-failure
```

To build Rig, Synth, the plugin and the editor the way the beta does:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DLIVEWDF_BUILD_TESTS=OFF
cmake --build build --config Release --parallel 4 --target LiveWDF_Plugin_VST3 LiveWDF_Plugin_Standalone LiveWDF_Rig_VST3 LiveWDF_Rig_Standalone LiveWDF_Synth_VST3 LiveWDF_Synth_Standalone LiveWDF_Editor
```

The first build may take several minutes. The [circuit regression suite](tests/regression/README.md) requires Python 3.8 or newer and compares saved waveforms, control motion, and ngspice responses. Tests that run ngspice directly are skipped when it is unavailable.

### CI

A pull request into main runs what its files need: docs alone run nothing, schematics and fixtures build on Linux
and audit the devices they change, workflow and packaging files get actionlint, and anything else builds and tests on
Linux, macOS and Windows. A push to main runs that light set, with the live run of saved sessions for information.
Staging and `release/**` run everything, every factory device audited and the live run blocking, and a staging push
that passes publishes the beta. The `ci-ok` check passes when every job the change needed passed.

### LiveWDF VST3 in Carla

Carla 2.5.10 can report fresh LiveWDF VST3 knobs at zero. The knobs initialize correctly with [Carla's 2.6 development backend](https://github.com/falkTX/Carla/tree/97a9e0740baf6df2df942495c02532a624c44682).

Run [the Linux smoke test](tests/smoke/carla_vst3.py) with Carla's dummy audio driver.

```bash
PYTHONPATH=/path/to/Carla/source/frontend:/path/to/Carla/source \
    python3 tests/smoke/carla_vst3.py \
    /path/to/libcarla_standalone2.so /path/to/LiveWDF.vst3
```

## Contributing

LiveWDF is still taking shape, and there's plenty of room to get involved.

Whether you're interested in the WDF engine, circuit models, numerical methods, audio processing, the editor, or plugin development, contributions are welcome.

Found a bug? Have an idea? Want to work on something? Open an issue or join the discussion.

- **Website:** [yahiake.github.io/LiveWDF](https://yahiake.github.io/LiveWDF/)
- **Legal:** [privacy policy](https://yahiake.github.io/LiveWDF/privacy.html), [terms of use](https://yahiake.github.io/LiveWDF/terms.html), [disclaimer](https://yahiake.github.io/LiveWDF/disclaimer.html)
- **GitHub:** [Yahiake/LiveWDF](https://github.com/Yahiake/LiveWDF)
- **Discord:** [Join the LiveWDF community](https://discord.gg/ZJtGJQaPWh)

## License

The desktop apps and plugins are licensed under the [GNU Affero General Public License v3.0](LICENSE) (AGPL-3.0).

Any Android or iOS app and any hardware product using this code is not covered by it, and only Yahiake and jopdorp may ship one, see [LICENSE-MOBILE.md](LICENSE-MOBILE.md).

Third-party dependencies and their respective licenses are listed in [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md).
