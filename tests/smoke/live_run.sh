#!/usr/bin/env bash
# The release check's live run: restores each session in tests/fixtures/live-run into a standalone of a build or extracted
# release, plays a DI through it on a private PipeWire with its JACK library and a virtual display, then asks it to quit.
# Fails when an app dies or quits badly, its output is silent, not finite or starts late, a stereo session plays mono, or
# a restored device reports its Lites gone; then starts each app again and again and fails on any silent start.
# Gaps, clicks and xruns are printed only: a shared machine cannot keep time. Needs pipewire, pipewire-jack and
# libjack-jackd2-dev.
set -uo pipefail

dir="${1:?Pass the build directory or an extracted release}" starts="${2:-8}"
here=$(cd "$(dirname "$0")" && pwd)
fixtures=$here/../fixtures/live-run schematics=$here/../../schematics clip=$here/../fixtures/guitarjam-di/strat-neck-middle-di.wav
[[ -n "${LIVE_RUN_XVFB:-}" ]] || LIVE_RUN_XVFB=1 LIVE_RUN_OUTER_DISPLAY=${DISPLAY:-} exec xvfb-run -a -e /dev/stderr "$0" "$@"
ulimit -c 0

sandbox=$(mktemp -d)
trap 'pkill -P $$; rm -rf "$sandbox"' EXIT
unset JACK_DEFAULT_SERVER PIPEWIRE_REMOTE PULSE_SERVER DBUS_SESSION_BUS_ADDRESS WAYLAND_DISPLAY XDG_RUNTIME_DIR
# The apps never start in the desktop session: only on the virtual display with a private runtime dir.
private() {
    echo "  DISPLAY=${DISPLAY:-} XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-}" >&2
    local display=${DISPLAY:-}
    if [[ ${display%.*} == :0 || ${display%.*} == "${LIVE_RUN_OUTER_DISPLAY:-none}" || ${XDG_RUNTIME_DIR:-} == /run/user/$(id -u) ]] ||
        ! pgrep -f "^Xvfb ${display%.*}( |$)" > /dev/null; then
        echo "FAIL refusing to run in the desktop session" >&2; exit 1
    fi
}
XDG_RUNTIME_DIR=$sandbox private
# Our client is the sound card the saved device names, so it is there before the app opens it.
export PIPEWIRE_QUANTUM=128/48000 JACK_NO_START_SERVER=1 LIVE_DI_NAME=system
cc -O2 -o "$sandbox/live_di" "$here/live_di.c" -ljack -lm || exit 1

# The standalone's settings file holding the fixture as the app saves its state: factory files inlined, a Rig's
# other blocks as states of their own, switch throws in the circuit.
session() { # fixture, settings file
    python3 -I - "$1" "$schematics" "$2" <<'EOF'
import json, struct, sys, xml.etree.ElementTree as ET
fixture, schematics, settings = sys.argv[1:]
def base64(data):  # juce::MemoryBlock::toBase64Encoding
    digits, chars, bits, held = ".ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+", [], 0, 0
    for byte in data:
        bits |= byte << held; held += 8
        while held >= 6: chars.append(digits[bits & 63]); bits >>= 6; held -= 6
    return f"{len(data)}." + "".join(chars) + (digits[bits] if held else "")
def state(element):  # juce::AudioProcessor::copyXmlToBinary
    for block in element.findall("Parameters"):
        element.remove(block)
        element.set(block.attrib.pop("slot") + "_state", state(block))
    doc = json.load(open(f"{schematics}/{element.get('livewdf_file')}"))
    for throw in element.findall("SWITCH"):
        element.remove(throw)
        part = next(part["properties"] for part in doc["components"] if part["id"] == throw.get("id"))
        part.setdefault("drawnSelect", part["select"])
        part["select"] = throw.get("select")
    element.set("livewdf_json", json.dumps(doc, ensure_ascii=False))
    xml = ET.tostring(element, encoding="utf-8", xml_declaration=False)
    return base64(b"VC2!" + struct.pack("<I", len(xml)) + xml + b"\0")
setup = '<DEVICESETUP deviceType="JACK" audioOutputDeviceName="system" audioInputDeviceName="system" audioDeviceRate="48000.0" audioDeviceBufferSize="128"/>'
open(settings, "w").write(f'<?xml version="1.0" encoding="UTF-8"?>\n<PROPERTIES>\n  <VALUE name="audioSetup">{setup}</VALUE>\n'
    f'  <VALUE name="shouldMuteInput" val="0"/>\n  <VALUE name="filterState" val="{state(ET.parse(fixture).getroot())}"/>\n</PROPERTIES>\n')
EOF
}

# Plays the clip through the app restored from the fixture and leaves the client's report in $got; 1 when the app died.
play() { # app, product, fixture, home, seconds of clip, seconds to wait
    local app=$1 home=$4 server pid status=0
    mkdir -p "$home/.config" "$home/run" && chmod 700 "$home/run"
    session "$3" "$home/.config/$2.settings" || return 1
    export XDG_RUNTIME_DIR=$home/run HOME=$home XDG_CONFIG_HOME=$home/.config XDG_CACHE_HOME=$home/.cache XDG_DATA_HOME=$home/.local/share
    rm -f "$home/run/pipewire-0" "$home/run/pipewire-0.lock"
    pipewire > "$home/pipewire.log" 2>&1 &
    server=$!
    for ((tick = 0; tick < 40; ++tick)); do [[ -S $home/run/pipewire-0 ]] && break; sleep 0.25; done
    LIVE_DI_SECONDS=$5 LIVE_DI_STEREO=$stereo pw-jack "$sandbox/live_di" "" "$clip" "$home/out.f32" "$6" > "$home/got" 2> "$home/live_di.log" &
    local client=$!
    sleep 1
    private
    pw-jack "$app" > "$home/app.log" 2>&1 &
    pid=$!
    wait "$client" || echo "  no recording: $(cat "$home/live_di.log")" >&2
    got=$(cat "$home/got")
    if ! kill -0 "$pid" 2>/dev/null; then
        wait "$pid"; echo "FAIL $3: the app stopped by itself, status $?" >&2; status=1
    else
        kill -INT "$pid"
        for ((tick = 0; tick < 80; ++tick)); do kill -0 "$pid" 2>/dev/null || break; sleep 0.25; done
        kill -KILL "$pid" 2>/dev/null
        wait "$pid" || { echo "FAIL $3: quit with status $?" >&2; status=1; }
    fi
    kill "$server"; wait "$server"
    return "$status"
}

# Why the recording fails, or nothing: fields from live_di's report.
heard() { # expect stereo, seconds the sound may start after the clip
    awk -v got="$got" -v stereo="$1" -v latest="$2" 'BEGIN { n = split(got, g, " ")
        if (n < 16) { print "no recording"; exit } if (g[3] > 0) { print "not finite"; exit } if (g[1] < -70 || g[13] == -1) { print "silent"; exit }
        if (g[13] > latest) { print "sound only " g[13] " s after the clip"; exit } if (stereo && g[16] < -20) { print "mono, side " g[16] " dB" } }'
}

failed=0
for app in "LiveWDF" "LiveWDF Rig"; do
    binary=$(find "$dir" -maxdepth 6 -type f -perm -u+x -path '*/Standalone/*' -name "$app" -print -quit)
    [[ -n $binary ]] || { echo "FAIL no $app standalone under $dir" >&2; failed=1; continue; }
    [[ $app == LiveWDF ]] && sessions=("amp-default lite" "amp-switched lite") || sessions=("rig-stereo stereo" "rig-all-lite lite")
    home=$(mktemp -d -p "$sandbox") wait=8
    for entry in "${sessions[@]}"; do
        read -r name expect <<< "$entry"
        stereo=$([[ $expect == stereo ]] && echo 1)
        # The first start measures the cores with the audio silent, so the clip starts once that is over.
        play "$binary" "$app" "$fixtures/$name.xml" "$home" 10 "$wait" || failed=1
        wait=3
        why=$(heard "$stereo" 1)
        # The last report per device, as loading passes through others: a device or an amp's preamp without its Lite.
        lost=$([[ $expect == lite ]] && grep '^Lites of ' "$home/app.log" | awk -F': ' '{ last[$1] = $2 } END { for (d in last) if (last[d] ~ /^none|preamp none/) print d ": " last[d] }')
        [[ $expect != lite ]] || grep -q '^Lites of ' "$home/app.log" || lost="no Lite reported"
        read -r rms peak bad xruns _ _ _ _ _ _ _ _ late gaps clicks side <<< "$got"
        info="level $rms dB, side $side dB, xruns $xruns, gaps $gaps, clicks $clicks"
        if [[ -n $why || -n $lost ]]; then echo "FAIL $app $name: ${why:+$why }${lost:+Lites lost: $lost} ($info)" >&2; failed=1
        else echo "ok   $app $name ($info)"; fi
    done
    # A start that stays silent: the clip plays from the moment the app is there, and any sound in it counts.
    silent=0 stereo=
    for ((run = 1; run <= starts; ++run)); do
        play "$binary" "$app" "$fixtures/${sessions[1]%% *}.xml" "$home" 8 0 || failed=1
        why=$(heard "" 8)
        [[ -z $why ]] && echo "     start $run: sound after $(cut -d' ' -f13 <<< "$got") s" || { echo "  start $run: $why" >&2; ((++silent)); }
    done
    ((silent == 0)) && echo "ok   $app: $starts starts, none silent" || { echo "FAIL $app: $silent of $starts starts silent" >&2; failed=1; }
done
exit "$failed"
