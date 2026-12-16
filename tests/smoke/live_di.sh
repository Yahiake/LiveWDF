#!/usr/bin/env bash
# Plays a DI clip in real time through every standalone of a build or extracted release, each on a private JACK dummy
# server and a virtual display with a fresh profile, then asks it to quit. Fails when an app dies or quits badly, or its
# output is silent, not finite or at full scale, or its level moved more than 6 dB or an octave band more than 10 dB
# (against the level) from tests/smoke/live_di.ref. The Synth plays its voice on Full, which underruns on a slow runner
# and each xrun blanks a period, so once it reports xruns only a level above the reference or 24 dB below it fails.
# Needs jackd2 and libjack-jackd2-dev.
set -uo pipefail

dir="${1:?Pass the build directory or an extracted release}"
here=$(cd "$(dirname "$0")" && pwd)
clip="${LIVE_DI_CLIP:-$here/../fixtures/guitarjam-di/strat-neck-middle-di.wav}" ref="${LIVE_DI_REF:-$here/live_di.ref}"
[[ -n "${LIVE_DI_XVFB:-}" ]] || LIVE_DI_XVFB=1 exec xvfb-run -a -e /dev/stderr "$0" "$@"
ulimit -c 0

sandbox=$(mktemp -d)
# A JACK server of our own: PipeWire and any running JACK graph stay out of reach.
export XDG_RUNTIME_DIR="$sandbox" PIPEWIRE_REMOTE=none JACK_NO_START_SERVER=1 JACK_DEFAULT_SERVER="live_di_$$"
cc -O2 -o "$sandbox/live_di" "$here/live_di.c" -ljack -lm || exit 1

failed=0 found=0
while IFS= read -r -d '' app; do
    found=1 name=$(basename "$app") home=$(mktemp -d -p "$sandbox") status=0
    jackd -n "$JACK_DEFAULT_SERVER" -r -d dummy -r 48000 -p 256 -w 5333 > "$home/jackd.log" 2>&1 &
    jack=$!
    mkdir -p "$home/.config"
    # The standalone's own settings file, pointed at JACK and with its input unmuted.
    for product in "LiveWDF" "LiveWDF Rig" "LiveWDF Synth"; do printf '<?xml version="1.0" encoding="UTF-8"?>\n<PROPERTIES>\n  <VALUE name="audioSetup">\n    <DEVICESETUP deviceType="JACK" audioOutputDeviceName="system" audioInputDeviceName="system"/>\n  </VALUE>\n  <VALUE name="shouldMuteInput" val="0"/>\n</PROPERTIES>\n' > "$home/.config/$product.settings"; done
    sleep 1
    HOME="$home" XDG_CONFIG_HOME="$home/.config" LIVEWDF_SMOKE_NOTE=1 "$app" > "$home/app.log" 2>&1 &
    pid=$!
    # The first start measures the cores with the audio silent, so the clip starts once that is over.
    got=$([[ $name != *Synth* ]] || export LIVE_DI_NO_INPUT=1; "$sandbox/live_di" "" "$clip" "$home/out.f32" "${LIVE_DI_WAIT:-8}") || status=$?
    if ! kill -0 "$pid" 2>/dev/null; then
        wait "$pid"; echo "FAIL $name: stopped by itself, status $?" >&2; failed=1
    else
        kill -INT "$pid"
        for ((tick = 0; tick < 80; ++tick)); do kill -0 "$pid" 2>/dev/null || break; sleep 0.25; done
        kill -KILL "$pid" 2>/dev/null
        wait "$pid" || { echo "FAIL $name: quit with status $?" >&2; failed=1; }
    fi
    kill "$jack"; wait "$jack"
    ((status == 0)) || { echo "FAIL $name: no recording (client status $status)" >&2; failed=1; continue; }
    want=$(grep -F "$name:" "$ref" 2>/dev/null | cut -d: -f2)
    verdict=$(awk -v got="$got" -v want="$want" -v underruns="$([[ $name == *Synth* ]] && echo 1)" 'BEGIN {
        split(got, g, " "); n = split(want, w, " ")
        if (g[3] > 0) { print "not finite"; exit } if (g[2] > -0.1) { print "at full scale"; exit } if (g[1] < -70) { print "silent"; exit }
        if (n != 9) { print "no reference"; exit } d = g[1] - w[1]
        if (underruns && g[4] > 0) { print (d > 6 || d < -24) ? "level moved" : "ok"; exit } if (d * d > 36) { print "level moved"; exit }
        for (b = 2; b <= 9; ++b) { d = (g[b + 3] - g[1]) - (w[b] - w[1]); if (d * d > 100) { print "band " b - 1 " moved"; exit } }
        print "ok" }')
    line="$name: $(cut -d' ' -f1,5- <<< "$got")"
    [[ $verdict == ok ]] && echo "ok   $line (peak, bad samples, xruns: $(cut -d' ' -f2-4 <<< "$got"))" ||
        { echo "FAIL $verdict, measured $line, reference ${want:-none}" >&2; failed=1; }
done < <(find "$dir" -maxdepth 6 -type f -perm -u+x -path '*/Standalone/*' -print0)
rm -rf "$sandbox"
((found)) || { echo "No standalones under $dir" >&2; exit 1; }
exit "$failed"
