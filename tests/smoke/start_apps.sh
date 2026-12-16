#!/usr/bin/env bash
# Starts every app found in a build or extracted release directory on a virtual display, plays the standalones into
# ALSA's null device, opens the plugins' settings, then asks each to quit. Fails when one dies by itself, on a first
# start or on what it saved.
set -uo pipefail

dir="${1:?Pass the build directory or an extracted release}"
seconds="${2:-20}"
[[ -n "${START_APPS_XVFB:-}" || $OSTYPE != linux* ]] || START_APPS_XVFB=1 exec xvfb-run -a -e /dev/stderr "$0" "$@"
ulimit -c 0

sandbox=$(mktemp -d)
trap 'rm -rf "$sandbox"' EXIT
# No sound card and no sound server: ALSA's default device discards samples, JACK and PipeWire stay out of reach.
echo 'pcm.!default { type null }' > "$sandbox/alsa.conf"
export ALSA_CONFIG_PATH="$sandbox/alsa.conf" XDG_RUNTIME_DIR="$sandbox" JACK_NO_START_SERVER=1 JACK_DEFAULT_SERVER=none PIPEWIRE_REMOTE=none LIVEWDF_OPEN_SETTINGS=1

gone() { # pid, quarter seconds to wait
    for ((tick = 0; tick < $2; ++tick)); do kill -0 "$1" 2>/dev/null || return 0; sleep 0.25; done
    ! kill -0 "$1" 2>/dev/null
}
# Asks the app to quit as closing its window does: JUCE quits on SIGINT on Linux only.
quit() { # pid, app
    case $OSTYPE in
        darwin*) local bundle=${2%/Contents/MacOS/*}; osascript -e "quit app \"$(basename "$bundle" .app)\"" > /dev/null & ;;
        msys* | cygwin*) taskkill //PID "$(cat "/proc/$1/winpid")" > /dev/null ;;
        *) kill -INT "$1" ;;
    esac
}
signal() { (($1 > 128)) && echo " (SIG$(kill -l $(($1 - 128))))"; }

start() {
    local app=$1 home=$2 run=$3 pid status=0
    # Standalones keep their settings in ~/.config and unpack the factory files into ~/Documents.
    HOME="$home" XDG_CONFIG_HOME="$home/.config" "$app" &
    pid=$!
    if gone "$pid" $((seconds * 4)); then
        wait "$pid" || status=$?
        echo "FAIL $app ($run): stopped by itself, status $status$(signal $status)" >&2
        return 1
    fi
    quit "$pid" "$app"
    gone "$pid" 80 || kill -KILL "$pid"
    wait "$pid" || status=$?
    ((status == 0)) || { echo "FAIL $app ($run): quit with status $status$(signal $status)" >&2; return 1; }
    echo "ok   $app ($run)"
}

failed=0 found=0 depth=6
[[ $OSTYPE == darwin* ]] && depth=8 # inside the bundle: X.app/Contents/MacOS/X
while IFS= read -r -d '' app; do
    found=1
    home=$(mktemp -d -p "$sandbox")
    start "$app" "$home" "first start" && start "$app" "$home" "start on its saved state" || failed=1
done < <(find "$dir" -maxdepth "$depth" -type f -perm -u+x \( -path '*/Standalone/*' -o -path '*/Editor/*' -o -path '*/LiveWDF_Editor_artefacts/Release/*' \) -print0)
((found)) || { echo "No apps under $dir" >&2; exit 1; }
exit "$failed"
