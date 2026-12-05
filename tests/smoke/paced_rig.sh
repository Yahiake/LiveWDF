#!/usr/bin/env bash
# Plays a DI take of over 30 s at the audio rate through the plugin bench the way the app plays it, on an all-Lite rig
# and on the same rig with the amp on Full, keeping each run's log and series in the output directory. Prints a Markdown
# row per rig: late blocks, blocks cut to the fallback, block time as a share of the budget, the jobs the helper threads
# took and the priority the audio thread got. Fails when the bench fails or the output is silent or not finite.
# Timings are reported, not gated: hosted runners are shared machines.
set -uo pipefail

bench="${1:?Pass the plugin bench}" out="${2:?Pass an output directory}" label="${3:-$(uname -s)}"
here=$(cd "$(dirname "$0")" && pwd)
py=$(command -v python || command -v python3)
mkdir -p "$out"
out=$(cd "$out" && pwd)
take="$out/di-twice.wav"
"$py" - "$here/../fixtures/guitarjam-di/strat-neck-middle-di.wav" "$take" << 'EOF'
import sys, wave
with wave.open(sys.argv[1]) as w: params, frames = w.getparams(), w.readframes(w.getnframes())
with wave.open(sys.argv[2], 'wb') as w: w.setparams(params); w.writeframes(frames * 2)
EOF
cd "$here/../.."

echo "| OS | rig | late blocks | waiting no abort (helper off core) | cut blocks | p50 | p99.9 | helper jobs | helpers real-time / started | audio thread | verdict |"
echo "|---|---|---|---|---|---|---|---|---|---|---|"
failed=0
for rig in all-lite amp-full amp-full-no-helpers; do
    full=()
    [[ $rig == amp-full* ]] && full=(--set lite_preamp 0 --set lite_power_amp 0)
    log="$out/$rig.log"
    [[ $rig == *no-helpers ]] && export LIVEWDF_NO_HELPERS=1
    "$bench" "schematics/amps/Marshall JCM800 2203 - High Input.livewdf" --slot 1 "schematics/pedals_fx/Ibanez TS_808.livewdf" \
        --live-preview --paced --like-app --slot-costs --wav "$take" --series "$out/$rig.csv" ${full[@]+"${full[@]}"} > "$log" 2>&1
    status=$?
    cat "$log" >&2
    late=$(sed -n 's/^late blocks \([0-9]*\):.*/\1/p' "$log")
    wait=$(sed -n 's/^late blocks .*waiting with no abort \([0-9]*\) (helper off its core \([0-9]*\)).*/\1 (\2)/p' "$log")
    cut=$(sed -n 's/^deadline: aborted [0-9]* samples in \([0-9]*\) blocks.*/\1/p' "$log")
    p50=$(sed -n 's/^wall p50 \([0-9.]*%\).*/\1/p' "$log")
    p999=$(sed -n 's/^wall .*p99\.9 \([0-9.]*%\).*/\1/p' "$log")
    read -r jobs started realtime < <(sed -n 's/^helpers: \([0-9]*\) jobs taken, \([0-9]*\) started, \([0-9]*\) real-time/\1 \2 \3/p' "$log")
    audio=$(sed -n 's/^like-app: \([^,]*\),.*/\1 ok/p' "$log")
    read -r peak finite < <("$py" - "$out/$rig.csv.f32" 2> /dev/null << 'EOF'
import array, math, sys
samples = array.array('f')
with open(sys.argv[1], 'rb') as f: samples.frombytes(f.read())
peak = max(map(abs, samples), default=0.0)
print(f"{20 * math.log10(peak) if peak > 0 else -999:.1f}", int(all(map(math.isfinite, samples))))
EOF
    )
    finite=${finite%$'\r'} # Windows' Python ends its lines with CR LF
    verdict=ok
    if ((status != 0)); then verdict="bench exited $status"
    elif [[ ${finite:-0} != 1 ]]; then verdict="output not finite"
    elif awk -v peak="${peak:--999}" 'BEGIN { exit !(peak < -70) }'; then verdict="output silent"
    fi
    [[ $verdict == ok ]] || failed=1
    echo "| $label | $rig | ${late:-?} | ${wait:-?} | ${cut:-?} | ${p50:-?} | ${p999:-?} | ${jobs:-?} | ${realtime:-?} / ${started:-?} | ${audio:-refused} | $verdict |"
done
exit "$failed"
