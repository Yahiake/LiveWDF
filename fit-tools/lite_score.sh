#!/bin/bash
# lite_score.sh BENCH_DIR DOC SECTION PROFILE: a Lite against Full on pieces its fit never saw, played by the plugin's Lite player
# (LiveWDF_PluginBench --lite-score). The held-out pool, the order's lines past the first 256 (every fourth) and five loud spots of
# the DI take at knob rows 0-4, renders once per bench, document and section into ~/.cache/livewdf-lite-score/.
set -eu
B=$(realpath "$1") D=$(realpath "$2") S=$3 P=$(realpath "$4")
R=$(dirname "$(realpath "$0")")/..
C=$HOME/.cache/livewdf-lite-score/held-$(cat "$B/LiveWDF_PluginBench" "$D" | md5sum | cut -c1-12)-$S.bin
if [ ! -s "$C" ]; then
    mkdir -p "$(dirname "$C")"
    H=$(mktemp -d)
    trap 'rm -rf "$H"' EXIT
    { sed -n '257,512p' "$R/plugin/assets/training/lite-order-preamp.txt" | awk 'NR % 4 == 1'
      for s in 41984 306636 482200 612708 838448; do for r in 0 1 2 3 4; do echo "1 $s $r"; done; done; } > "$H/list.txt"
    HOME=$H XDG_RUNTIME_DIR=$H LIVEWDF_LITE_LIST=$H/list.txt LIVEWDF_LITE_POOL=$C LIVEWDF_LITE_DIRECT=8,0 \
        "$B/LiveWDF_PluginBench" "$D" --prepare-lite "$H/throwaway.json" --section "$S" --threads 8 > /dev/null 2>&1
fi
"$B/LiveWDF_PluginBench" --lite-score "$P" "$C"
