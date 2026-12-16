#!/bin/sh
# Installs LiveWDF for the current user from the unpacked zip; running it again upgrades in place.
# `--uninstall` removes it. Packages set LIVEWDF_PREFIX, LIVEWDF_VST3DIR and LIVEWDF_DESTDIR to stage a system install.
set -e
prefix=${LIVEWDF_PREFIX:-$HOME/.local}
bin=$LIVEWDF_DESTDIR$prefix/bin
apps=$LIVEWDF_DESTDIR$prefix/share/applications
vst3=$LIVEWDF_DESTDIR${LIVEWDF_VST3DIR:-$HOME/.vst3}

rm -rf "$bin/livewdf" "$bin/livewdf-rig" "$bin/livewdf-synth" "$bin/livewdf-editor" "$vst3/LiveWDF.vst3" "$vst3/LiveWDF Rig.vst3" "$vst3/LiveWDF Synth.vst3" "$apps/livewdf.desktop" "$apps/livewdf-rig.desktop" "$apps/livewdf-synth.desktop" "$apps/livewdf-editor.desktop"
[ "$1" = --uninstall ] && exit 0

cd "${LIVEWDF_SOURCE_DIR:-$(dirname "$0")}"
mkdir -p "$bin" "$apps" "$vst3"
cp Standalone/LiveWDF "$bin/livewdf"
cp "Standalone/LiveWDF Rig" "$bin/livewdf-rig"
cp "Standalone/LiveWDF Synth" "$bin/livewdf-synth"
cp "Editor/LiveWDF Editor" "$bin/livewdf-editor"
cp -R VST3/LiveWDF.vst3 "$vst3/"
cp -R "VST3/LiveWDF Rig.vst3" "$vst3/"
cp -R "VST3/LiveWDF Synth.vst3" "$vst3/"
printf '[Desktop Entry]\nType=Application\nName=%s\nExec="%s"\nCategories=AudioVideo;Audio;\n' \
    LiveWDF "$prefix/bin/livewdf" > "$apps/livewdf.desktop"
printf '[Desktop Entry]\nType=Application\nName=%s\nExec="%s"\nCategories=AudioVideo;Audio;\n' \
    "LiveWDF Rig" "$prefix/bin/livewdf-rig" > "$apps/livewdf-rig.desktop"
printf '[Desktop Entry]\nType=Application\nName=%s\nExec="%s"\nCategories=AudioVideo;Audio;\n' \
    "LiveWDF Synth" "$prefix/bin/livewdf-synth" > "$apps/livewdf-synth.desktop"
printf '[Desktop Entry]\nType=Application\nName=%s\nExec="%s" %%f\nCategories=AudioVideo;Audio;\n' \
    "LiveWDF Editor" "$prefix/bin/livewdf-editor" > "$apps/livewdf-editor.desktop"
