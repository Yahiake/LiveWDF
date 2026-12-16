#!/usr/bin/env bash
# Opens both VST3 editors in Carla on a Windows or macOS desktop and saves a screenshot of each to shots/.
# Carla's own release build, pinned by hash; its frontend is frozen for Python 3.8, so the ctypes binding comes from the same tag.
set -euo pipefail

build="${1:?Pass the build directory}"
url=https://github.com/falkTX/Carla/releases/download/v2.5.10
if [[ $RUNNER_OS == Windows ]]; then
    carla=Carla-2.5.10-win64.zip sum=56264cd860b3e6e7b29221fb1e46d7d8a288fb001500f830bcd739ec7b115650 check=sha256sum python=python
    lib=Carla-2.5.10-win64/Carla/libcarla_standalone2.dll
    shot='powershell -NoProfile -ExecutionPolicy Bypass -File carla/shot.ps1 shots/{name}.png'
    windows='powershell -NoProfile -Command "Get-Process | ForEach-Object MainWindowTitle"'
else
    carla=Carla-2.5.10-macOS-universal.dmg sum=a30e98409974493ade18f598566628369fee67f179a84e1c2cc3ae46a71808b1 check='shasum -a 256' python=python3
    lib=Carla.app/Contents/MacOS/libcarla_standalone2.dylib
    shot='screencapture -x shots/{name}.png'
    windows=$'osascript -l JavaScript -e \'ObjC.import("CoreGraphics"); ObjC.deepUnwrap(ObjC.castRefToObject($.CGWindowListCopyWindowInfo(0, 0))).map(w => w.kCGWindowName).join("\\n")\''
fi

mkdir -p carla-download carla shots
cd carla-download
[[ -f $carla ]] || curl -fsSLO "$url/$carla"
[[ -f carla_backend.py ]] || curl -fsSLO https://raw.githubusercontent.com/falkTX/Carla/v2.5.10/source/frontend/carla_backend.py
printf '%s  %s\n' $sum $carla 7c8bf2ca342c2e86109b2b73365c99f3f662d4366867098e3238a09bfc8e7767 carla_backend.py | $check -c
cp carla_backend.py ../carla/
cd ../carla
if [[ $RUNNER_OS == Windows ]]; then
    "$SYSTEMROOT/System32/tar.exe" -xf "../carla-download/$carla" # the runner image dropped unzip; GNU tar in Git-bash reads no zip
    printf '%s\n' 'Add-Type -AssemblyName System.Windows.Forms,System.Drawing' '$b = [System.Windows.Forms.Screen]::PrimaryScreen.Bounds' \
        '$i = New-Object System.Drawing.Bitmap $b.Width, $b.Height' \
        '[System.Drawing.Graphics]::FromImage($i).CopyFromScreen($b.Location, [System.Drawing.Point]::Empty, $b.Size)' '$i.Save($args[0])' > shot.ps1
else
    hdiutil attach -nobrowse -readonly -mountpoint dmg "../carla-download/$carla" && cp -R dmg/Carla.app . && hdiutil detach dmg
fi
cd ..
PYTHONPATH=carla $python tests/smoke/carla_vst3.py --screenshot "$shot" --windows "$windows" "carla/$lib" \
    "$build/plugin/LiveWDF_Plugin_artefacts/Release/VST3/LiveWDF.vst3" "$build/plugin/LiveWDF_Rig_artefacts/Release/VST3/LiveWDF Rig.vst3"
