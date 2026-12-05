#!/bin/sh
set -eu
[ "$#" -ge 2 ] || { echo "usage: $0 <ppa> <series...>" >&2; exit 2; }
ppa=$1; shift
base=$(sed -n 's/^set(LIVEWDF_VERSION \([0-9.]*\) .*/\1/p' CMakeLists.txt)
for series do
    version="$base~${series}1-1"
    packaging/debian/generate-changelog.sh "$version" "$series"
    dpkg-buildpackage -S -us -uc
    changes="../livewdf_${version}_source.changes"
    debsign "$changes"
    dput "$ppa" "$changes"
done
