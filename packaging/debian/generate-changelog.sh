#!/bin/sh
set -eu
version=${1:?version required}
series=${2:-UNRELEASED}
date=$(date -R)
cat > debian/changelog <<EOF
livewdf ($version) $series; urgency=medium

  * Build the Ubuntu source package.

 -- Yahia Kemari <64375557+Yahiake@users.noreply.github.com>  $date
EOF
