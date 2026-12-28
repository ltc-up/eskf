#!/usr/bin/env bash
set -eo pipefail
base=/media/ltc/新加卷/autoeagle/eskf_data/experiments
dest=${FA74_DIR:?Set FA74_DIR to a new directory under the experiments directory}
test "$(realpath -m "$(dirname "$dest")")" = "$(realpath "$base")"
if [ -e "$dest" ]; then
 echo "Destination already exists: $dest" >&2
 exit 1
fi
mkdir "$dest"
cp "$base/FA74/build.log" "$base/FA74/verify.log" "$dest/"
echo "Prepared $dest. Export FA74_DIR before sourcing env.sh."
