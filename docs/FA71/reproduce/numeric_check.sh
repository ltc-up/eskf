#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
D=$PWD
B=$(python3 - <<'PY'
from pathlib import Path
m=next(s[12:] for s in Path('build.log').read_text().splitlines() if s.startswith('build_model='))
p=Path('/media/ltc/新加卷/autoeagle/eskf_build/build/incremental-v1')
print(max(p.glob('*'+m+'/run-*/eskf_localizer'),key=lambda x:(x/'CMakeFiles/eskf_node.dir/link.txt').stat().st_mtime))
PY
)
cd "$B"
flags=$(sed -n 's/^CXX_.* = //p' CMakeFiles/eskf_node.dir/flags.make|tr '\n' ' ')
eval "g++ $flags -O0 -c '$D/numeric_check.cpp' -o '$D/numeric_check.o'"
sed "s|CMakeFiles/eskf_node.dir/src/main.cpp.o -o eskf_node |$D/numeric_check.o -o $D/numeric_check |" CMakeFiles/eskf_node.dir/link.txt|bash -e
(source /opt/ros/jazzy/setup.bash; for f in "$D"/../../../eskf_build/install/messages/*/share/*/package.bash; do source "$f";done; source "$(sed -n 's/^install=//p' "$D/verify.log"|head -1)/local_setup.bash"; "$D/numeric_check")
