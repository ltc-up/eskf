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
mkdir -p "$D/regression"
cd "$B"
flags=$(sed -n 's/^CXX_.* = //p' CMakeFiles/eskf_node.dir/flags.make|tr '\n' ' ')
for t in test_fa57 test_core test_adapters test_lidar_manager test_radar test_stationary test_fa52;do
 eval "g++ $flags -O0 -c $HOME/flyagle/eskf_localizer/test/$t.cpp -o $D/regression/$t.o"
 sed "s|CMakeFiles/eskf_node.dir/src/main.cpp.o -o eskf_node |$D/regression/$t.o -lgtest_main -lgtest -o $D/regression/$t |" CMakeFiles/eskf_node.dir/link.txt | bash -e
 (source /opt/ros/jazzy/setup.bash; for file in "$D"/../../../eskf_build/install/messages/*/share/*/package.bash;do source "$file";done; source "$(sed -n 's/^install=//p' "$D/verify.log"|head -1)/local_setup.bash"; export ROS_LOG_DIR="$D/regression/roslog" ROS_AUTOMATIC_DISCOVERY_RANGE=OFF; unshare -Urn bash -ec "ip link set lo up; '$D/regression/$t'") >"$D/regression/$t.log" 2>&1
 grep PASSED "$D/regression/$t.log"
done
