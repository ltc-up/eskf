#!/usr/bin/env bash
set -eo pipefail
D=${FA74_DIR:-/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA74}
export D
for case_name in sim_closed fault; do
 if [ -e "$D/closed_v3_$case_name/ros_full/bag" ]; then
  echo "Existing closed-loop bag: $D/closed_v3_$case_name/ros_full/bag" >&2
  exit 1
 fi
done
B=$(sed -n 's/^build=//p' "$D/build.log")/eskf_localizer
cd "$B"
flags=$(sed -n 's/^CXX_.* = //p' CMakeFiles/eskf_core.dir/flags.make | tr '\n' ' ')
eval "g++ $flags -O2 -DESKF_FA74_RESEARCH -c $HOME/flyagle/eskf_localizer/src/estimation/delayed_replay.cpp -o $D/closed_replay_v3.o"
sed "s| -o eskf_node | $D/closed_replay_v3.o -o $D/closed_node_v3 |" CMakeFiles/eskf_node.dir/link.txt | bash -e
pids=()
for case_name in sim_closed fault; do
 mkdir -p "$D/closed_v3_$case_name"
 cp "$D"/../FA69_20261228/closed/*.{py,yaml,json} "$D/closed_v3_$case_name/"
 sed -i "s/invalid=False/invalid=invalid_at(t) if __import__('os').environ.get('FA74_FAULT')=='1' else False/" "$D/closed_v3_$case_name/status_relay.py"
 sed -i "s/with (O.parent \/ 'STATUS.md').open('a') as f:/with open(os.devnull,'a') as f:/" "$D/closed_v3_$case_name/run_sim.py"
 (
 set +e
 cd "$D/closed_v3_$case_name" || exit 1
 source /opt/ros/jazzy/setup.bash
 source /home/ltc/flyagle/auto-eagle/install/local_setup.bash
 P=$(sed -n 's/^install=//p' "$D/verify.log" | head -1)
 source "$P/local_setup.bash"
 set -e
 test "$(ros2 pkg prefix eskf_localizer)" = "$P/eskf_localizer"
 export NODE="$D/closed_node_v3" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
 export FA74_FAULT=$([ "$case_name" = fault ] && echo 1 || echo 0)
 unshare -Urn bash -ec 'ip link set lo up; exec /usr/bin/time -v python3 run_sim.py full'
 ) > "$D/closed_v3_$case_name.log" 2>&1 &
 pids+=("$!")
done
status=0
for pid in "${pids[@]}"; do wait "$pid" || status=1; done
exit "$status"
