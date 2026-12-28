set -eo pipefail
source "$(dirname "$0")/env.sh"
D=$PWD
B=$(sed -n 's/^build=//p' build.log)/eskf_localizer
mkdir closed
cp ../FA69_20261228/closed/*.{py,yaml,json} closed/
sed -i "s/'--playback-duration', '40'/'--playback-duration', '104'/" closed/run_sim.py
cd "$B"
flags=$(sed -n 's/^CXX_.* = //p' CMakeFiles/eskf_core.dir/flags.make|tr '\n' ' ')
eval "g++ $flags -O2 -DESKF_FA73_RESEARCH -c $HOME/flyagle/eskf_localizer/src/estimation/delayed_replay.cpp -o $D/closed/replay.o"
sed "s| -o eskf_node | $D/closed/replay.o -o $D/closed/node |" CMakeFiles/eskf_node.dir/link.txt | bash -e
cd "$D/closed"
source /home/ltc/flyagle/auto-eagle/install/local_setup.bash
P=$(sed -n 's/^install=//p' ../verify.log | head -1)
source "$P/local_setup.bash"
test "$(ros2 pkg prefix eskf_localizer)" = "$P/eskf_localizer"
export FA73_INTERVALS=$D/sim_closed_hold.txt NODE=$PWD/node PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
unshare -Urn bash -ec 'ip link set lo up; exec /usr/bin/time -v python3 run_sim.py smoke'
