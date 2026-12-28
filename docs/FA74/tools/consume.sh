#!/usr/bin/env bash
set -eo pipefail
R=$(cd "$(dirname "$0")/../../.." && pwd)
D=${FA74_DIR:-/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA74}
export FA74_DIR="$D"
for name in review_normal_75_26 review_fault_192_10; do
 if [ -e "$D/$name" ]; then
  echo "Existing Observer result: $D/$name" >&2
  exit 1
 fi
done
if [ ! -e "$D/causal_observer" ]; then
 ln -s "$D/../FA69_ASTRA_REVIEW_20261228/causal_observer" "$D/causal_observer"
fi
export PYTHONDONTWRITEBYTECODE=1
set +e
source /opt/ros/jazzy/setup.bash
source "$HOME/flyagle/auto-eagle/install/local_setup.bash"
P=$(sed -n 's/^install=//p' "$D/verify.log" | head -1)
source "$P/local_setup.bash"
set -e
export PAIR_NODE="$P/eskf_localizer/lib/eskf_localizer/eskf_d_pair_gate"
test "$(ros2 pkg prefix eskf_localizer)" = "$P/eskf_localizer"
cd "$D"
for args in 'normal 75 26' 'fault 192 10'; do
 read -r arm start duration <<< "$args"
 unshare -Urn bash -ec 'ip link set lo up; exec /usr/bin/python3 "$@"' _ "$R/docs/FA74/tools/consume.py" "$arm" "$start" "$duration"
done
