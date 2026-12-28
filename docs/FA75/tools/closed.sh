set -eo pipefail
cd "$(dirname "$0")"
source env.sh v2.log
test "$(ros2 pkg prefix eskf_localizer)" = "$P/eskf_localizer"
export NODE="$P/eskf_localizer/lib/eskf_localizer/eskf_node" PAIR_NODE="$P/eskf_localizer/lib/eskf_localizer/eskf_d_pair_gate"
export OBSERVER_NODE="$PWD/../FA69_ASTRA_REVIEW_20261228/causal_observer/paired_observer_causal"
for x in "$NODE" "$PAIR_NODE" "$OBSERVER_NODE";do test -x "$x";done
pids=()
for k in sim_closed fault;do
 name=closed_v3_$k
 mkdir "$name"
 cp ../FA74B_20261228/"$name"/*.{py,yaml,json} "$name/"
 (cd "$name"; export FA74_FAULT=0; if [ "$k" = fault ];then export FA74_FAULT=1;fi
 unshare -Urn bash -ec 'ip link set lo up; exec /usr/bin/time -v python3 run_sim.py full') >"$name.log" 2>&1 &
 pids+=("$!")
done
s=0;for pid in "${pids[@]}";do wait "$pid" || s=1;done
exit "$s"
