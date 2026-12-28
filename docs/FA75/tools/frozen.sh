#!/usr/bin/env bash
set -eo pipefail
source env.sh v2.log; export FA72_DIR=$PWD
k=$1
tag=$2
export ROS_LOG_DIR="$PWD/roslog_$k" ROS_AUTOMATIC_DISCOVERY_RANGE=OFF ROS_DOMAIN_ID=157 FA57_ISOLATED=1 FA68_ISOLATED=1
case "$k" in
 sim_closed|fault) o=1798110232532066000; w='0,48;75.5,99;121.5,142;191.7,200;227.6,255;335.5,342;376.9,413' ;;
 l44) o=1763205419863639180; w='66,78.1;150,190.1;290,294;337,341;905,918.1' ;;
 l7) o=1791984957733924379; w='952.627,971.805;1001,1178.1' ;;
 *) exit 2;;
esac
read -r FA71_BEGIN FA71_END FA71_WINDOWS < <(python3 - "$o" "$w" <<'PY'
import sys
o=int(sys.argv[1]);r=[tuple(o+round(float(x)*1e9) for x in v.split(',')) for v in sys.argv[2].split(';')]
print(r[0][0],r[-1][1],';'.join(str(a)+','+str(b) for a,b in r))
PY
)
export FA71_BEGIN FA71_END FA71_WINDOWS FA71_TRACE="$PWD/${k}_${tag}_publish.bin"

if [ -e "$FA71_TRACE" ]; then echo "Existing trace: $FA71_TRACE" >&2; exit 1; fi
ulimit -c 0
unshare -Urn bash -ec 'ip link set lo up; exec ./eskf_publish_trace "$@"' _ "$k" "${k}_${tag}_pub" 1180 --ros-args --params-file "$PWD/$k.yaml" -p use_sim_time:=true -p nhc.enabled:=false -p nhc.independent_gate:=false -p nhc.directional_contact:=true --log-level warn
python3 "$FA72_DIR"/../FA57_20261227/parse.py "${k}_${tag}_pub"
