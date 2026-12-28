#!/bin/bash
set -exo pipefail
cd "$(dirname "$0")"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 ROS_AUTOMATIC_DISCOVERY_RANGE=OFF ROS_DOMAIN_ID=157 FA57_ISOLATED=1 FA68_ISOLATED=1
k=$1; arm=$2; key=${k}_${arm}
export ROS_LOG_DIR="$PWD/roslog_$key"
for ext in in yaml;do test -e "$k.$ext" || ln -s "../FA74/$k.$ext" "$k.$ext";done
test ! -e "${key}_pub.cdr"
unset FA74_LIMIT_MAP FA71_TRACE OUTSIDE_NHC
args=()
exe=ablate_$arm
if [[ $arm != REF ]];then args=(-p nhc.enabled:=false -p nhc.independent_gate:=false -p nhc.directional_contact:=true);fi
ulimit -c 0
/usr/bin/time -v unshare -Urn bash -ec 'ip link set lo up;exec "$@"' _ "./$exe" "$k" "${key}_pub" 1180 --ros-args --params-file "$PWD/$k.yaml" -p use_sim_time:=true "${args[@]}" --log-level warn
python3 ../FA57_20261227/parse.py "${key}_pub"
