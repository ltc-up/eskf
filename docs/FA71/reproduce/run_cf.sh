#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
k=$1; mode=$2
source /opt/ros/jazzy/setup.bash
for file in ../../../eskf_build/install/messages/*/share/*/package.bash; do source "$file"; done
source "$(sed -n 's/^install=//p' kin_verify.log|head -1)/local_setup.bash"
source "$HOME/flyagle/auto-eagle/install/local_setup.bash"
export ROS_LOG_DIR="$PWD/roslog_cf_$k" ROS_AUTOMATIC_DISCOVERY_RANGE=OFF ROS_DOMAIN_ID=156 FA57_ISOLATED=1
read -r FA71_CF_BEGIN FA71_CF_END FA71_LX FA71_LY FA71_LZ < <(python3 - "$k" "$k.yaml" <<'PY'
import sys,yaml
k=sys.argv[1];o,a,b={'sim_closed':(1798110232532066000,193.22,198.42),'fault':(1798110232532066000,193.22,198.42),'l44':(1763205419863639180,155,182.9),'l7':(1791984957733924379,1001,1168)}[k]
l=yaml.safe_load(open(sys.argv[2]))['/**']['ros__parameters']['extrinsics']['imu_bosch'][:3]
print(o+round(a*1e9),o+round(b*1e9),*l)
PY
)
export FA71_CF_BEGIN FA71_CF_END FA71_LX FA71_LY FA71_LZ FA71_CF="$mode"
unset FA71_TRACE FA71_WINDOWS FA71_BEGIN FA71_END
if [[ ${FA71_CF_ENTRY_TRACE:-0} == 1 ]]; then
 export FA71_TRACE="$PWD/${k}_cf_${mode}_entry.bin"
 export FA71_BEGIN=$((FA71_CF_BEGIN-100000000)) FA71_END=$((FA71_CF_BEGIN+100000000))
fi
ulimit -c 0
unshare -Urn bash -ec 'ip link set lo up; exec ./eskf_trace "$@"' _ "$k" "${k}_cf_${mode}" 1180 --ros-args --params-file "$PWD/$k.yaml" -p use_sim_time:=true --log-level warn
