#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
k=$1; mode=$2
source /opt/ros/jazzy/setup.bash
for file in ../../../eskf_build/install/messages/*/share/*/package.bash; do source "$file"; done
source "$(sed -n 's/^install=//p' kin_verify.log|head -1)/local_setup.bash"
source "$HOME/flyagle/auto-eagle/install/local_setup.bash"
export ROS_LOG_DIR="$PWD/roslog_$k" ROS_AUTOMATIC_DISCOVERY_RANGE=OFF ROS_DOMAIN_ID=156 FA57_ISOLATED=1 FA68_ISOLATED=1
case "$k" in
 sim_closed|fault) origin=1798110232532066000; windows='76,98;122.3,129;192.6,199.5;228.4,235;335.5,342;377.7,385' ;;
 l44) origin=1763205419863639180; windows='66,78;150,190;290,294;337,341;905,918' ;;
 l7) origin=1791984957733924379; windows='952.627,971.804;1001,1178' ;;
esac
read -r FA71_BEGIN FA71_END FA71_WINDOWS < <(python3 - "$origin" "$windows" <<'PY2'
import sys
a=int(sys.argv[1]);ranges=[tuple(a+round(float(x)*1e9) for x in r.split(',')) for r in sys.argv[2].split(';')]
print(ranges[0][0],ranges[-1][1],';'.join(str(l)+','+str(r) for l,r in ranges))
PY2
)
export FA71_BEGIN FA71_END FA71_WINDOWS FA71_TRACE="$PWD/${k}_${mode}.bin"
rm -f "$FA71_TRACE"
ulimit -c 0
if [[ $mode == eskf ]]; then
 unshare -Urn bash -ec 'ip link set lo up; exec ./eskf_trace "$@"' _ "$k" "${k}_trace" 1180 --ros-args --params-file "$PWD/$k.yaml" -p use_sim_time:=true --log-level warn
else
 export PARAM="$HOME/flyagle/auto-eagle/src/a2rl_localization/ekf_localizer/config/ekf_localizer.param.yaml"
 unshare -Urn bash -ec 'ip link set lo up; exec ./prod_trace "$@"' _ "$k" --ros-args --params-file "$PARAM" -p use_ndt:=1 -p node.extend_state_step:=27 --log-level fatal
fi
