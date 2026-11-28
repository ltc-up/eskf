#!/usr/bin/env bash
set -eo pipefail
script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
if [[ -f "$script_dir/../install/setup.bash" ]]; then setup="$script_dir/../install/setup.bash"
elif [[ -f "$script_dir/../auto-eagle/install/setup.bash" ]]; then setup="$script_dir/../auto-eagle/install/setup.bash"
else echo '[ERROR] workspace install/setup.bash not found' >&2; exit 1; fi
source "$setup"
set -u
activated=0
fail() { echo "[ERROR] $1" >&2; if (( activated )); then timeout 3s ros2 service call /trigger_node std_srvs/srv/SetBool '{data: false}' >/dev/null 2>&1 || true; fi; exit 1; }
call() { local r; r=$(timeout 5s ros2 service call "$1" "$2" "$3" 2>/dev/null) || fail "$4: timeout/unavailable"; grep -Eqi 'success[=:][[:space:]]*true' <<<"$r" || fail "$4: rejected"; }
single() { local i; i=$(timeout 4s ros2 topic info -v "$1" 2>/dev/null) || fail "cannot inspect $1"; grep -Eq 'Publisher count: 1' <<<"$i" || fail "$1 must have one publisher"; }
one() { local i; single "$1"; i=$(timeout 4s ros2 topic info -v "$1" 2>/dev/null); grep -Eqi 'Node name: eskf_localizer' <<<"$i" || fail "$1 publisher is not ESKF"; }
call /set_ahrs_heading a2rl_ahrs/srv/FloatService '{data: 7.0}' 'AHRS heading'
echo '[OK] AHRS heading'
call /set_sensor_modes eskf_localizer/srv/SetSensorModes '{use_lidar_pose: true, use_gnss: 0}' 'sensor modes'
s=$(timeout 4s ros2 topic echo /eskf_state std_msgs/msg/String --once 2>/dev/null) || fail 'ESKF state unavailable'
grep -Eq 'data: (INITIALIZED|TRACKING)' <<<"$s" || fail 'ESKF is not initialized and healthy'
seed=/localization/pose_twist_fusion_filter/kinematic_state
one "$seed"; one /localization/eskf/prediction; single /localization/deskew/pose
n=$(timeout 5s ros2 topic info -v "$seed" 2>/dev/null) || fail 'NDT Seed topic unavailable'
grep -Eq 'Subscription count: [1-9]' <<<"$n" && grep -Eqi 'ndt_component|ndt_node|lidar_ndt' <<<"$n" || fail 'NDT has not taken the ESKF Seed'
call /trigger_node std_srvs/srv/SetBool '{data: true}' 'ESKF activation'; activated=1
echo '[OK] ESKF output activated; NDT Seed available'
for t in "$seed" /localization/twist_estimator/twist_from_ins /localization/acc_lowpass; do one "$t"; done
timeout 10s ros2 topic echo /localization/ndt_pose geometry_msgs/msg/PoseWithCovarianceStamped --once >/dev/null 2>&1 || fail 'NDT did not return a pose from ESKF Seed'
for _ in {1..12}; do s=$(timeout 1s ros2 topic echo /eskf_state std_msgs/msg/String --once 2>/dev/null || true); grep -q 'data: TRACKING' <<<"$s" && break; sleep .15; done
grep -q 'data: TRACKING' <<<"$s" || { ros2 service call /trigger_node std_srvs/srv/SetBool '{data: false}' >/dev/null 2>&1 || true; fail 'NDT did not establish TRACKING; output disabled'; }
echo '[OK] NDT update accepted; TRACKING'
timeout 4s ros2 param set /base_observer_node use_ekf true >/dev/null 2>&1 || fail 'Observer switch'
echo '[OK] Observer selected ESKF'
for p in ndt_init_guess global_init; do pkill -INT -x "$p" 2>/dev/null || true; done
for p in ndt_init_guess global_init; do timeout 5s bash -c 'while ps -C "$1" -o stat= 2>/dev/null | grep -qv "^ *Z"; do sleep .1; done' _ "$p" || fail "$p did not exit"; done
timeout 5s ros2 topic echo "$seed" nav_msgs/msg/Odometry --once >/dev/null 2>&1 || fail 'ESKF Odometry stopped'
s=$(timeout 4s ros2 topic echo /eskf_state std_msgs/msg/String --once 2>/dev/null) || fail '/eskf_state unavailable'
echo "$s" | sed -n 's/^data: /[STATE] /p' | head -1
grep -q 'data: TRACKING' <<<"$s" || fail 'ESKF left TRACKING after helper shutdown'
echo '[OK] ESKF NDT mode active'
