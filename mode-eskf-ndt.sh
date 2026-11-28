#!/usr/bin/env bash
set -euo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ -f "$script_dir/install/setup.bash" ]]; then
  ws_root=$script_dir
elif [[ -f "$script_dir/../auto-eagle/install/setup.bash" ]]; then
  ws_root=$(cd -- "$script_dir/../auto-eagle" && pwd)
else
  echo 'Cannot find the formal auto-eagle/install/setup.bash; build/source the workspace first.' >&2
  exit 1
fi
source "$ws_root/install/setup.bash"

call_checked() {
  local output
  output=$("$@") || { printf '%s\n' "$output" >&2; return 1; }
  printf '%s\n' "$output"
  if grep -q 'success: False' <<<"$output" || grep -q 'success=False' <<<"$output"; then
    return 1
  fi
}

printf 'Setting AHRS heading reference...\n'
call_checked ros2 service call /set_ahrs_heading a2rl_ahrs/srv/FloatService "{data: 7.0}"

printf 'Selecting LiDAR pose with GNSS continuous fusion off...\n'
call_checked ros2 service call /set_sensor_modes eskf_localizer/srv/SetSensorModes \
  "{use_lidar_pose: true, use_gnss: 0}"

printf 'Waiting for ESKF TRACKING before publication activation...\n'
tracking=false
for _ in $(seq 1 120); do
  state=$(timeout 2s ros2 topic echo /eskf_state std_msgs/msg/String --once 2>/dev/null || true)
  if grep -q 'TRACKING' <<<"$state"; then
    printf '%s\n' "$state"
    tracking=true
    break
  fi
  sleep 1
done
if [[ "$tracking" != true ]]; then
  echo 'ESKF did not reach TRACKING; formal localization remains disabled.' >&2
  ros2 topic echo /diagnostics diagnostic_msgs/msg/DiagnosticArray --once || true
  exit 1
fi

printf 'Checking production topics have a single publisher before activation...\n'
for topic in \
  /localization/pose_twist_fusion_filter/kinematic_state \
  /localization/twist_estimator/twist_from_ins \
  /localization/acc_lowpass \
  /localization/deskew/pose \
  /localization/eskf/prediction; do
  info=$(ros2 topic info -v "$topic")
  if ! grep -Eq 'Publisher count: 1' <<<"$info"; then
    printf 'Expected one ESKF publisher on %s; stop the replaced EKF/converter first.\n' "$topic" >&2
    printf '%s\n' "$info" >&2
    exit 1
  fi
done

printf 'Activating ESKF formal localization output...\n'
call_checked ros2 service call /trigger_node std_srvs/srv/SetBool "{data: true}"

printf 'Switching observer to ESKF and confirming NDT Seed subscription...\n'
call_checked ros2 param set /observer_node use_ekf true
seed_topic=/localization/pose_twist_fusion_filter/kinematic_state
if ! timeout 5s bash -c 'until ros2 topic info -v "$1" 2>/dev/null | grep -Eq "Publisher count: 1" && ros2 topic info -v "$1" 2>/dev/null | grep -Eq "Subscription count: [1-9]"; do sleep 0.25; done' _ "$seed_topic"; then
  echo "No NDT subscription found for $seed_topic" >&2
  exit 1
fi

# The ESKF now publishes the observer motion interfaces itself. Activating the
# converter would create duplicate Twist/acceleration publishers; EAV26 wheel,
# Kistler and raw IMU inputs are consumed directly by the ESKF.
pkill -2 -f '[n]dt_init_guess' 2>/dev/null || true
pkill -2 -f '[g]lobal_init' 2>/dev/null || true

printf 'Checking ESKF output continues after initialization helpers exit...\n'
timeout 6s ros2 topic echo "$seed_topic" nav_msgs/msg/Odometry --once >/dev/null
state=$(ros2 topic echo /eskf_state std_msgs/msg/String --once)
grep -q 'TRACKING' <<<"$state"
printf '%s\n' "$state"
diagnostics=$(ros2 topic echo /diagnostics diagnostic_msgs/msg/DiagnosticArray --once)
grep -q 'publication_active' <<<"$diagnostics"
grep -q 'value: "true"' <<<"$diagnostics"
ros2 topic info "$seed_topic"
echo 'ESKF NDT mode is active.'
