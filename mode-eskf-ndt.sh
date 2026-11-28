#!/usr/bin/env bash
set -eo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ -f "$script_dir/install/setup.bash" ]]; then
  ws_root=$script_dir
elif [[ -f "$script_dir/../auto-eagle/install/setup.bash" ]]; then
  ws_root=$(cd -- "$script_dir/../auto-eagle" && pwd)
else
  ws_root=$script_dir
  while [[ "$ws_root" != / && ! -f "$ws_root/install/setup.bash" ]]; do
    ws_root=$(dirname -- "$ws_root")
  done
fi
[[ -f "$ws_root/install/setup.bash" ]] || { echo '[ERROR] auto-eagle install/setup.bash not found'; exit 1; }
source "$ws_root/install/setup.bash"

ok() { printf '[OK] %s\n' "$1"; }
fail() { printf '[ERROR] %s\n' "$1" >&2; exit 1; }
service_call() {
  local output
  output=$(timeout 5s ros2 service call "$1" "$2" "$3" 2>/dev/null) || fail "$4 (service timeout/unavailable)"
  grep -Eqi 'success[=:][[:space:]]*true' <<<"$output" || fail "$4 (request rejected)"
}
publisher_count() {
  timeout 4s ros2 topic info "$1" 2>/dev/null | awk '/Publisher count:/ {print $3}'
}
assert_single_eskf_publisher() {
  local topic info
  topic=$1
  info=$(timeout 4s ros2 topic info -v "$topic" 2>/dev/null) || fail "Cannot inspect publisher for $topic"
  grep -Eq 'Publisher count: 1' <<<"$info" || fail "Expected exactly one publisher for $topic"
  grep -Eqi 'Node name: eskf_localizer' <<<"$info" || fail "ESKF is not the sole identifiable publisher for $topic"
}

service_call /set_ahrs_heading a2rl_ahrs/srv/FloatService '{data: 7.0}' 'AHRS heading setup failed'
ok 'AHRS heading set'
service_call /set_sensor_modes eskf_localizer/srv/SetSensorModes \
  '{use_lidar_pose: true, use_gnss: 0}' 'ESKF sensor-mode request failed'
ok 'LiDAR mode selected; continuous GNSS off'

state=$(timeout 4s ros2 topic echo /eskf_state std_msgs/msg/String --once 2>/dev/null) || fail 'ESKF state unavailable'
if ! grep -Eq 'data: (INITIALIZED|TRACKING)' <<<"$state"; then
  fail 'ESKF must be healthy INITIALIZED or TRACKING before activation; check IMU/velocity and initialization'
fi
ok 'Healthy initialization state confirmed'

seed_topic=/localization/pose_twist_fusion_filter/kinematic_state
prediction_count=$(publisher_count /localization/eskf/prediction) || fail 'Cannot inspect ESKF prediction publisher'
[[ "$prediction_count" == 1 ]] || fail 'Expected one ESKF prediction publisher'
for topic in "$seed_topic" /localization/twist_estimator/twist_from_ins /localization/acc_lowpass; do
  assert_single_eskf_publisher "$topic"
done
[[ $(publisher_count /localization/eskf/prediction) == 1 ]] || fail 'ESKF prediction publisher missing or duplicated'
[[ $(publisher_count /localization/deskew/pose) == 1 ]] || fail 'Independent Deskew pose must have exactly one publisher'
diag=$(timeout 4s ros2 topic echo /diagnostics diagnostic_msgs/msg/DiagnosticArray --once 2>/dev/null) || fail 'ESKF diagnostics unavailable'
eskf_diag=$(sed -n '/name: eskf_localizer\/state/,/^---/p' <<<"$diag")
grep -q 'name: eskf_localizer/state' <<<"$eskf_diag" || fail 'ESKF publication state is not reported'
active_value=$(grep -A1 'key: publication_active' <<<"$eskf_diag" | tail -n 1)
grep -Eqi 'value: .?false|value: false' <<<"$active_value" || fail 'ESKF publication is already active; resolve startup ownership first'
ok 'Single publisher ownership; formal output still gated'

seed_info=$(timeout 5s ros2 topic info -v "$seed_topic" 2>/dev/null) || fail 'Cannot inspect NDT Seed topic'
grep -Eq 'Subscription count: [1-9]' <<<"$seed_info" || fail 'NDT has not subscribed to the ESKF Seed topic'
grep -Eqi 'ndt_component|ndt_node|lidar_ndt' <<<"$seed_info" || fail 'Seed subscriber is not identifiable as the NDT node'
service_call /trigger_node std_srvs/srv/SetBool '{data: true}' 'ESKF publication activation failed'
for topic in "$seed_topic" /localization/twist_estimator/twist_from_ins /localization/acc_lowpass; do
  assert_single_eskf_publisher "$topic"
done
ok 'Formal publication activated; ESKF Seed available'

timeout 10s ros2 topic echo /localization/ndt_pose geometry_msgs/msg/PoseWithCovarianceStamped --once \
  >/dev/null 2>&1 || { ros2 service call /trigger_node std_srvs/srv/SetBool '{data: false}' >/dev/null 2>&1 || true; fail 'NDT produced no pose from the fresh ESKF Seed'; }
tracking=false
for _ in $(seq 1 20); do
  state=$(timeout 1s ros2 topic echo /eskf_state std_msgs/msg/String --once 2>/dev/null || true)
  if grep -q 'data: TRACKING' <<<"$state"; then tracking=true; break; fi
  sleep 0.25
done
if [[ "$tracking" != true ]]; then
  ros2 service call /trigger_node std_srvs/srv/SetBool '{data: false}' >/dev/null 2>&1 || true
  fail 'NDT pose arrived but ESKF did not reach TRACKING; publication disabled'
fi
ok 'NDT update accepted; ESKF TRACKING confirmed'
nodes=$(timeout 4s ros2 node list 2>/dev/null) || fail 'Cannot discover Observer node'
if grep -Fxq '/observer_node' <<<"$nodes"; then
  observer_node=/observer_node
elif grep -Fxq '/base_observer_node' <<<"$nodes"; then
  observer_node=/base_observer_node
else
  fail 'Base Observer node not found'
fi
timeout 5s ros2 param set "$observer_node" use_ekf true >/dev/null 2>&1 || { ros2 service call /trigger_node std_srvs/srv/SetBool '{data: false}' >/dev/null 2>&1 || true; fail 'Observer switch to ESKF failed; publication disabled'; }
ok 'Observer selected ESKF'
helper_running() {
  local name pid state pids
  name=$1
  pids=$(pgrep -x "$name" 2>/dev/null || true)
  for pid in $pids; do
    state=$(ps -o stat= -p "$pid" 2>/dev/null | tr -d ' ')
    [[ -z "$state" || "$state" == Z* ]] && continue
    return 0
  done
  return 1
}
stop_helper() {
  local name label
  name=$1
  label=$2
  pkill -INT -x "$name" 2>/dev/null || true
  for _ in $(seq 1 50); do
    if ! helper_running "$name"; then return 0; fi
    sleep 0.1
  done
  fail "$label did not exit"
}
stop_helper ndt_init_guess 'NDT initialization helper'
stop_helper global_init 'Global initialization helper'
ok 'Initialization helpers stopped'
timeout 6s ros2 topic echo "$seed_topic" nav_msgs/msg/Odometry --once >/dev/null 2>&1 || fail 'Formal ESKF Odometry stopped after helper shutdown'
state=$(timeout 4s ros2 topic echo /eskf_state std_msgs/msg/String --once 2>/dev/null) || fail 'ESKF state unavailable after activation'
grep -q 'data: TRACKING' <<<"$state" || fail 'ESKF left TRACKING after activation'
ok 'ESKF output and tracking persist'
printf '[OK] ESKF NDT mode active\n'
